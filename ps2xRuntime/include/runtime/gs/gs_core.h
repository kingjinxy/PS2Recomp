// The GS front end's drawing core: GIF tags, register writes, the vertex kick and primitive assembly. Portable (no
// locks, allocation or logging) so the PS3 can run it on an SPU (docs/ps3-services-design.md in the port's repository).
// GS derives from it (CRTP). Derived supplies the outputs:
//   bool coreCanDraw() const; void coreDraw(const GSPrimitiveBatch &, int vertexCount);
//   void coreLoadClut(const GSTex0Reg &, const GSTexClutReg &); void coreBeginTransfer(const GSTransferCommand &);
//   void coreUploadImage(const uint8_t *, uint32_t); void coreTextureFlush();
//   void corePrivileged(uint8_t reg, uint64_t value);  SIGNAL, FINISH, LABEL, DISPFB1/2, DISPLAY1/2, BGCOLOR
//   void coreGifTag(uint32_t size, uint32_t nloop, uint8_t flg, uint32_t nreg); void coreRegisterWritten(uint8_t, uint64_t);
//   static void coreDropped(const char *what, uint64_t detail);
// The code is GS's own, moved here unchanged apart from those calls.
#pragma once
#include "runtime/gs/gs_types.h"
#include "ps2_endian.h"
#include <algorithm>
#include <cstdint>
#include <cstring>

template <class Derived>
class GSCore
{
protected:
    static constexpr int kMaxVerts = 6;
    Derived &d() { return static_cast<Derived &>(*this); }

    static GSPrimReg decodePrimRegister(uint64_t value)
    {
        GSPrimReg prim{};
        prim.type = static_cast<GSPrimType>(value & 0x7u);
        prim.iip = ((value >> 3) & 1u) != 0u;
        prim.tme = ((value >> 4) & 1u) != 0u;
        prim.fge = ((value >> 5) & 1u) != 0u;
        prim.abe = ((value >> 6) & 1u) != 0u;
        prim.aa1 = ((value >> 7) & 1u) != 0u;
        if (prim.aa1)
            Derived::coreDropped("GS AA1 ignored by rasterizer, prim", value & 7u);
        prim.fst = ((value >> 8) & 1u) != 0u;
        prim.ctxt = ((value >> 9) & 1u) != 0u;
        prim.fix = ((value >> 10) & 1u) != 0u;
        return prim;
    }
    static uint64_t loadLE64(const uint8_t *p) { return Ps2LoadLE<uint64_t>(p); }

    // The GIF tags of one packet, after any native fast path declined it.
    void gifPacket(const uint8_t *data, uint32_t sizeBytes)
    {
        uint32_t offset = 0;
        while (offset + 16 <= sizeBytes)
        {
            uint64_t tagLo = loadLE64(data + offset);
            uint64_t tagHi = loadLE64(data + offset + 8);
            offset += 16;

            m_curQ = 1.0f;

            uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFF);
            uint8_t flg = static_cast<uint8_t>((tagLo >> 58) & 0x3);
            uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xF);
            if (nreg == 0)
                nreg = 16;

            d().coreGifTag(sizeBytes, nloop, flg, nreg);

            bool pre = ((tagLo >> 46) & 1) != 0;
            if (pre)
            {
                writeRegisterUnlocked(GS_REG_PRIM, (tagLo >> 47) & 0x7FF);
            }

            uint8_t regs[16];
            for (uint32_t i = 0; i < nreg; ++i)
                regs[i] = static_cast<uint8_t>((tagHi >> (i * 4)) & 0xF);

            if (flg == GIF_FMT_PACKED)
            {
                for (uint32_t loop = 0; loop < nloop; ++loop)
                {
                    for (uint32_t r = 0; r < nreg; ++r)
                    {
                        if (offset + 16 > sizeBytes)
                            return;
                        uint64_t lo = loadLE64(data + offset);
                        uint64_t hi = loadLE64(data + offset + 8);
                        offset += 16;
                        writeRegisterPacked(regs[r], lo, hi);
                    }
                }
            }
            else if (flg == GIF_FMT_REGLIST)
            {
                for (uint32_t loop = 0; loop < nloop; ++loop)
                {
                    for (uint32_t r = 0; r < nreg; ++r)
                    {
                        if (offset + 8 > sizeBytes)
                            return;
                        writeRegisterUnlocked(regs[r], loadLE64(data + offset));
                        offset += 8;
                    }
                }
                if ((nloop * nreg) & 1)
                    offset += 8;
            }
            else if (flg == GIF_FMT_IMAGE || flg == GIF_FMT_DISABLED)
            {
                // FLG=3 ("disabled" in the GS manual) behaves exactly like IMAGE: NLOOP qwords of image data.
                uint32_t imageBytes = nloop * 16;
                if (offset + imageBytes > sizeBytes)
                    imageBytes = sizeBytes - offset;
                d().coreUploadImage(data + offset, imageBytes);
                offset += imageBytes;
            }
        }
    }

    void writeRegisterPacked(uint8_t regDesc, uint64_t lo, uint64_t hi)
    {
        switch (regDesc)
        {
        case 0x00:
            writeRegisterUnlocked(GS_REG_PRIM, lo & 0x7FF);
            break;
        case 0x01:
            m_curR = static_cast<uint8_t>(lo & 0xFF);
            m_curG = static_cast<uint8_t>((lo >> 32) & 0xFF);
            m_curB = static_cast<uint8_t>(hi & 0xFF);
            m_curA = static_cast<uint8_t>((hi >> 32) & 0xFF);
            break;
        case 0x02:
        {
            uint32_t sBits = static_cast<uint32_t>(lo & 0xFFFFFFFF);
            uint32_t tBits = static_cast<uint32_t>((lo >> 32) & 0xFFFFFFFF);
            uint32_t qBits = static_cast<uint32_t>(hi & 0xFFFFFFFF);
            std::memcpy(&m_curS, &sBits, 4);
            std::memcpy(&m_curT, &tBits, 4);
            std::memcpy(&m_curQ, &qBits, 4);
            if (m_curQ == 0.0f)
                m_curQ = 1.0f;
            break;
        }
        case 0x03:
            m_curU = static_cast<uint16_t>(lo & 0x3FFFu);
            m_curV = static_cast<uint16_t>((lo >> 32) & 0x3FFFu);
            break;
        case 0x04:
        {
            uint16_t x = static_cast<uint16_t>(lo & 0xFFFF);
            uint16_t y = static_cast<uint16_t>((lo >> 32) & 0xFFFF);
            uint32_t z = static_cast<uint32_t>((hi >> 4) & 0xFFFFFF);
            uint8_t f = static_cast<uint8_t>((hi >> 36) & 0xFF);
            bool adk = ((hi >> 47) & 1) != 0;
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(x) / 16.0f;
            vtx.y = static_cast<float>(y) / 16.0f;
            vtx.z = static_cast<float>(z);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vtx.fog = f;
            vertexKick(!adk);
            break;
        }
        case 0x05:
        {
            uint16_t x = static_cast<uint16_t>(lo & 0xFFFF);
            uint16_t y = static_cast<uint16_t>((lo >> 32) & 0xFFFF);
            uint32_t z = static_cast<uint32_t>(hi & 0xFFFFFFFF);
            bool adk = ((hi >> 47) & 1) != 0;
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(x) / 16.0f;
            vtx.y = static_cast<float>(y) / 16.0f;
            vtx.z = static_cast<float>(z);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vtx.fog = m_curFog;
            vertexKick(!adk);
            break;
        }
        case 0x0A:
            m_curFog = static_cast<uint8_t>((hi >> 36) & 0xFF);
            break;
        case 0x0C:
        {
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(lo & 0xFFFF) / 16.0f;
            vtx.y = static_cast<float>((lo >> 32) & 0xFFFF) / 16.0f;
            vtx.z = static_cast<float>((hi >> 4) & 0xFFFFFF);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vtx.fog = static_cast<uint8_t>((hi >> 36) & 0xFF);
            vertexKick(false);
            break;
        }
        case 0x0D:
        {
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(lo & 0xFFFF) / 16.0f;
            vtx.y = static_cast<float>((lo >> 32) & 0xFFFF) / 16.0f;
            vtx.z = static_cast<float>(hi & 0xFFFFFFFF);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vtx.fog = m_curFog;
            vertexKick(false);
            break;
        }
        case 0x0E:
        {
            uint8_t addr = static_cast<uint8_t>(hi & 0xFF);
            writeRegisterUnlocked(addr, lo);
            break;
        }
        case 0x0F:
            break;
        default:
            writeRegisterUnlocked(regDesc, lo);
            break;
        }
    }

    void writeRegisterUnlocked(uint8_t regAddr, uint64_t value)
    {

        switch (regAddr)
        {
        case GS_REG_PRIM:
        {
            m_primRegister = decodePrimRegister(value);
            if (m_prmodecont)
            {
                m_prim = m_primRegister;
            }
            else
            {
                // PRIM always selects the primitive topology. With AC=0, all
                // rendering attributes remain sourced from PRMODE.
                m_prim.type = m_primRegister.type;
            }
            m_vtxCount = 0;
            m_vtxIndex = 0;
            break;
        }
        case GS_REG_RGBAQ:
        {
            m_curR = static_cast<uint8_t>(value & 0xFF);
            m_curG = static_cast<uint8_t>((value >> 8) & 0xFF);
            m_curB = static_cast<uint8_t>((value >> 16) & 0xFF);
            m_curA = static_cast<uint8_t>((value >> 24) & 0xFF);
            uint32_t qBits = static_cast<uint32_t>((value >> 32) & 0xFFFFFFFF);
            std::memcpy(&m_curQ, &qBits, 4);
            if (m_curQ == 0.0f)
                m_curQ = 1.0f;
            break;
        }
        case GS_REG_ST:
        {
            uint32_t sBits = static_cast<uint32_t>(value & 0xFFFFFFFF);
            uint32_t tBits = static_cast<uint32_t>((value >> 32) & 0xFFFFFFFF);
            std::memcpy(&m_curS, &sBits, 4);
            std::memcpy(&m_curT, &tBits, 4);
            break;
        }
        case GS_REG_UV:
        {
            m_curU = static_cast<uint16_t>(value & 0x3FFFu);
            m_curV = static_cast<uint16_t>((value >> 16) & 0x3FFFu);
            break;
        }
        case GS_REG_XYZF2:
        case GS_REG_XYZF3:
        {
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(value & 0xFFFF) / 16.0f;
            vtx.y = static_cast<float>((value >> 16) & 0xFFFF) / 16.0f;
            vtx.z = static_cast<double>((value >> 32) & 0xFFFFFF);
            vtx.fog = static_cast<uint8_t>((value >> 56) & 0xFF);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vertexKick(regAddr == GS_REG_XYZF2);
            break;
        }
        case GS_REG_XYZ2:
        case GS_REG_XYZ3:
        {
            GSVertex &vtx = m_vtxQueue[m_vtxCount % kMaxVerts];
            vtx.x = static_cast<float>(value & 0xFFFF) / 16.0f;
            vtx.y = static_cast<float>((value >> 16) & 0xFFFF) / 16.0f;
            vtx.z = static_cast<double>((value >> 32) & 0xFFFFFFFF);
            vtx.r = m_curR;
            vtx.g = m_curG;
            vtx.b = m_curB;
            vtx.a = m_curA;
            vtx.q = m_curQ;
            vtx.s = m_curS;
            vtx.t = m_curT;
            vtx.u = m_curU;
            vtx.v = m_curV;
            vtx.fog = m_curFog;
            vertexKick(regAddr == GS_REG_XYZ2);
            break;
        }
        case GS_REG_TEX0_1:
        case GS_REG_TEX0_2:
        {
            int ci = (regAddr == GS_REG_TEX0_2) ? 1 : 0;
            auto &t = m_ctx[ci].tex0;
            t.tbp0 = static_cast<uint32_t>(value & 0x3FFF);
            t.tbw = static_cast<uint8_t>((value >> 14) & 0x3F);
            t.psm = static_cast<uint8_t>((value >> 20) & 0x3F);
            t.tw = static_cast<uint8_t>((value >> 26) & 0xF);
            t.th = static_cast<uint8_t>((value >> 30) & 0xF);
            t.tcc = static_cast<uint8_t>((value >> 34) & 0x1);
            t.tfx = static_cast<uint8_t>((value >> 35) & 0x3);
            t.cbp = static_cast<uint32_t>((value >> 37) & 0x3FFF);
            t.cpsm = static_cast<uint8_t>((value >> 51) & 0xF);
            t.csm = static_cast<uint8_t>((value >> 55) & 0x1);
            t.csa = static_cast<uint8_t>((value >> 56) & 0x1F);
            t.cld = static_cast<uint8_t>((value >> 61) & 0x7);
            d().coreLoadClut(t, m_texclut);
            break;
        }
        case GS_REG_CLAMP_1:
        case GS_REG_CLAMP_2:
        {
            int ci = (regAddr == GS_REG_CLAMP_2) ? 1 : 0;
            m_ctx[ci].clamp = value;
            break;
        }
        case GS_REG_FOG:
            m_curFog = static_cast<uint8_t>((value >> 56) & 0xFF);
            break;
        case GS_REG_TEX1_1:
        case GS_REG_TEX1_2:
        {
            int ci = (regAddr == GS_REG_TEX1_2) ? 1 : 0;
            m_ctx[ci].tex1 = value;
            break;
        }
        case GS_REG_TEX2_1:
        case GS_REG_TEX2_2:
        {
            int ci = (regAddr == GS_REG_TEX2_2) ? 1 : 0;
            auto &t = m_ctx[ci].tex0;
            t.psm = static_cast<uint8_t>((value >> 20) & 0x3F);
            t.cbp = static_cast<uint32_t>((value >> 37) & 0x3FFF);
            t.cpsm = static_cast<uint8_t>((value >> 51) & 0xF);
            t.csm = static_cast<uint8_t>((value >> 55) & 0x1);
            t.csa = static_cast<uint8_t>((value >> 56) & 0x1F);
            t.cld = static_cast<uint8_t>((value >> 61) & 0x7);
            d().coreLoadClut(t, m_texclut);
            break;
        }
        case GS_REG_XYOFFSET_1:
        case GS_REG_XYOFFSET_2:
        {
            int ci = (regAddr == GS_REG_XYOFFSET_2) ? 1 : 0;
            m_ctx[ci].xyoffset.ofx = static_cast<uint16_t>(value & 0xFFFF);
            m_ctx[ci].xyoffset.ofy = static_cast<uint16_t>((value >> 32) & 0xFFFF);
            break;
        }
        case GS_REG_PRMODECONT:
        {
            m_prmodecont = (value & 1) != 0;
            const GSPrimType type = m_primRegister.type;
            m_prim = m_prmodecont ? m_primRegister : m_prmodeRegister;
            m_prim.type = type;
            break;
        }
        case GS_REG_PRMODE:
        {
            m_prmodeRegister = decodePrimRegister(value);
            if (!m_prmodecont)
            {
                const GSPrimType type = m_primRegister.type;
                m_prim = m_prmodeRegister;
                m_prim.type = type;
            }
            break;
        }
        case GS_REG_TEXCLUT:
            m_texclut.cbw = static_cast<uint8_t>(value & 0x3Fu);
            m_texclut.cou = static_cast<uint8_t>((value >> 6) & 0x3Fu);
            m_texclut.cov = static_cast<uint16_t>((value >> 12) & 0x3FFu);
            break;
        case GS_REG_SCISSOR_1:
        case GS_REG_SCISSOR_2:
        {
            int ci = (regAddr == GS_REG_SCISSOR_2) ? 1 : 0;
            m_ctx[ci].scissor.x0 = static_cast<uint16_t>(value & 0x7FF);
            m_ctx[ci].scissor.x1 = static_cast<uint16_t>((value >> 16) & 0x7FF);
            m_ctx[ci].scissor.y0 = static_cast<uint16_t>((value >> 32) & 0x7FF);
            m_ctx[ci].scissor.y1 = static_cast<uint16_t>((value >> 48) & 0x7FF);
            break;
        }
        case GS_REG_ALPHA_1:
        case GS_REG_ALPHA_2:
        {
            int ci = (regAddr == GS_REG_ALPHA_2) ? 1 : 0;
            m_ctx[ci].alpha = value;
            break;
        }
        case GS_REG_TEST_1:
        case GS_REG_TEST_2:
        {
            int ci = (regAddr == GS_REG_TEST_2) ? 1 : 0;
            m_ctx[ci].test = value;
            break;
        }
        case GS_REG_FRAME_1:
        case GS_REG_FRAME_2:
        {
            int ci = (regAddr == GS_REG_FRAME_2) ? 1 : 0;
            m_ctx[ci].frame.fbp = static_cast<uint32_t>(value & 0x1FF);
            m_ctx[ci].frame.fbw = static_cast<uint32_t>((value >> 16) & 0x3F);
            m_ctx[ci].frame.psm = static_cast<uint8_t>((value >> 24) & 0x3F);
            m_ctx[ci].frame.fbmsk = static_cast<uint32_t>((value >> 32) & 0xFFFFFFFF);
            break;
        }
        case GS_REG_ZBUF_1:
        case GS_REG_ZBUF_2:
        {
            int ci = (regAddr == GS_REG_ZBUF_2) ? 1 : 0;
            m_ctx[ci].zbuf.zbp = value & 0x1FF;
            m_ctx[ci].zbuf.psm = ((value >> 24) & 0xF) | 0x30;
            m_ctx[ci].zbuf.zmask = (value >> 32) & 1;
            break;
        }
        case GS_REG_FBA_1:
        case GS_REG_FBA_2:
        {
            int ci = (regAddr == GS_REG_FBA_2) ? 1 : 0;
            m_ctx[ci].fba = value;
            break;
        }
        case GS_REG_BITBLTBUF:
        {
            m_bitbltbuf.sbp = static_cast<uint32_t>(value & 0x3FFF);
            m_bitbltbuf.sbw = static_cast<uint8_t>((value >> 16) & 0x3F);
            m_bitbltbuf.spsm = static_cast<uint8_t>((value >> 24) & 0x3F);
            m_bitbltbuf.dbp = static_cast<uint32_t>((value >> 32) & 0x3FFF);
            m_bitbltbuf.dbw = static_cast<uint8_t>((value >> 48) & 0x3F);
            m_bitbltbuf.dpsm = static_cast<uint8_t>((value >> 56) & 0x3F);
            break;
        }
        case GS_REG_TRXPOS:
        {
            m_trxpos.ssax = static_cast<uint16_t>(value & 0x7FF);
            m_trxpos.ssay = static_cast<uint16_t>((value >> 16) & 0x7FF);
            m_trxpos.dsax = static_cast<uint16_t>((value >> 32) & 0x7FF);
            m_trxpos.dsay = static_cast<uint16_t>((value >> 48) & 0x7FF);
            m_trxpos.dir = static_cast<uint8_t>((value >> 59) & 0x3);
            break;
        }
        case GS_REG_TRXREG:
        {
            m_trxreg.rrw = static_cast<uint16_t>(value & 0xFFF);
            m_trxreg.rrh = static_cast<uint16_t>((value >> 32) & 0xFFF);
            break;
        }
        case GS_REG_TRXDIR:
        {
            m_trxdir = static_cast<uint32_t>(value & 0x3);

            GSTransferCommand command{};
            command.bitbltbuf = m_bitbltbuf;
            command.trxpos = m_trxpos;
            command.trxreg = m_trxreg;
            command.direction = m_trxdir;
            d().coreBeginTransfer(command);
            break;
        }
        case GS_REG_HWREG:
        {
            uint8_t buf[8];
            Ps2StoreLE<uint64_t>(buf, value);
            d().coreUploadImage(buf, 8);
            break;
        }
        case GS_REG_PABE:
            m_pabe = (value & 1u) != 0u;
            break;
        case GS_REG_FOGCOL:
            m_fogR = static_cast<uint8_t>(value & 0xFFu);
            m_fogG = static_cast<uint8_t>((value >> 8) & 0xFFu);
            m_fogB = static_cast<uint8_t>((value >> 16) & 0xFFu);
            break;
        case GS_REG_TEXFLUSH:
            d().coreTextureFlush();
            break;
        case GS_REG_SCANMSK:
            if (value & 3u)
                Derived::coreDropped("GS SCANMSK ignored by rasterizer", value & 3u);
            m_scanmsk = value;
            break;
        case GS_REG_DIMX:
            m_dimx = value;
            break;
        case GS_REG_DTHE:
            if (value & 1u)
                Derived::coreDropped("GS dithering ignored by rasterizer", value & 1u);
            m_dthe = value;
            break;
        case GS_REG_COLCLAMP:
            if (!(value & 1u))
                Derived::coreDropped("GS COLCLAMP=0 (wrap) ignored by rasterizer", value & 1u);
            m_colclamp = value;
            break;
        case GS_REG_MIPTBP1_1:
        case GS_REG_MIPTBP1_2:
        {
            const int ci = (regAddr == GS_REG_MIPTBP1_2) ? 1 : 0;
            m_ctx[ci].miptbp1 = value;
            break;
        }
        case GS_REG_MIPTBP2_1:
        case GS_REG_MIPTBP2_2:
        {
            const int ci = (regAddr == GS_REG_MIPTBP2_2) ? 1 : 0;
            m_ctx[ci].miptbp2 = value;
            break;
        }
        case GS_REG_TEXA:
        {
            m_texa.ta0 = static_cast<uint8_t>(value & 0xFFu);
            m_texa.aem = ((value >> 15) & 0x1u) != 0u;
            m_texa.ta1 = static_cast<uint8_t>((value >> 32) & 0xFFu);
            break;
        }
        case GS_REG_SIGNAL:
        case GS_REG_FINISH:
        case GS_REG_LABEL:
        case 0x59:
        case 0x5a:
        case 0x5b:
        case 0x5c:
        case 0x5f:
            d().corePrivileged(regAddr, value); // SIGNAL, FINISH, LABEL and display registers: outside the drawing state
            break;
        case 0x0F: // NOP
            break;
        default:
            Derived::coreDropped("GS register", regAddr);
            break;
        }

        d().coreRegisterWritten(regAddr, value);
    }

    void vertexKick(bool drawing)
    {
        ++m_vtxCount;
        ++m_vtxIndex;


        int needed = 0;
        switch (m_prim.type)
        {
        case GS_PRIM_POINT:
            needed = 1;
            break;
        case GS_PRIM_LINE:
            needed = 2;
            break;
        case GS_PRIM_LINESTRIP:
            needed = 2;
            break;
        case GS_PRIM_TRIANGLE:
            needed = 3;
            break;
        case GS_PRIM_TRISTRIP:
            needed = 3;
            break;
        case GS_PRIM_TRIFAN:
            needed = 3;
            break;
        case GS_PRIM_SPRITE:
            needed = 2;
            break;
        default:
            return;
        }

        if (m_vtxCount < needed)
            return;

        if (drawing && d().coreCanDraw())
            d().coreDraw(buildDrawBatch(needed), needed);

        switch (m_prim.type)
        {
        case GS_PRIM_LINE:
        case GS_PRIM_TRIANGLE:
        case GS_PRIM_SPRITE:
        case GS_PRIM_POINT:
            m_vtxCount = 0;
            break;
        case GS_PRIM_LINESTRIP:
            m_vtxQueue[0] = m_vtxQueue[1];
            m_vtxCount = 1;
            break;
        case GS_PRIM_TRISTRIP:
            m_vtxQueue[0] = m_vtxQueue[1];
            m_vtxQueue[1] = m_vtxQueue[2];
            m_vtxCount = 2;
            break;
        case GS_PRIM_TRIFAN:
            m_vtxQueue[1] = m_vtxQueue[2];
            m_vtxCount = 2;
            break;
        default:
            m_vtxCount = 0;
            break;
        }
    }

    GSPrimitiveBatch buildDrawBatch(int vertexCount) const
    {
        GSPrimitiveBatch batch{};
        batch.vertexCount = static_cast<uint8_t>(std::min(vertexCount, 3));
        for (int i = 0; i < batch.vertexCount; ++i)
            batch.vertices[static_cast<size_t>(i)] = m_vtxQueue[i];
        batch.state.context = m_ctx[m_prim.ctxt ? 1 : 0];
        batch.state.prim = m_prim;
        batch.state.texa = m_texa;
        batch.state.texclut = m_texclut;
        batch.state.pabe = m_pabe;
        batch.state.scanmsk = m_scanmsk;
        batch.state.dimx = m_dimx;
        batch.state.dthe = m_dthe;
        batch.state.colclamp = m_colclamp;
        batch.state.fogR = m_fogR;
        batch.state.fogG = m_fogG;
        batch.state.fogB = m_fogB;
        batch.state.textureWidth = static_cast<uint16_t>(1u << std::min<uint32_t>(batch.state.context.tex0.tw, 10u));
        batch.state.textureHeight = static_cast<uint16_t>(1u << std::min<uint32_t>(batch.state.context.tex0.th, 10u));
        const uint64_t tex1 = batch.state.context.tex1;
        const uint8_t mmag = static_cast<uint8_t>((tex1 >> 5u) & 0x1u);
        const uint8_t mmin = static_cast<uint8_t>((tex1 >> 6u) & 0x7u);
        if (((tex1 >> 2u) & 0x7u) != 0u && mmin >= 2u)
            Derived::coreDropped("GS mipmaps ignored by rasterizer, MXL", (tex1 >> 2u) & 0x7u);
        batch.state.linearFilter = mmag != 0u || mmin == 1u || (mmin & 0x4u) != 0u;
        return batch;
    }

    GSContext m_ctx[2];
    GSPrimReg m_prim{};
    GSPrimReg m_primRegister{};
    GSPrimReg m_prmodeRegister{};

    uint8_t m_curR = 0x80, m_curG = 0x80, m_curB = 0x80, m_curA = 0x80;
    float m_curQ = 1.0f;
    float m_curS = 0.0f, m_curT = 0.0f;
    uint16_t m_curU = 0, m_curV = 0;
    uint8_t m_curFog = 0;
    uint8_t m_fogR = 0, m_fogG = 0, m_fogB = 0;

    bool m_prmodecont = true;
    bool m_pabe = false;
    uint64_t m_scanmsk = 0;
    uint64_t m_dimx = 0;
    uint64_t m_dthe = 0;
    uint64_t m_colclamp = 0;
    GSTexaReg m_texa{0u, false, 0u};
    GSTexClutReg m_texclut{0u, 0u, 0u};

    GSBitBltBuf m_bitbltbuf{};
    GSTrxPos m_trxpos{};
    GSTrxReg m_trxreg{};
    uint32_t m_trxdir = 3;


    GSVertex m_vtxQueue[kMaxVerts];
    int m_vtxCount = 0;
    int m_vtxIndex = 0;
};
