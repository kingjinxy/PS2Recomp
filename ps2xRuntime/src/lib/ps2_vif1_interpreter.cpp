// Based on Blackline Interactive implementation
#include "runtime/ps2_prof.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_vu1.h"
extern uint32_t g_vu1VifWrote[]; // ps2_vu1_core.cpp
#include "ps2_endian.h"
#include "runtime/ps2_dropped.h"
#include <cstring>

bool (*g_vif1NativeHook)(uint32_t imm) = nullptr; // tools/native_chars.cpp: marker VIF code 0x1F
void (*g_vif1Tap)(const uint8_t *data, uint32_t size) = nullptr; // tools/native_chars.cpp: VIF1 stream trace
const uint8_t *g_vif1VuData = nullptr; // VU1 data memory, for the native hook
// tools/native_chars.cpp: runs an MSCAL natively (on VU1 data memory, output through submitGifPacket) instead of VU1; true if it did.
bool (*g_vif1MscalHook)(uint32_t entry, uint32_t itop, uint8_t *vu1Data, PS2Memory *memory) = nullptr;

enum VIFCmd : uint8_t
{
    VIF_NOP = 0x00,
    VIF_STCYCL = 0x01,
    VIF_OFFSET = 0x02,
    VIF_BASE = 0x03,
    VIF_ITOP = 0x04,
    VIF_STMOD = 0x05,
    VIF_MSKPATH3 = 0x06,
    VIF_MARK = 0x07,
    VIF_FLUSHE = 0x10,
    VIF_FLUSH = 0x11,
    VIF_FLUSHA = 0x13,
    VIF_MSCAL = 0x14,
    VIF_MSCALF = 0x15,
    VIF_MSCNT = 0x17,
    VIF_STMASK = 0x20,
    VIF_STROW = 0x30,
    VIF_STCOL = 0x31,
    VIF_MPG = 0x4A,
    VIF_DIRECT = 0x50,
    VIF_DIRECTHL = 0x51,
};

namespace
{
    constexpr uint8_t kGifFmtImage = 2u;

    uint32_t pendingGifImageQwc(const uint8_t *data, uint32_t sizeBytes)
    {
        if (!data || sizeBytes < 16u)
            return 0u;

        uint32_t offset = 0u;
        while (offset + 16u <= sizeBytes)
        {
            uint64_t tagLo = 0u;
            tagLo = Ps2LoadLE<uint64_t>(data + offset);
            offset += 16u;

            const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
            const uint8_t flg = static_cast<uint8_t>((tagLo >> 58) & 0x3u);
            uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
            if (nreg == 0u)
                nreg = 16u;

            uint64_t payloadBytes = 0u;
            if (flg == 0u) // PACKED
            {
                payloadBytes = static_cast<uint64_t>(nloop) * nreg * 16ull;
            }
            else if (flg == 1u) // REGLIST, padded to a quadword
            {
                payloadBytes = static_cast<uint64_t>(nloop) * nreg * 8ull;
                payloadBytes = (payloadBytes + 15ull) & ~15ull;
            }
            else if (flg == kGifFmtImage || flg == 3u) // FLG=3 ("disabled" in the GS manual) behaves exactly like IMAGE: NLOOP qwords of image data.
            {
                payloadBytes = static_cast<uint64_t>(nloop) * 16ull;
                const uint64_t availableBytes = sizeBytes - offset;
                if (payloadBytes > availableBytes)
                {
                    return static_cast<uint32_t>((payloadBytes - availableBytes) / 16ull);
                }
            }
            else
            {
                return 0u;
            }

            if (payloadBytes > static_cast<uint64_t>(sizeBytes - offset))
                return 0u;
            offset += static_cast<uint32_t>(payloadBytes);
        }

        return 0u;
    }
}

namespace
{
    // Source bytes an UNPACK consumes, padded to a word.
    uint32_t vifUnpackBytes(const VIFRegisters &regs, uint8_t opcode, uint8_t num)
    {
        const uint8_t vn = (opcode >> 2) & 0x3;
        const uint8_t vl = opcode & 0x3;
        const uint32_t bitsPerVector = (vl == 3 && vn == 3) ? 16u : (vn + 1u) * (vl == 0 ? 32u : vl == 2 ? 8u : 16u);
        const uint32_t count = (num == 0u) ? 256u : num; // NUM==0 means 256 writes
        uint32_t cl = regs.cycle & 0xFFu;
        uint32_t wl = (regs.cycle >> 8) & 0xFFu;
        cl = cl ? cl : 1u;
        wl = wl ? wl : 1u;
        const uint32_t sourceCount = (cl < wl) ? (count / wl) * cl + std::min(count % wl, cl) : count;
        return (sourceCount * ((bitsPerVector + 7u) / 8u) + 3u) & ~3u;
    }

    // The common UNPACKs: no write mask, no row add, CL >= WL (plain or skipping write). Same writes as vifUnpack() below,
    // which tests every option for every component (PS3: ~40 ns a vector against ~295). Returns false if the UNPACK needs that one.
    bool vifUnpackPlain(const VIFRegisters &regs, uint8_t *vuData, uint32_t addrMask, uint32_t vuAddr,
                        uint8_t opcode, bool zeroExtend, uint8_t num, const uint8_t *src, uint32_t *written)
    {
        const uint32_t mode = regs.mode & 3u, format = opcode & 0xFu;
        const uint32_t cl = (regs.cycle & 0xFFu) ? regs.cycle & 0xFFu : 1u, wl = ((regs.cycle >> 8) & 0xFFu) ? (regs.cycle >> 8) & 0xFFu : 1u;
        if ((opcode & 0x10u) != 0u || mode == 1u || mode == 2u || cl < wl || (format & 3u) == 3u)
            return false;
        auto run = [&](uint32_t bytes, auto &&write)
        {
            uint32_t inCycle = 0u;
            for (uint32_t left = num ? num : 256u; left != 0u; --left)
            {
                vuAddr &= addrMask;
                uint8_t *dst = vuData + vuAddr * 16u;
                if (written)
                    written[vuAddr / 32u] |= 1u << (vuAddr % 32u);
                write(dst, src);
                src += bytes;
                ++vuAddr;
                if (++inCycle == wl)
                    inCycle = 0u, vuAddr += cl - wl;
            }
        };
        auto put = [](uint8_t *dst, uint32_t field, uint32_t v) { Ps2StoreLE<uint32_t>(dst + field * 4u, v); };
        auto w = [](const uint8_t *p, uint32_t i) { return Ps2LoadLE<uint32_t>(p + i * 4u); };
        auto formats = [&](auto &&h, auto &&b) // h, b: 16- and 8-bit component i, extended
        {
            switch (format)
            {
            case 0x0: run(4u, [&](uint8_t *d, const uint8_t *s) { const uint32_t v = w(s, 0); put(d, 0, v), put(d, 1, v), put(d, 2, v), put(d, 3, v); }); break;
            case 0x1: run(2u, [&](uint8_t *d, const uint8_t *s) { const uint32_t v = h(s, 0); put(d, 0, v), put(d, 1, v), put(d, 2, v), put(d, 3, v); }); break;
            case 0x2: run(1u, [&](uint8_t *d, const uint8_t *s) { const uint32_t v = b(s, 0); put(d, 0, v), put(d, 1, v), put(d, 2, v), put(d, 3, v); }); break;
            case 0x4: run(8u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = w(s, 0), y = w(s, 1); put(d, 0, x), put(d, 1, y), put(d, 2, x), put(d, 3, y); }); break;
            case 0x5: run(4u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = h(s, 0), y = h(s, 1); put(d, 0, x), put(d, 1, y), put(d, 2, x), put(d, 3, y); }); break;
            case 0x6: run(2u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = b(s, 0), y = b(s, 1); put(d, 0, x), put(d, 1, y), put(d, 2, x), put(d, 3, y); }); break;
            case 0x8: run(12u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = w(s, 0), y = w(s, 1), z = w(s, 2); put(d, 0, x), put(d, 1, y), put(d, 2, z); }); break;
            case 0x9: run(6u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = h(s, 0), y = h(s, 1), z = h(s, 2); put(d, 0, x), put(d, 1, y), put(d, 2, z); }); break;
            case 0xA: run(3u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = b(s, 0), y = b(s, 1), z = b(s, 2); put(d, 0, x), put(d, 1, y), put(d, 2, z); }); break;
            case 0xC: run(16u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = w(s, 0), y = w(s, 1), z = w(s, 2), v = w(s, 3); put(d, 0, x), put(d, 1, y), put(d, 2, z), put(d, 3, v); }); break;
            case 0xD: run(8u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = h(s, 0), y = h(s, 1), z = h(s, 2), v = h(s, 3); put(d, 0, x), put(d, 1, y), put(d, 2, z), put(d, 3, v); }); break;
            case 0xE: run(4u, [&](uint8_t *d, const uint8_t *s) { const uint32_t x = b(s, 0), y = b(s, 1), z = b(s, 2), v = b(s, 3); put(d, 0, x), put(d, 1, y), put(d, 2, z), put(d, 3, v); }); break;
            }
        };
        if (zeroExtend)
            formats([](const uint8_t *p, uint32_t i) { return uint32_t(Ps2LoadLE<uint16_t>(p + i * 2u)); }, [](const uint8_t *p, uint32_t i) { return uint32_t(p[i]); });
        else
            formats([](const uint8_t *p, uint32_t i) { return uint32_t(int32_t(int16_t(Ps2LoadLE<uint16_t>(p + i * 2u)))); }, [](const uint8_t *p, uint32_t i) { return uint32_t(int32_t(int8_t(p[i]))); });
        return true;
    }

    // Writes one UNPACK into VU data memory. vuAddr is in quadwords and wraps at addrMask.
    // written: if set, a bit per quadword the unpack writes.
    void vifUnpack(VIFRegisters &regs, uint8_t *vuData, uint32_t addrMask, uint32_t vuAddr,
                   uint8_t opcode, bool zeroExtend, uint8_t num, const uint8_t *srcBase, uint32_t *written = nullptr)
    {
        const uint8_t vn = (opcode >> 2) & 0x3;
        const uint8_t vl = opcode & 0x3;
        const bool maskEnable = (opcode & 0x10u) != 0u;
        const int components = vn + 1;
        const int bitsPerComponent = vl == 0 ? 32 : vl == 2 ? 8 : (vl == 3 && vn == 3) ? 4 : 16;
        const uint32_t bytesPerVector = ((vl == 3 && vn == 3 ? 16 : components * bitsPerComponent) + 7) / 8;
        const uint32_t writeVectorCount = (num == 0u) ? 256u : num;
        uint32_t cl = regs.cycle & 0xFFu;
        uint32_t wl = (regs.cycle >> 8) & 0xFFu;
        cl = cl ? cl : 1u;
        wl = wl ? wl : 1u;
        const uint32_t sourceVectorCount = (cl < wl) ? (writeVectorCount / wl) * cl + std::min(writeVectorCount % wl, cl) : writeVectorCount;

    uint32_t srcIndex = 0u;
    for (uint32_t writeIndex = 0; writeIndex < writeVectorCount; ++writeIndex)
    {
        const uint32_t cyclePos = writeIndex % wl;
        const bool sourceAvailable = (cl >= wl) || (cyclePos < cl);

        uint32_t destVec = 0;
        if (cl >= wl)
        {
            destVec = (vuAddr + (writeIndex / wl) * cl + cyclePos) & addrMask;
        }
        else
        {
            destVec = (vuAddr + writeIndex) & addrMask;
        }

        const uint32_t destOff = destVec * 16u;
        if (written)
            written[destVec / 32u] |= 1u << (destVec % 32u);

        uint32_t lanes[4] = {0u, 0u, 0u, 0u};
        Ps2LoadArr<uint32_t>(lanes, vuData + destOff, 4);
        uint32_t decompressed[4] = {lanes[0], lanes[1], lanes[2], lanes[3]};
        bool decoded = false;

        const uint8_t *srcVec = nullptr;
        if (sourceAvailable && srcIndex < sourceVectorCount)
        {
            srcVec = srcBase + srcIndex * bytesPerVector;
            ++srcIndex;
            decoded = true;
        }

        auto extend16 = [&](uint16_t raw) -> uint32_t
        {
            if (zeroExtend)
                return static_cast<uint32_t>(raw);
            return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(raw)));
        };

        auto extend8 = [&](uint8_t raw) -> uint32_t
        {
            if (zeroExtend)
                return static_cast<uint32_t>(raw);
            return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(raw)));
        };

        bool handledFormat = true;
        if (!decoded)
        {
            handledFormat = false;
        }
        else if (vl == 0u)
        {
            if (components == 1)
            {
                uint32_t scalar = 0;
                scalar = Ps2LoadLE<uint32_t>(srcVec);
                decompressed[0] = scalar;
                decompressed[1] = scalar;
                decompressed[2] = scalar;
                decompressed[3] = scalar;
            }
            else
            {
                const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                for (uint32_t c = 0; c < limit; ++c)
                {
                    uint32_t scalar = 0;
                    scalar = Ps2LoadLE<uint32_t>(srcVec + c * 4u);
                    decompressed[c] = scalar;
                }
            }
        }
        else if (vl == 1u)
        {
            if (components == 1)
            {
                uint16_t raw = 0;
                raw = Ps2LoadLE<uint16_t>(srcVec);
                const uint32_t scalar = extend16(raw);
                decompressed[0] = scalar;
                decompressed[1] = scalar;
                decompressed[2] = scalar;
                decompressed[3] = scalar;
            }
            else
            {
                const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                for (uint32_t c = 0; c < limit; ++c)
                {
                    uint16_t raw = 0;
                    raw = Ps2LoadLE<uint16_t>(srcVec + c * 2u);
                    decompressed[c] = extend16(raw);
                }
            }
        }
        else if (vl == 2u)
        {
            if (components == 1)
            {
                const uint32_t scalar = extend8(srcVec[0]);
                decompressed[0] = scalar;
                decompressed[1] = scalar;
                decompressed[2] = scalar;
                decompressed[3] = scalar;
            }
            else
            {
                const uint32_t limit = (components > 4) ? 4u : static_cast<uint32_t>(components);
                for (uint32_t c = 0; c < limit; ++c)
                {
                    decompressed[c] = extend8(srcVec[c]);
                }
            }
        }
        else if (vl == 3u && vn == 3u)
        {
            // V4-5: packed color-like format in a single 16-bit value.
            uint16_t packed = 0;
            packed = Ps2LoadLE<uint16_t>(srcVec);
            decompressed[0] = (packed & 0x1Fu) << 3;
            decompressed[1] = ((packed >> 5) & 0x1Fu) << 3;
            decompressed[2] = ((packed >> 10) & 0x1Fu) << 3;
            decompressed[3] = ((packed >> 15) & 0x01u) << 7;
        }
        else
        {
            handledFormat = false;
        }

        // V2 repeats its two values into z and w.
        if (handledFormat && vn == 1u)
            decompressed[2] = decompressed[0], decompressed[3] = decompressed[1];

        if (!handledFormat && decoded)
            ps2Dropped("vif1 unpack unknown format, opcode", opcode);

        // Unknown compressed format fallback: preserve legacy raw-copy behavior.
        if (!handledFormat && decoded && !maskEnable && (regs.mode == 0u || regs.mode == 3u))
        {
            uint32_t copyBytes = (bytesPerVector < 16u) ? bytesPerVector : 16u;
            std::memcpy(vuData + destOff, srcVec, copyBytes);
            continue;
        }

        const bool canAdd = (vl != 3u || vn != 3u);
        const uint32_t mode = regs.mode & 3u;
        const uint32_t colIdx = (cyclePos > 3u) ? 3u : cyclePos;
        const uint32_t maskCycle = (cyclePos > 3u) ? 3u : cyclePos;

        for (uint32_t field = 0u; field < 4u; ++field)
        {
            uint32_t maskSpec = 0u;
            if (maskEnable)
            {
                const uint32_t shift = ((maskCycle * 4u) + field) * 2u;
                maskSpec = (regs.mask >> shift) & 0x3u;
            }

            // In fill-write cycles with suspended source reads, treat raw-data selections as row-fill.
            if (!decoded && maskSpec == 0u)
                maskSpec = 1u;

            uint32_t writeVal = lanes[field];
            if (maskSpec == 0u)
            {
                if (handledFormat)
                {
                    writeVal = decompressed[field];
                    if (canAdd && (mode == 1u || mode == 2u))
                    {
                        writeVal = writeVal + regs.row[field];
                        if (mode == 2u)
                            regs.row[field] = writeVal;
                    }
                }
            }
            else if (maskSpec == 1u)
            {
                writeVal = regs.row[field];
            }
            else if (maskSpec == 2u)
            {
                writeVal = regs.col[colIdx];
            }
            else
            {
                continue; // write-protect
            }

            lanes[field] = writeVal;
        }

        Ps2StoreArr<uint32_t>(vuData + destOff, lanes, 4);
    }
    }
}

void PS2Memory::processVIF0Data(uint32_t srcPhys, uint32_t sizeBytes)
{
    if (sizeBytes == 0u || srcPhys >= PS2_RAM_SIZE)
        return;

    const uint64_t requestedEnd = static_cast<uint64_t>(srcPhys) + static_cast<uint64_t>(sizeBytes);
    if (requestedEnd > static_cast<uint64_t>(PS2_RAM_SIZE))
        sizeBytes = PS2_RAM_SIZE - srcPhys;

    processVIF0Data(m_rdram + srcPhys, sizeBytes);
}

void PS2Memory::processVIF0Data(const uint8_t *data, uint32_t sizeBytes)
{
    if (sizeBytes == 0u)
        return;

    std::vector<uint8_t> joined;
    if (!m_vif0Pending.empty())
    {
        joined.swap(m_vif0Pending);
        joined.insert(joined.end(), data, data + sizeBytes);
        data = joined.data();
        sizeBytes = static_cast<uint32_t>(joined.size());
    }
    uint32_t pos = 0;
    while (pos + 4 <= sizeBytes)
    {
        const uint32_t cmdPos = pos;
        // A command cut off by the end of this transfer is finished by the next one.
        auto stash = [&] { m_vif0Pending.assign(data + cmdPos, data + sizeBytes); };
        uint32_t cmd = 0u;
        cmd = Ps2LoadLE<uint32_t>(data + pos);
        pos += 4u;

        const uint8_t opcode = static_cast<uint8_t>((cmd >> 24) & 0x7Fu);
        const uint16_t imm = static_cast<uint16_t>(cmd & 0xFFFFu);
        const uint8_t num = static_cast<uint8_t>((cmd >> 16) & 0xFFu);
        const bool irq = (cmd & 0x80000000u) != 0u;

        vif0_regs.code = cmd;
        vif0_regs.num = num;
        if (irq)
            vif0_regs.stat |= (1u << 11);

        if (opcode == VIF_NOP)
        {
            continue;
        }
        else if (opcode == VIF_STCYCL)
        {
            vif0_regs.cycle = imm;
            continue;
        }
        else if (opcode == VIF_ITOP)
        {
            vif0_regs.itops = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_STMOD)
        {
            vif0_regs.mode = imm & 3u;
            continue;
        }
        else if (opcode == VIF_MARK)
        {
            vif0_regs.mark = imm;
            vif0_regs.stat |= (1u << 6);
            continue;
        }
        else if (opcode == VIF_FLUSHE || opcode == VIF_FLUSH || opcode == VIF_FLUSHA)
        {
            continue;
        }
        else if (opcode == VIF_STMASK)
        {
            if (pos + 4u > sizeBytes)
            {
                stash();
                break;
            }
            vif0_regs.mask = Ps2LoadLE<std::remove_cvref_t<decltype(vif0_regs.mask)>>(data + pos);
            pos += 4u;
            continue;
        }
        else if (opcode == VIF_STROW)
        {
            if (pos + 16u > sizeBytes)
            {
                stash();
                break;
            }
            Ps2LoadArr<uint32_t>(vif0_regs.row, data + pos, 4);
            pos += 16u;
            continue;
        }
        else if (opcode == VIF_STCOL)
        {
            if (pos + 16u > sizeBytes)
            {
                stash();
                break;
            }
            Ps2LoadArr<uint32_t>(vif0_regs.col, data + pos, 4);
            pos += 16u;
            continue;
        }
        else if (opcode == VIF_MPG)
        {
            const uint32_t destAddr = static_cast<uint32_t>(imm & 0x1FFu) * 8u;
            const uint32_t instructionCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);
            const uint32_t mpgBytes = instructionCount * 8u;
            if (pos + mpgBytes > sizeBytes)
            {
                stash();
                break;
            }
            uint32_t copyBytes = 0u;
            if (m_vu0Code && destAddr < PS2_VU0_CODE_SIZE && mpgBytes > 0u)
            {
                copyBytes = mpgBytes;
                if (destAddr + copyBytes > PS2_VU0_CODE_SIZE)
                    copyBytes = PS2_VU0_CODE_SIZE - destAddr;
                std::memcpy(m_vu0Code + destAddr, data + pos, copyBytes);
                markVU0CodeModified();
            }

            pos += mpgBytes;
            continue;
        }
        else if ((opcode & 0x60u) == 0x60u)
        {
            const uint32_t totalBytes = vifUnpackBytes(vif0_regs, opcode, num);
            if (pos + totalBytes > sizeBytes)
            {
                stash();
                break;
            }
            // VIF0 has no TOPS register, so the FLG bit is ignored.
            if (m_vu0Data && !vifUnpackPlain(vif0_regs, m_vu0Data, PS2_VU0_DATA_SIZE / 16u - 1u, imm & 0x3FFu,
                                             opcode, (imm & 0x4000u) != 0u, num, data + pos, nullptr))
                vifUnpack(vif0_regs, m_vu0Data, PS2_VU0_DATA_SIZE / 16u - 1u, imm & 0x3FFu,
                          opcode, (imm & 0x4000u) != 0u, num, data + pos);
            pos += totalBytes;
            continue;
        }
        else if (opcode == VIF_MSCAL || opcode == VIF_MSCALF || opcode == VIF_MSCNT)
        {
            vif0_regs.itop = vif0_regs.itops & 0x3FFu;
            if (m_vu0MscalCallback)
                m_vu0MscalCallback(imm * 8u, opcode == VIF_MSCNT, vif0_regs.itop);
            else
                ps2Dropped("vif0 MSCAL without a VU0", opcode);
            continue;
        }
        else
        {
            ps2Dropped("vif0 opcode (rest of stream abandoned)", opcode);
            break;
        }
    }
}

void PS2Memory::processVIF1Data(uint32_t srcPhys, uint32_t sizeBytes)
{
    if (sizeBytes == 0u || srcPhys >= PS2_RAM_SIZE)
        return;

    const uint64_t requestedEnd = static_cast<uint64_t>(srcPhys) + static_cast<uint64_t>(sizeBytes);
    if (requestedEnd > static_cast<uint64_t>(PS2_RAM_SIZE))
        sizeBytes = PS2_RAM_SIZE - srcPhys;

    processVIF1Data(m_rdram + srcPhys, sizeBytes);
}

void PS2Memory::processVIF1Data(const uint8_t *data, uint32_t sizeBytes)
{
    ps2prof::Scope profScope(ps2prof::DMA);
    if (sizeBytes == 0u)
        return;

    if (g_vif1Tap)
        g_vif1Tap(data, sizeBytes);

    std::vector<uint8_t> joined;
    if (!m_vif1Pending.empty())
    {
        joined.swap(m_vif1Pending);
        joined.insert(joined.end(), data, data + sizeBytes);
        data = joined.data();
        sizeBytes = static_cast<uint32_t>(joined.size());
    }

    // DIRECT payload: continues a GIF IMAGE whose tag came earlier (PATH2 keeps the image state between DIRECTs), or is a new GIF packet.
    auto feedDirectPayload = [&](const uint8_t *src, uint32_t qw, bool directHl)
    {
        while (qw != 0u)
        {
            if (m_vif1PendingPath2ImageQwc != 0u)
            {
                const uint32_t chunkQw = std::min<uint32_t>(m_vif1PendingPath2ImageQwc, qw);
                std::vector<uint8_t> imagePacket(16u + static_cast<size_t>(chunkQw) * 16u, 0u);
                const uint64_t imageTag =
                    static_cast<uint64_t>(chunkQw & 0x7FFFu) |
                    ((m_vif1PendingPath2ImageQwc == chunkQw) ? (1ull << 15) : 0ull) |
                    (static_cast<uint64_t>(kGifFmtImage) << 58);
                Ps2StoreLE(imagePacket.data(), imageTag);
                std::memcpy(imagePacket.data() + 16u, src, static_cast<size_t>(chunkQw) * 16u);
                submitGifPacket(GifPathId::Path2, imagePacket.data(), static_cast<uint32_t>(imagePacket.size()), true, m_vif1PendingPath2DirectHl);
                src += chunkQw * 16u;
                qw -= chunkQw;
                m_vif1PendingPath2ImageQwc -= chunkQw;
                continue;
            }
            submitGifPacket(GifPathId::Path2, src, qw * 16u, true, directHl);
            m_vif1PendingPath2ImageQwc = pendingGifImageQwc(src, qw * 16u);
            m_vif1PendingPath2DirectHl = directHl;
            return;
        }
    };

    uint32_t pos = 0;

    while (pos + 4 <= sizeBytes)
    {
        const uint32_t cmdPos = pos;
        // A command cut off by the end of this transfer is finished by the next one.
        auto stash = [&] { m_vif1Pending.assign(data + cmdPos, data + sizeBytes); };
        if (m_vif1DirectRemainQw != 0u)
        {
            // The rest of a DIRECT payload that did not fit in the previous call.
            const uint32_t takeQw = std::min<uint32_t>(m_vif1DirectRemainQw, (sizeBytes - pos) / 16u);
            if (takeQw == 0u)
            {
                stash();
                break;
            }
            feedDirectPayload(data + pos, takeQw, m_vif1PendingPath2DirectHl);
            pos += takeQw * 16u;
            m_vif1DirectRemainQw -= takeQw;
            continue;
        }

        uint32_t cmd;
        cmd = Ps2LoadLE<uint32_t>(data + pos);
        pos += 4;

        uint8_t opcode = (cmd >> 24) & 0x7F;
        uint16_t imm = cmd & 0xFFFF;
        uint8_t num = (cmd >> 16) & 0xFF;
        const bool irq = (cmd & 0x80000000u) != 0u;

        // Track most-recent command for VIFn_CODE emulation.
        vif1_regs.code = cmd;
        vif1_regs.num = num;
        if (irq)
            vif1_regs.stat |= (1u << 11); // INT

        if (opcode == VIF_NOP)
        {
            continue;
        }
        else if (opcode == VIF_STCYCL)
        {
            vif1_regs.cycle = imm;
            continue;
        }
        else if (opcode == VIF_OFFSET)
        {
            // VIF double-buffer setup. OFFSET clears DBF and resets TOPS to BASE.
            // Do not rewrite BASE from the previous TOPS value.
            vif1_regs.ofst = imm & 0x3FFu;
            vif1_regs.tops = vif1_regs.base & 0x3FFu;
            vif1_regs.stat &= ~(1u << 7); // clear DBF
            continue;
        }
        else if (opcode == VIF_BASE)
        {
            // BASE only updates the base register. TOPS changes on OFFSET/MSCAL.
            vif1_regs.base = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_ITOP)
        {
            // ITOP VIFcode writes pending ITOPS; VU XITOP observes it after MSCAL/MSCNT.
            vif1_regs.itops = imm & 0x3FFu;
            continue;
        }
        else if (opcode == VIF_STMOD)
        {
            vif1_regs.mode = imm & 3u;
            continue;
        }
        else if (opcode == VIF_MSKPATH3)
        {
            // VIF command docs: MSKPATH3 uses IMMEDIATE bit 15.
            const bool wasMasked = m_path3Masked;
            m_path3Masked = (imm & 0x8000u) != 0u;
            if (wasMasked && !m_path3Masked)
                flushMaskedPath3Packets();
            continue;
        }
        else if (opcode == VIF_MARK)
        {
            vif1_regs.mark = imm;
            vif1_regs.stat |= (1u << 6); // MRK
            continue;
        }
        else if (opcode == VIF_FLUSHE || opcode == VIF_FLUSH || opcode == VIF_FLUSHA)
        {
            vu1Wait(); // what VU1 wrote must be in place before the VIF writes again
            continue;
        }
        else if (opcode == VIF_MSCAL || opcode == VIF_MSCALF)
        {
            vu1Wait();
            uint32_t startPC = (uint32_t)imm * 8u;

            const uint32_t runTop = vif1_regs.tops & 0x3FFu;
            const uint32_t runItop = vif1_regs.itops & 0x3FFu;
            vif1_regs.top = runTop;
            vif1_regs.itop = runItop;

            const bool dbf = (vif1_regs.stat & (1u << 7)) != 0u;
            if (dbf)
                vif1_regs.tops = vif1_regs.base & 0x3FFu;
            else
                vif1_regs.tops = (vif1_regs.base + vif1_regs.ofst) & 0x3FFu;
            vif1_regs.stat ^= (1u << 7); // toggle DBF

            if (g_vif1MscalHook && g_vif1MscalHook(imm, runItop, m_vu1Data, this))
                continue;
            if (m_vu1MscalCallback)
                m_vu1MscalCallback(startPC, runTop, runItop);
            continue;
        }
        else if (opcode == VIF_MSCNT)
        {
            vu1Wait();
            const uint32_t runTop = vif1_regs.tops & 0x3FFu;
            const uint32_t runItop = vif1_regs.itops & 0x3FFu;
            vif1_regs.top = runTop;
            vif1_regs.itop = runItop;

            const bool dbf = (vif1_regs.stat & (1u << 7)) != 0u;
            if (dbf)
                vif1_regs.tops = vif1_regs.base & 0x3FFu;
            else
                vif1_regs.tops = (vif1_regs.base + vif1_regs.ofst) & 0x3FFu;
            vif1_regs.stat ^= (1u << 7); // toggle DBF

            if (m_vu1MscntCallback)
                m_vu1MscntCallback(runTop, runItop);
            continue;
        }
        else if (opcode == VIF_STMASK)
        {
            if (pos + 4 > sizeBytes)
            {
                stash();
                break;
            }
            uint32_t maskValue = 0;
            maskValue = Ps2LoadLE<uint32_t>(data + pos);
            vif1_regs.mask = maskValue;
            pos += 4;
            continue;
        }
        else if (opcode == VIF_STROW)
        {
            if (pos + 16 > sizeBytes)
            {
                stash();
                break;
            }
            Ps2LoadArr<uint32_t>(vif1_regs.row, data + pos, 4);
            pos += 16;
            continue;
        }
        else if (opcode == VIF_STCOL)
        {
            if (pos + 16 > sizeBytes)
            {
                stash();
                break;
            }
            Ps2LoadArr<uint32_t>(vif1_regs.col, data + pos, 4);
            pos += 16;
            continue;
        }
        else if (opcode == VIF_MPG)
        {
            uint32_t destAddr = (uint32_t)imm * 8u;
            const uint32_t instructionCount = (num == 0u) ? 256u : static_cast<uint32_t>(num);
            const uint32_t mpgBytes = instructionCount * 8u;
            if (pos + mpgBytes > sizeBytes)
            {
                stash();
                break;
            }
            vu1Wait();
            if (m_vu1Code && destAddr < PS2_VU1_CODE_SIZE && mpgBytes > 0)
            {
                uint32_t copyBytes = mpgBytes;
                if (destAddr + copyBytes > PS2_VU1_CODE_SIZE)
                    copyBytes = PS2_VU1_CODE_SIZE - destAddr;
                std::memcpy(m_vu1Code + destAddr, data + pos, copyBytes);
                markVU1CodeModified();
            }
            else
                ps2Dropped("vif1 MPG out of range, address", destAddr);
            pos += mpgBytes;
            continue;
        }
        else if (opcode == VIF_DIRECT || opcode == VIF_DIRECTHL)
        {
            uint32_t qwCount = imm;
            if (qwCount == 0)
                qwCount = 65536;
            const uint32_t availableQw = (sizeBytes - pos) / 16u;
            const uint32_t takeQw = std::min(qwCount, availableQw);
            const bool directHl = (opcode == VIF_DIRECTHL);
            m_vif1PendingPath2DirectHl = directHl;
            feedDirectPayload(data + pos, takeQw, directHl);
            pos += takeQw * 16u;
            m_vif1DirectRemainQw = qwCount - takeQw;
            if (m_vif1DirectRemainQw != 0u)
            {
                break;
            }
            continue;
        }
        else if ((opcode & 0x60) == 0x60)
        {
            const uint32_t totalBytes = vifUnpackBytes(vif1_regs, opcode, num);
            if (pos + totalBytes > sizeBytes)
            {
                stash();
                break;
            }
            uint32_t vuAddr = imm & 0x3FFu;
            if ((imm & 0x8000u) != 0u)
                vuAddr += vif1_regs.tops & 0x3FFu;
            if (m_vu1Data && !vifUnpackPlain(vif1_regs, m_vu1Data, PS2_VU1_DATA_SIZE / 16u - 1u, vuAddr, opcode,
                                             (imm & 0x4000u) != 0u, num, data + pos, g_vu1Pending ? g_vu1VifWrote : nullptr))
                vifUnpack(vif1_regs, m_vu1Data, PS2_VU1_DATA_SIZE / 16u - 1u, vuAddr,
                          opcode, (imm & 0x4000u) != 0u, num, data + pos, g_vu1Pending ? g_vu1VifWrote : nullptr);
            pos += totalBytes;
            continue;
        }
        else if (opcode == 0x1F && g_vif1NativeHook)
        {
            vu1Wait(); // native draws follow everything VU1 output before them
            g_vif1VuData = m_vu1Data;
            g_vif1NativeHook(imm);
            continue;
        }
        else
        {
            ps2Dropped("vif1 opcode", opcode);
            continue;
        }
    }
}
