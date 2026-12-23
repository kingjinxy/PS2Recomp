// Draws the game's primitives on the RSX. Wraps the CPU backend, which still owns GS local memory: uploads, palettes
// and texture decoding happen there. The three framebuffer pages the game draws into (0, 128, 256) are RSX surfaces.
// The draw conversion is the one checked against recorded frames on hardware (tools/ps3-rsx-test).
// All RSX commands are issued under g_lock: draws from the GS caller's thread, the display pass from the host's
// present thread.
#include "gs_rsx_backend.h"
#include "gs_async_backend.h"
#include "runtime/ps2_vif_thread.h"
#include "runtime/ps2_prof.h"
#include "gs_rsx_shaders.h"
#include "ps2_thread.h"
#include "runtime/gs/gs_cpu_backend.h"
#include "runtime/ps2_memory.h"
#include <malloc.h>
#include <unistd.h>
#include <sys/time.h>
#include <algorithm>
#include <cstring>
#include <iostream>
#include <map>
#include <mutex>
#include <string>
#include <vector>
#include <rsx/rsx.h>
#include <sys/spu.h>
#include "gs_upload_tiles.h"
#include "dma_gather_job.h"
#include "runtime/gs/ps2_gs_memory.h"

gcmContextData *ps3RsxContext();                       // ps3_host.cpp; nullptr unless enabled
// show draws the picture into the given buffer and then calls flip, all while no other thread issues RSX commands
void ps3RsxSetShow(void (*show)(u32 colorOffset, u32 width, u32 height, void (*flip)()));
void ps3RequestQuit(); // ps3_host.cpp

extern "C" const unsigned char spu_upload_elf[]; // tools/vu_spu/game.sh

// CT32 uploads into GS memory on the sixth SPU (on unless USRDIR/no_gs_spu exists; USRDIR/gs_spu_verify checks each) (gs_upload_tiles.h), called from GSMem::UploadRect on the GS thread,
// which blocks on the SPU's event meanwhile and so leaves the PPU to the game and VIF threads. Byte for byte what
// UploadRect writes (tools/gs_upload_check.cpp); uploads whose tiles could alias each other stay on the PPU.
void ps3StopAtExit(uint32_t spuGroup); // ps3_host.cpp
namespace spuUpload
{
    GsUploadJob job;
    sys_spu_thread_t thread;
    bool dead = false, verify = false, started = false;
    uint64_t jobs = 0, ticks = 0, pxSpu = 0, refused = 0, pxRefused = 0, verified = 0, mismatches = 0; // since the last report
    std::vector<u8> expect(GSMem::MEMORY_SIZE);

    // Calls f(base) for each 8 KB stretch of GS memory an upload that fits can write: the same tiles gsUploadTiles visits.
    template <class F>
    void eachTile(u32 bp, u32 bw, u32 x0, u32 y0, u32 rrw, u32 c, u32 r, u32 px, F f)
    {
        const u32 yA = y0 + r, yB = y0 + (r * rrw + c + px - 1) / rrw;
        for (u32 ty = yA / 32; ty <= yB / 32; ++ty)
            for (u32 tx = x0 / 64; tx <= (x0 + rrw - 1) / 64; ++tx)
                f(((bp / 32 + ty * bw + tx) * 2048 + bp % 32 * 64) * 4);
    }

    bool run(u8 *vram, u32 bp, u32 bw, u32 x0, u32 y0, u32 rrw, u32 c, u32 r, u32 px, const u8 *src)
    {
        if (dead || reinterpret_cast<uintptr_t>(vram) & 15 || !gsUploadTilesFit(bp, bw, x0, y0, rrw, c, r, px))
            return ++refused, pxRefused += px, false;
        if (verify)
        {
            // What the PPU loop writes, on a copy of GS memory, to compare with the SPU's result.
            // Only the tiles it can touch: gsUploadTilesFit keeps every write inside them.
            eachTile(bp, bw, x0, y0, rrw, c, r, px, [&](u32 base) { std::memcpy(&expect[base], vram + base, 8192); });
            GSMem::UploadRectCT32Override = nullptr;
            GSMem::UploadRect(expect.data(), 0, bp, bw, x0, y0, rrw, c, r, px, src);
            GSMem::UploadRectCT32Override = run;
        }
        job.vramEa = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(vram));
        job.srcEa = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(src));
        job.bp = bp, job.bw = bw, job.x0 = x0, job.y0 = y0, job.rrw = rrw, job.c = c, job.r = r, job.px = px;
        const uint32_t seq = ++job.seq;
        __sync_synchronize();
        if (sysSpuThreadWriteMb(thread, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&job))))
            return dead = true, false;
        // An upload takes the SPU well under a millisecond; waking from an event on a busy PPU took ~2.5 ms. So poll,
        // at low SMT priority so the other hardware thread keeps most of the core, and sleep between looks after 5 ms.
        for (const uint64_t t0 = __builtin_ppc_get_timebase(); job.done != seq;)
        {
            const uint64_t waited = __builtin_ppc_get_timebase() - t0;
            if (waited > 10 * 79800000ull)
            {
                // Only if the SPU had stopped would the PPU's rewrite of the same pixels be safe; it is the best left.
                std::cerr << "[gs-spu] the upload SPU did not answer; uploads back on the PPU" << std::endl;
                return dead = true, false;
            }
            if (waited > 399000)
                usleep(100);
            else
                asm volatile("or 1,1,1\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31"); // low priority, then db16cyc x16: the other hardware thread gets the core
        }
        asm volatile("or 2,2,2"); // back to normal priority
        __sync_synchronize();
        ++jobs, ticks += job.ticks, pxSpu += px;
        bool same = true;
        if (verify)
            ++verified, eachTile(bp, bw, x0, y0, rrw, c, r, px, [&](u32 base) { same = same && !std::memcmp(vram + base, &expect[base], 8192); });
        if (!same)
        {
            if (++mismatches <= 5)
                std::cerr << "[gs-spu] MISMATCH: bp " << bp << " bw " << bw << " x0 " << x0 << " y0 " << y0 << " rrw " << rrw << " c " << c << " r " << r << " px " << px << std::endl;
            eachTile(bp, bw, x0, y0, rrw, c, r, px, [&](u32 base) { std::memcpy(vram + base, &expect[base], 8192); }); // carry on with the PPU's result
        }
        return true;
    }

    void report()
    {
        if (!jobs && !refused)
            return;
        std::cerr << "[gs-spu] uploads on the SPU " << jobs << " (" << pxSpu * 4 / 1024 << " KB, SPU busy " << ticks / 79800 << " ms), refused " << refused
                  << " (" << pxRefused * 4 / 1024 << " KB)";
        if (verify)
            std::cerr << ", verified " << verified << ", mismatches " << mismatches;
        std::cerr << std::endl;
        jobs = ticks = pxSpu = refused = pxRefused = verified = 0;
    }

    void start()
    {
        static sysSpuImage image;
        sysSpuThreadGroupAttribute group{4, "gsup", 0, {0}};
        sysSpuThreadAttribute attr{"gsup", 5, SPU_THREAD_ATTR_NONE};
        sysSpuThreadArgument arg{};
        sys_spu_group_t id;
        sysSpuInitialize(6, 0); // also done by the VU SPUs; a second call changes nothing
        GSMem::InitLookupTables(); // otherwise filled when the CPU backend is made, after this
        std::memcpy(job.tab, &GSMem::PageTableC32[0], sizeof job.tab);
        int err = sysSpuThreadGroupCreate(&id, 1, 100, &group);
        if (!err)
            err = sysSpuImageImport(&image, spu_upload_elf, 0);
        if (!err)
            err = sysSpuThreadInitialize(&thread, id, 0, &image, &attr, &arg);
        if (!err)
            err = sysSpuThreadGroupStart(id);
        if (!err)
            ps3StopAtExit(id);
        if (err)
        {
            std::cerr << "[gs-spu] could not start the upload SPU (" << err << "); uploads on the PPU" << std::endl;
            return;
        }
        started = true;
        GSMem::UploadRectCT32Override = run;
        verify = access("/dev_hdd0/game/SH2PS3000/USRDIR/gs_spu_verify", F_OK) == 0;
        std::cerr << "[gs-spu] CT32 uploads on an SPU" << (verify ? ", each checked against the PPU loop" : "") << std::endl;
    }
}

// DMA chain copies on an SPU (DmaGatherOverride, runtime/ps2_memory.h): the PPU copied ~300 MB/s, waiting on memory.
// Run by the upload SPU's program (all six SPUs are taken): its mailbox word is the job's address with bit 0 set.
// Started after the upload SPU, on unless USRDIR/no_dma_spu exists;
// USRDIR/dma_spu_verify compares each copy with the PPU's. Copies from any other thread than the first stay on the PPU.
namespace spuGather
{
    DmaGatherJob job;
    bool dead = false, verify = false;
    volatile int busy = 0;
    uint64_t jobs = 0, bytes = 0, refused = 0, verified = 0, mismatches = 0; // since the last report

    bool run(uint8_t *dst, const DmaSeg *segs, uint32_t count, uint32_t total)
    {
        if (dead || (reinterpret_cast<uintptr_t>(dst) | reinterpret_cast<uintptr_t>(segs)) & 15)
            return ++refused, false;
        if (__sync_lock_test_and_set(&busy, 1))
            return ++refused, false;
        job.segsEa = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(segs));
        job.count = count, job.total = total;
        job.dstEa = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(dst));
        const uint32_t seq = ++job.seq;
        __sync_synchronize();
        if (sysSpuThreadWriteMb(spuUpload::thread, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&job)) | 1u))
            return dead = true, __sync_lock_release(&busy), false;
        // Same wait as the uploads: poll at low SMT priority, sleep between looks after 5 ms, give up after 10 s.
        for (const uint64_t t0 = __builtin_ppc_get_timebase(); job.done != seq;)
        {
            const uint64_t waited = __builtin_ppc_get_timebase() - t0;
            if (waited > 10 * 79800000ull)
            {
                std::cerr << "[dma-spu] the gather SPU did not answer; copies back on the PPU" << std::endl;
                return dead = true, __sync_lock_release(&busy), false;
            }
            if (waited > 399000)
                usleep(100);
            else
                asm volatile("or 1,1,1\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31\n\tor 31,31,31"); // low priority, then db16cyc x16: the other hardware thread gets the core
        }
        asm volatile("or 2,2,2");
        __sync_synchronize();
        __sync_lock_release(&busy);
        ++jobs, bytes += total;
        if (verify)
        {
            ++verified;
            const uint8_t *out = dst;
            bool same = true;
            for (uint32_t i = 0; i < count; out += segs[i].len, ++i)
                same = same && !std::memcmp(out, reinterpret_cast<const uint8_t *>(static_cast<uintptr_t>(segs[i].ea)), segs[i].len);
            if (!same && ++mismatches <= 5)
                std::cerr << "[dma-spu] MISMATCH: " << count << " stretches, " << total << " bytes" << std::endl;
            if (!same)
                return false; // the caller copies on the PPU
        }
        return true;
    }

    void report()
    {
        if (!jobs && !refused)
            return;
        std::cerr << "[dma-spu] chain copies on the SPU " << jobs << " (" << bytes / 1024 << " KB), refused " << refused;
        if (verify)
            std::cerr << ", verified " << verified << ", mismatches " << mismatches;
        std::cerr << std::endl;
        jobs = bytes = refused = verified = 0;
    }

    void start()
    {
        if (access("/dev_hdd0/game/SH2PS3000/USRDIR/no_dma_spu", F_OK) == 0)
            return;
        if (!spuUpload::started)
        {
            std::cerr << "[dma-spu] no upload SPU; chain copies on the PPU" << std::endl;
            return;
        }
        verify = access("/dev_hdd0/game/SH2PS3000/USRDIR/dma_spu_verify", F_OK) == 0;
        DmaGatherOverride = run;
        std::cerr << "[dma-spu] DMA chain copies on an SPU" << (verify ? ", each checked against the PPU" : "") << std::endl;
    }
}

namespace
{
    enum Blend : uint32_t { Off, SrcAlpha, Fix, InvFix, FixAdd, DstAlphaAdd, FixSub };
    struct State
    {
        uint32_t target, texture, x0, y0, x1, y1, ztest, zwrite, blend, fix, atest, aref, mask, linear, wrapS, wrapT, date;
    };
    struct Tex { u32 w, h, swizzled, offset, pitch; };
    constexpr uint32_t kNone = 0xFFFFFFFFu, kTarget = 0x80000000u;
    constexpr u32 T = 512, kVertexCap = 96 * 1024, kScratch = 3;

    std::mutex g_lock;
    gcmContextData *c;
    gcmContextData g_first;
    void *targetPtr[4], *fpCode[2];
    u32 targetOff[4], depthOff, fpOff[2], vertOff;
    float *verts;          // kVertexCap vertices of 20 floats in RSX memory, then 12 for the two fixed quads
    u32 vertUsed, batchFirst;
    State batch;
    bool batchOpen;
    u32 bound = kNone;
    bool dateRun;
    const GSRegisters *g_regs;
    rsxFragmentProgram *fp[2] = {(rsxFragmentProgram *)textured_bin, (rsxFragmentProgram *)flat_bin};

    uint64_t nowUs()
    {
        timeval tv;
        gettimeofday(&tv, nullptr);
        return uint64_t(tv.tv_sec) * 1000000 + tv.tv_usec;
    }

    void waitIdle()
    {
        static u32 ref = 1000;
        rsxSetReferenceCommand(c, ++ref);
        rsxFlushBuffer(c);
        volatile gcmControlRegister *r = gcmGetControlRegister();
        for (uint64_t t = nowUs(); r->ref != ref; usleep(100))
            if (nowUs() - t > 5000000)
            {
                std::cerr << "[rsx] the RSX stopped responding" << std::endl;
                t = nowUs();
            }
    }

    // librsx's own wrap at the end of the command buffer deadlocks on hardware, so wrap before it gets there.
    void wrapEarly()
    {
        u32 start, at;
        gcmAddressToOffset(g_first.begin, &start);
        gcmAddressToOffset(c->current, &at);
        if (at < start + 0x300000)
            return;
        waitIdle();
        rsxSetJumpCommand(c, start);
        c->begin = g_first.begin;
        c->end = g_first.end;
        c->current = g_first.begin;
        rsxFlushBuffer(c);
        volatile gcmControlRegister *r = gcmGetControlRegister();
        while (r->get != start)
            usleep(100);
        bound = kNone;
    }

    void surface(u32 color, u32 depth, int w, int h)
    {
        gcmSurface s;
        std::memset(&s, 0, sizeof s);
        s.type = GCM_SURFACE_TYPE_LINEAR;
        s.colorFormat = GCM_SURFACE_A8R8G8B8;
        s.colorTarget = GCM_SURFACE_TARGET_0;
        s.colorOffset[0] = color;
        for (int i = 0; i < 4; ++i)
            s.colorPitch[i] = i ? 64 : w * 4;
        s.depthFormat = GCM_SURFACE_ZETA_Z24S8;
        s.depthOffset = depth;
        s.depthPitch = 1280 * 4;
        s.width = w;
        s.height = h;
        rsxSetSurface(c, &s);
        float scale[4] = {w / 2.0f, -h / 2.0f, 0.5f, 0}, offset[4] = {w / 2.0f, h / 2.0f, 0.5f, 0};
        rsxSetViewport(c, 0, 0, w, h, 0.0f, 1.0f, scale, offset);
        for (int i = 0; i < 8; ++i)
            rsxSetViewportClip(c, i, w, h);
        rsxSetZMinMaxControl(c, 0, 1, 1);
        rsxSetUserClipPlaneControl(c, 0, 0, 0, 0, 0, 0);
        rsxSetColorMaskMrt(c, 0);
        rsxSetShadeModel(c, GCM_SHADE_MODEL_SMOOTH);
    }

    std::vector<Tex> textures;

    void draw(const State &d, u32 first, u32 count)
    {
        static const u32 func[8] = {0x200, 0x207, 0x201, 0x203, 0x202, 0x206, 0x204, 0x205};
        static const u32 depth[4] = {0x200, 0x207, 0x206, 0x204};
        const int program = d.texture == kNone;
        rsxLoadFragmentProgramLocation(c, fp[program], fpOff[program], GCM_LOCATION_RSX);
        if (d.texture != kNone)
        {
            gcmTexture t;
            std::memset(&t, 0, sizeof t);
            t.mipmap = 1;
            t.dimension = GCM_TEXTURE_DIMS_2D;
            t.remap = 0xaae4;
            t.depth = 1;
            t.location = GCM_LOCATION_RSX;
            if (d.texture & kTarget)
                t.format = 0xa5, t.width = T, t.height = T, t.pitch = T * 4, t.offset = targetOff[d.texture & 3];
            else
            {
                const Tex &x = textures[d.texture];
                t.format = x.swizzled ? 0x85 : 0xa5;
                t.width = x.w, t.height = x.h, t.pitch = x.pitch, t.offset = x.offset;
            }
            rsxInvalidateTextureCache(c, GCM_INVALIDATE_TEXTURE);
            rsxLoadTexture(c, 0, &t);
            rsxTextureControl(c, 0, GCM_TRUE, 0, 0, GCM_TEXTURE_MAX_ANISO_1);
            const int f = d.linear ? GCM_TEXTURE_LINEAR : GCM_TEXTURE_NEAREST;
            rsxTextureFilter(c, 0, 0, f, f, GCM_TEXTURE_CONVOLUTION_QUINCUNX);
            rsxTextureWrapMode(c, 0, d.wrapS ? GCM_TEXTURE_CLAMP_TO_EDGE : 1, d.wrapT ? GCM_TEXTURE_CLAMP_TO_EDGE : 1,
                               GCM_TEXTURE_CLAMP_TO_EDGE, 0, GCM_TEXTURE_ZFUNC_LESS, 0);
        }
        rsxSetScissor(c, d.x0, d.y0, d.x1 + 1 - d.x0, d.y1 + 1 - d.y0);
        rsxSetDepthTestEnable(c, GCM_TRUE);
        rsxSetDepthFunc(c, depth[d.ztest]);
        rsxSetDepthWriteEnable(c, d.zwrite);
        rsxSetAlphaTestEnable(c, d.atest != 1);
        rsxSetAlphaFunc(c, func[d.atest], d.aref);
        rsxSetColorMask(c, (d.mask & 1 ? GCM_COLOR_MASK_R : 0) | (d.mask & 2 ? GCM_COLOR_MASK_G : 0) |
                           (d.mask & 4 ? GCM_COLOR_MASK_B : 0) | (d.mask & 8 ? GCM_COLOR_MASK_A : 0));
        static const u16 src[7] = {1, 0x302, 0x8003, 0x8004, 0x8003, 0x304, 0x8003};
        static const u16 dst[7] = {0, 0x303, 0x8004, 0x8003, 1, 1, 1};
        rsxSetBlendEquation(c, d.blend == FixSub ? 0x800b : 0x8006, 0x8006);
        rsxSetBlendEnable(c, d.blend != Off);
        rsxSetBlendFunc(c, src[d.blend], dst[d.blend], d.blend == SrcAlpha ? 0x8003 : 1, 0);
        rsxSetBlendColor(c, d.fix << 24, d.fix << 24);
        rsxSetStencilTestEnable(c, d.date != 0);
        rsxSetStencilFunc(c, d.date == 2 ? 0x207 : 0x202, d.date == 2 ? 1 : 0, 0xff);
        rsxSetStencilOp(c, 0x1e00, 0x1e00, d.date == 2 ? 0x1e01 : 0x1e02);
        rsxDrawVertexArray(c, GCM_TYPE_TRIANGLES, first, count);
    }

    void bind(u32 target)
    {
        if (bound != target)
            surface(targetOff[bound = target], depthOff, T, T);
    }

    void bindPrograms();

    void flushBatch()
    {
        if (!batchOpen)
            return;
        batchOpen = false;
        if (vertUsed == batchFirst)
            return;
        wrapEarly();
        if (batch.date && !dateRun)
        {
            // Stencil = bit 7 of the target's alpha, built from a copy: a target cannot be sampled while drawn into.
            const State copy{kScratch, kTarget | batch.target, 0, 0, T - 1, T - 1, 1, 0, 0, 0, 1, 0, 15, 0, 1, 1, 0};
            const State mark{batch.target, kTarget | kScratch, 0, 0, T - 1, T - 1, 1, 0, 0, 0, 5, 128, 0, 0, 1, 1, 2};
            bind(kScratch);
            draw(copy, kVertexCap, 6);
            bind(batch.target);
            rsxSetStencilMask(c, 0xff);
            rsxSetClearDepthStencil(c, 0);
            rsxClearSurface(c, GCM_CLEAR_S);
            draw(mark, kVertexCap, 6);
        }
        {
            static int told = 0;
            if (told < 16 && batch.texture < kTarget)
            {
                const float *v = verts + size_t(batchFirst) * 20;
                std::cerr << "[rsx] batch " << told++ << ": target " << batch.target << " tex " << std::hex << batch.texture << std::dec
                          << " scissor " << batch.x0 << "," << batch.y0 << "-" << batch.x1 << "," << batch.y1 << " ztest " << batch.ztest
                          << " blend " << batch.blend << " atest " << batch.atest << " mask " << batch.mask << " verts " << vertUsed - batchFirst
                          << " v0 " << v[0] << " " << v[1] << " " << v[2] << " mul " << v[16] << " " << v[17] << " " << v[18] << " " << v[19] << std::endl;
            }
        }
        dateRun = batch.date != 0;
        bind(batch.target);
        bindPrograms();
        rsxInvalidateVertexCache(c);
        draw(batch, batchFirst, vertUsed - batchFirst);
        rsxFlushBuffer(c);
        {
            static int checked = 0;
            if (checked < 16 && batch.texture < kTarget)
            {
                ++checked;
                waitIdle();
                const volatile u32 *px = static_cast<volatile u32 *>(targetPtr[batch.target]);
                unsigned lit = 0;
                for (u32 y = 0; y < 448; y += 8)
                    for (u32 x = 0; x < T; x += 8)
                        lit += (px[y * T + x] & 0xFFFFFF) != 0;
                std::cerr << "[rsx]   after it: " << lit << " of 3584 sampled pixels are not black" << std::endl;
            }
        }
    }

    void quad(float *out, float l, float r, float t, float b, float vMax, float vMin = 0)
    {
        const float xs[6] = {l, r, l, l, r, r}, ys[6] = {t, t, b, b, t, b}, us[6] = {0, 1, 0, 0, 1, 1}, vs[6] = {vMin, vMin, vMax, vMax, vMin, vMax};
        for (int i = 0; i < 6; ++i)
        {
            const float v[20] = {xs[i], ys[i], -1, 1, us[i], vs[i], 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1};
            std::memcpy(out + i * 20, v, sizeof v);
        }
    }

    void bindPrograms()
    {
        rsxVertexProgram *vp = (rsxVertexProgram *)vp_bin;
        void *code;
        u32 size;
        rsxVertexProgramGetUCode(vp, &code, &size);
        rsxLoadVertexProgram(c, vp, code);
        static const u8 attribs[5] = {0, 8, 9, 10, 11};
        for (int a = 0; a < 5; ++a)
            rsxBindVertexArrayAttrib(c, attribs[a], 0, vertOff + a * 16, 80, 4, GCM_VERTEX_DATA_TYPE_F32, GCM_LOCATION_RSX);
        rsxSetCullFaceEnable(c, GCM_FALSE);
    }

    // USRDIR/rsx_dump: the three surfaces are saved (512x512 ARGB each) as rsx_dump_<n>.raw, for checking.
    // The file may hold "start_s interval_ms count" (default 0 30000 12); start counts from the first frame.
    void dumpSurfaces(uint64_t dispfb)
    {
        static uint64_t next = 0, interval = 30000000;
        static int n = 0, count = -1;
        if (count < 0)
        {
            count = 0;
            if (std::FILE *f = std::fopen("/dev_hdd0/game/SH2PS3000/USRDIR/rsx_dump", "r"))
            {
                unsigned startS = 0, intervalMs = 30000, cnt = 12;
                std::fscanf(f, "%u %u %u", &startS, &intervalMs, &cnt);
                std::fclose(f);
                next = nowUs() + startS * 1000000ull;
                interval = intervalMs * 1000ull;
                count = static_cast<int>(cnt);
            }
        }
        if (n >= count || nowUs() < next)
            return;
        next = nowUs() + interval;
        waitIdle();
        std::vector<uint8_t> copy(3 * T * T * 4);
        for (int i = 0; i < 3; ++i)
            std::memcpy(copy.data() + i * T * T * 4, targetPtr[i], T * T * 4);
        const std::string path = "/dev_hdd0/game/SH2PS3000/USRDIR/rsx_dump_" + std::to_string(n) + ".raw";
        if (std::FILE *f = std::fopen(path.c_str(), "wb"))
        {
            std::fwrite(copy.data(), 1, copy.size(), f);
            std::fclose(f);
        }
        std::cerr << "[rsx] dump " << n++ << ": pmode " << std::hex << g_regs->pmode << " dispfb1 " << g_regs->dispfb1
                  << " dispfb2 " << g_regs->dispfb2 << " showing page " << std::dec << (dispfb & 0x1FF) << std::endl;
    }

    void selfTest(const char *when)
    {
        auto pixel = [] { waitIdle(); return static_cast<unsigned>(static_cast<volatile u32 *>(targetPtr[3])[256 * T + 256]); };
        bound = kNone;
        bind(kScratch);
        rsxSetScissor(c, 0, 0, T, T);
        rsxSetColorMask(c, GCM_COLOR_MASK_R | GCM_COLOR_MASK_G | GCM_COLOR_MASK_B | GCM_COLOR_MASK_A);
        rsxSetClearColor(c, 0xFF00FF00u);
        rsxClearSurface(c, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A);
        const unsigned cleared = pixel();
        const State flat{kScratch, kNone, 0, 0, T - 1, T - 1, 1, 0, 0, 0, 1, 0, 15, 0, 0, 0, 0};
        rsxInvalidateVertexCache(c);
        draw(flat, kVertexCap, 6);
        const unsigned same = pixel();
        bindPrograms();
        rsxInvalidateVertexCache(c);
        draw(flat, kVertexCap, 6);
        std::cerr << "[rsx] self-test " << when << ": clear " << std::hex << cleared << " (want ff00ff00), quad " << same
                  << " (want ffffffff), quad after rebinding " << pixel() << std::dec << std::endl;
        auto attempt = [&](const char *name, u32 texture, u32 ztest, float z, u32 atest)
        {
            bind(kScratch);
            rsxSetScissor(c, 0, 0, T, T);
            rsxSetColorMask(c, GCM_COLOR_MASK_R | GCM_COLOR_MASK_G | GCM_COLOR_MASK_B | GCM_COLOR_MASK_A);
            rsxSetClearColor(c, 0xFF00FF00u);
            rsxSetDepthWriteEnable(c, GCM_TRUE);
            rsxSetClearDepthStencil(c, 0);
            rsxClearSurface(c, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A | GCM_CLEAR_Z | GCM_CLEAR_S);
            waitIdle();
            quad(verts, -1, 1, 1, -1, 1);
            for (int i = 0; i < 6; ++i)
                verts[i * 20 + 2] = z;
            const State st{kScratch, texture, 0, 0, T - 1, T - 1, ztest, 0, 0, 0, atest, 0, 15, 0, 0, 0, 0};
            rsxInvalidateVertexCache(c);
            draw(st, 0, 6);
            std::cerr << "[rsx] self-test " << name << ": " << std::hex << pixel() << std::dec << std::endl;
        };
        void *blue = rsxMemalign(128, 64 * 64 * 4);
        for (int i = 0; i < 64 * 64; ++i)
            static_cast<u32 *>(blue)[i] = 0xFF0000FFu;
        Tex t{64, 64, 0, 0, 256};
        rsxAddressToOffset(blue, &t.offset);
        textures.push_back(t);
        t.swizzled = 1;
        textures.push_back(t);
        attempt("flat, z always, near", kNone, 1, -1.0f, 1);
        attempt("flat, z always, far", kNone, 1, 0.9999f, 1);
        attempt("flat, z gequal, far", kNone, 2, 0.9999f, 1);
        attempt("flat, z gequal, middle", kNone, 2, 0.0f, 1);
        attempt("flat, alpha test > 0", kNone, 1, -1.0f, 6);
        attempt("texture linear", 0, 1, -1.0f, 1);
        attempt("texture swizzled", 1, 1, -1.0f, 1);
        textures.clear();
        rsxFree(blue);
        bound = kNone;
    }

    // Called by the host's present thread before each flip.
    void show(u32 colorOffset, u32 width, u32 height, void (*flip)())
    {
        std::lock_guard<std::mutex> lock(g_lock);
        flushBatch();
        wrapEarly();
        const uint64_t dispfb = g_regs->pmode & 2 ? g_regs->dispfb2 : g_regs->dispfb1;
        const u32 page = dispfb & 0x1FF, target = page == 128 ? 1 : page == 256 ? 2 : 0;
        static int shows = 0;
        if (++shows == 30)
            selfTest("after 30 flips");
        // The game shows 448 rows from DISPFB's DBY on (Silent Hill 2: 32), not from the buffer's first row.
        static u32 shownRow = 0;
        if (const u32 row = std::min<u32>(dispfb >> 43 & 0x7FF, T - 448); row != shownRow)
        {
            waitIdle(); // the quad's vertices may be in use
            shownRow = row;
            quad(verts + size_t(kVertexCap + 6) * 20, -1, 1, 1, -1, float(row + 448) / T, float(row) / T);
        }
        bindPrograms(); // a flip leaves the vertex program or array bindings unusable
        dumpSurfaces(dispfb);
        surface(colorOffset, depthOff, width, height);
        bound = kNone;
        const State s{kNone, kTarget | target, 0, 0, width - 1, height - 1, 1, 0, 0, 0, 1, 0, 15, 0, 1, 1, 0};
        rsxInvalidateVertexCache(c);
        draw(s, kVertexCap + 6, 6);
        flip();
        bound = kNone;
    }

    int targetOf(uint32_t page) { return page == 0 ? 0 : page == 128 ? 1 : page == 256 ? 2 : -1; }

    uint32_t swizzle(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
    {
        uint32_t out = 0, bit = 0;
        for (uint32_t m = 1; m < w || m < h; m <<= 1)
        {
            if (m < w)
                out |= (x & m ? 1u : 0u) << bit++;
            if (m < h)
                out |= (y & m ? 1u : 0u) << bit++;
        }
        return out;
    }

    struct Axis { uint32_t lo, size, wrap; };
    Axis axisOf(uint32_t mode, uint32_t minv, uint32_t maxv, uint32_t size)
    {
        if (mode == 0)
            return {0, size, 0};
        if (mode == 2 && maxv >= minv)
        {
            maxv = std::min(maxv, size - 1);
            minv = std::min(minv, maxv);
            return {minv, maxv - minv + 1, 1};
        }
        return {0, size, mode == 3 ? 0u : 1u};
    }

    constexpr uint32_t kPages = 512; // 4 MB of GS memory in 8 KB pages
    uint32_t pageBits(uint32_t psm)
    {
        return psm == GS_PSM_T4 ? 4 : psm == GS_PSM_T8 ? 8 : psm == GS_PSM_CT16 || psm == GS_PSM_CT16S ? 16 : 32;
    }
    // The pages a w x h rectangle at (0, y) may touch, rounded outward.
    void pageSpan(uint32_t base, uint32_t psm, uint32_t bw, uint32_t y, uint32_t h, uint32_t &first, uint32_t &last)
    {
        const uint32_t rowBytes = std::max(1u, bw) * 64 * pageBits(psm) / 8;
        first = (base * 256 + (y & ~127u) * rowBytes) / 8192;
        last = (base * 256 + ((y + h + 127) & ~127u) * rowBytes - 1) / 8192;
        first = std::min(first, kPages - 1);
        last = std::min(last, kPages - 1);
    }
}

class GSRsxBackend final : public GSRasterBackend
{
public:
    explicit GSRsxBackend(const GSRegisters *regs)
    {
        g_regs = regs;
        std::fill(pageDirty, pageDirty + kPages, true);
        gs.SetRasterThreads(1);
        c = ps3RsxContext();
        g_first = *c;
        for (int i = 0; i < 4; ++i)
        {
            targetPtr[i] = rsxMemalign(128, T * T * 4);
            std::memset(targetPtr[i], 0, T * T * 4);
            rsxAddressToOffset(targetPtr[i], &targetOff[i]);
        }
        rsxAddressToOffset(rsxMemalign(128, 1280 * 1088 * 4), &depthOff);
        verts = static_cast<float *>(rsxMemalign(128, (kVertexCap + 12) * 80));
        rsxAddressToOffset(verts, &vertOff);
        quad(verts + kVertexCap * 20, -1, 1, 1, -1, 1);
        // 512x448 shown as 640x448 on the 720x480 screen: the 4:3 picture the game draws for.
        quad(verts + (kVertexCap + 6) * 20, -640.0f / 720, 640.0f / 720, 448.0f / 480, -448.0f / 480, 448.0f / 512);
        for (int i = 0; i < 2; ++i)
        {
            void *code;
            u32 size;
            fp[i]->fp_control |= 0x40; // 32-bit outputs
            rsxFragmentProgramGetUCode(fp[i], &code, &size);
            fpCode[i] = rsxMemalign(256, size);
            std::memcpy(fpCode[i], code, size);
            rsxAddressToOffset(fpCode[i], &fpOff[i]);
        }
        bindPrograms();
        // The depth buffer (and the RSX's coarse depth cull memory) must be cleared once, or every pixel is rejected.
        {
            std::lock_guard<std::mutex> lock(g_lock);
            bind(0);
            rsxSetScissor(c, 0, 0, T, T);
            rsxSetDepthWriteEnable(c, GCM_TRUE);
            rsxSetStencilMask(c, 0xff);
            rsxSetClearDepthStencil(c, 0);
            rsxClearSurface(c, GCM_CLEAR_Z | GCM_CLEAR_S);
            waitIdle();
        }
        {
            std::lock_guard<std::mutex> lock(g_lock);
            selfTest("at startup");
        }
        ps3RsxSetShow(show);
        std::cerr << "[rsx] drawing on the RSX" << std::endl;
    }

    void Initialize(uint8_t *vram, uint32_t size) override { gs.Initialize(vram, size); }
    void Reset() override { gs.Reset(); }

    void Submit(const GSPrimitiveBatch &b) override
    {
        std::lock_guard<std::mutex> lock(g_lock);
        report();
        if (!lower(b))
        {
            gs.Submit(b);
            // The CPU renderer wrote into GS memory: textures read from there are stale.
            const auto &x = b.state.context;
            touch(x.frame.fbp * 32, x.frame.psm, x.frame.fbw, x.scissor.y0, x.scissor.y1 + 1 - x.scissor.y0);
            if (!x.zbuf.zmask)
                touch(x.zbuf.zbp * 32, GS_PSM_CT32, x.frame.fbw, x.scissor.y0, x.scissor.y1 + 1 - x.scissor.y0);
        }
    }
    void LoadClut(const GSTex0Reg &t, const GSTexClutReg &clut) override { gs.LoadClut(t, clut); }
    void BeginTransfer(const GSTransferCommand &command) override
    {
        gs.BeginTransfer(command);
        transfer = command;
        if (command.direction == 0 || command.direction == 2)
            touchTransfer();
    }
    void UploadImage(const uint8_t *data, uint32_t size) override
    {
        gs.UploadImage(data, size);
        touchTransfer(); // the data arrives after BeginTransfer, and a texture may have been hashed in between
        // An upload straight into a framebuffer page (a movie frame, a loaded picture) has to reach the surface.
        const auto &bb = transfer.bitbltbuf;
        const int t = bb.dpsm == GS_PSM_CT32 && bb.dbw == 8 && bb.dbp % 32 == 0 ? targetOf(bb.dbp / 32) : -1;
        if (t >= 0 && transfer.direction == 0 && gs.GetTransferSnapshot().direction != 0)
        {
            std::lock_guard<std::mutex> lock(g_lock);
            const Rect area{transfer.trxpos.dsax, transfer.trxpos.dsay, std::min<uint32_t>(T, transfer.trxpos.dsax + transfer.trxreg.rrw),
                            std::min<uint32_t>(T, transfer.trxpos.dsay + transfer.trxreg.rrh)};
            // The game also keeps textures in whichever framebuffer is free and draws over them before it is shown:
            // copy only once something uses the surface (settle(), called by lower() and beforeShow()).
            if (!deferSurfaces || t == shownTarget || late[t].size() >= 8)
                late[t].push_back(area), settle(t);
            else if (std::find(late[t].begin(), late[t].end(), area) == late[t].end())
                late[t].push_back(area);
        }
    }
    void Flush() override { gs.Flush(); }
    void TextureFlush() override { gs.TextureFlush(); }
    void Sync(GSSyncReason reason) override { gs.Sync(reason); }
    PresentationFrame Present(const GSPresentationRequest &) override { return {}; } // the host's present thread shows the surface
    bool ClearFramebuffer(const GSContext &context, uint32_t rgba) override
    {
        const int t = targetOf(context.frame.fbp);
        if (t >= 0)
        {
            std::lock_guard<std::mutex> lock(g_lock);
            late[t].clear(); // all of it is cleared
            flushBatch();
            wrapEarly();
            bind(t);
            rsxSetScissor(c, 0, 0, T, T);
            rsxSetColorMask(c, GCM_COLOR_MASK_R | GCM_COLOR_MASK_G | GCM_COLOR_MASK_B | GCM_COLOR_MASK_A);
            rsxSetClearColor(c, (rgba & 0xFF00FF00u) | (rgba & 0xFF) << 16 | (rgba >> 16 & 0xFF));
            rsxClearSurface(c, GCM_CLEAR_R | GCM_CLEAR_G | GCM_CLEAR_B | GCM_CLEAR_A);
        }
        return gs.ClearFramebuffer(context, rgba);
    }
    uint32_t ConsumeLocalToHostBytes(uint8_t *dst, uint32_t max) override { return gs.ConsumeLocalToHostBytes(dst, max); }
    uint32_t ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const override { return gs.ReadVram(psm, base, bw, x, y); }
    void WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value) override
    {
        gs.WriteVram(psm, base, bw, x, y, value);
        touch(base, psm, bw, y, 1);
    }
    void SnapshotVram(std::vector<uint8_t> &out) const override { gs.SnapshotVram(out); }
    GSTransferSnapshot GetTransferSnapshot() const override { return gs.GetTransferSnapshot(); }

    // GS thread, before the display registers change (gs_async_backend.h). Without it every upload is copied at once.
    void beforeShow(const uint64_t (&display)[3])
    {
        const uint32_t page = (display[0] & 2 ? display[2] : display[1]) & 0x1FF;
        shownTarget = page == 128 ? 1 : page == 256 ? 2 : 0; // as show() picks it
        if (!late[shownTarget].empty())
        {
            std::lock_guard<std::mutex> lock(g_lock);
            settle(shownTarget);
        }
    }
    bool deferSurfaces = false;

private:
    GSCpuBackend gs;
    // Uploads into a framebuffer page that its RSX surface does not have yet. GS memory holds them.
    struct Rect { uint32_t x0, y0, x1, y1; bool operator==(const Rect &) const = default; };
    std::vector<Rect> late[3];
    int shownTarget = 0;
    void settle(int t) // with g_lock held
    {
        if (late[t].empty())
            return;
        flushBatch();
        waitIdle();
        u32 *out = static_cast<u32 *>(targetPtr[t]);
        const uint32_t bp = static_cast<uint32_t>(t) * 128 * 32;
        // One ReadVram waits for the CPU backend's queue and flushes it; then read GS memory directly with the same
        // CT32 addressing, without a lock per pixel.
        gs.ReadVram(GS_PSM_CT32, bp, 8, 0, 0);
        for (const Rect &a : late[t])
            for (uint32_t y = a.y0; y < a.y1; ++y)
                for (uint32_t x = a.x0; x < a.x1; ++x)
                {
                    const uint32_t v = GSMem::ReadCT32(gs.m_vram, bp, 8, x, y);
                    out[y * T + x] = (v & 0xFF00FF00u) | (v & 0xFF) << 16 | (v >> 16 & 0xFF);
                }
        late[t].clear();
    }
    // A draw into target t (reading target src, if not negative): what it leaves visible of late uploads is copied first.
    void settleFor(int t, int src, const GSPrimitiveBatch &b, const State &d)
    {
        if (src >= 0)
            settle(src);
        if (late[t].empty())
            return;
        const GSContext &ctx = b.state.context;
        if (b.state.prim.type == GS_PRIM_SPRITE && !b.state.prim.abe && d.atest == 1 && d.ztest == 1 && !d.date && ctx.frame.fbmsk == 0)
        {
            const float ox = ctx.xyoffset.ofx / 16.0f, oy = ctx.xyoffset.ofy / 16.0f;
            const float l = std::min(b.vertices[0].x, b.vertices[1].x) - ox, r = std::max(b.vertices[0].x, b.vertices[1].x) - ox;
            const float u = std::min(b.vertices[0].y, b.vertices[1].y) - oy, w = std::max(b.vertices[0].y, b.vertices[1].y) - oy;
            // Pixel i is drawn when left <= i < right.
            std::erase_if(late[t], [&](const Rect &a) {
                return l <= a.x0 && u <= a.y0 && r > a.x1 - 1.0f && w > a.y1 - 1.0f && d.x0 <= a.x0 && d.y0 <= a.y0 && d.x1 + 1 >= a.x1 && d.y1 + 1 >= a.y1;
            });
        }
        settle(t);
    }
    GSTransferCommand transfer{};
    // Textures are cached by the bytes they are decoded from. A page is hashed again only after something wrote to it.
    uint64_t pageHash[kPages] = {};
    bool pageDirty[kPages];
    uint32_t generation = 1;
    struct Last { u32 tbp0, tbw, psm, tw, th, cpsm, csm, csa, ta0, ta1, aem, generation; Axis u, v; uint64_t clut; } last{};
    uint32_t lastTexture = kNone;

    void touch(uint32_t base, uint32_t psm, uint32_t bw, uint32_t y, uint32_t h)
    {
        uint32_t first, end;
        pageSpan(base, psm, bw, y, h, first, end);
        for (uint32_t p = first; p <= end; ++p)
            pageDirty[p] = true;
        ++generation;
    }
    void touchTransfer()
    {
        touch(transfer.bitbltbuf.dbp, transfer.bitbltbuf.dpsm, transfer.bitbltbuf.dbw, transfer.trxpos.dsay, transfer.trxreg.rrh);
    }
    uint64_t contentHash(uint32_t first, uint32_t end)
    {
        auto mix = [](uint64_t h, uint64_t w) { h ^= w; return (h << 27 | h >> 37) * 0x9E3779B97F4A7C15ull; };
        uint64_t all = 0;
        for (uint32_t p = first; p <= end; ++p)
        {
            if (pageDirty[p])
            {
                uint64_t h = p, w;
                for (uint32_t i = 0; i < 8192; i += 8)
                    std::memcpy(&w, gs.m_vram + p * 8192 + i, 8), h = mix(h, w);
                pageHash[p] = h;
                pageDirty[p] = false;
            }
            all = mix(all, pageHash[p]);
        }
        return all;
    }
    std::map<std::string, uint32_t> cache;
    size_t textureBytes = 0;
    uint64_t decodeUs = 0, primitives = 0, decoded = 0, unsupported = 0, lastReport = 0;

    void report()
    {
        if (++primitives % 512 != 0)
            return;
        const uint64_t t = nowUs();
        if (t - lastReport < 5000000)
            return;
        std::cerr << "[rsx] primitives " << primitives << ", textures decoded " << decoded << " (" << decodeUs / 1000
                  << " ms), unsupported draws " << unsupported << std::endl;
        lastReport = t;
        spuUpload::report();
        spuGather::report();
    }

    uint32_t decode(const GSDrawState &state, Axis u, Axis v)
    {
        const GSTex0Reg &t = state.context.tex0;
        const Last now{t.tbp0, t.tbw, t.psm, t.tw, t.th, t.cpsm, t.csm, t.csa, state.texa.ta0, state.texa.ta1, state.texa.aem, generation, u, v, gs.m_clutGeneration};
        if (lastTexture != kNone && !std::memcmp(&now, &last, sizeof now))
            return lastTexture;
        last = now;
        uint32_t clut[256] = {};
        gs.ExpandClut(state, clut);
        uint32_t first, end;
        pageSpan(t.tbp0, t.psm, t.tbw, v.lo, v.size, first, end);
        const uint64_t content = contentHash(first, end);
        std::string key;
        auto add = [&](const void *p, size_t n) { key.append(static_cast<const char *>(p), n); };
        add(&t.tbp0, 4), add(&t.tbw, 1), add(&t.psm, 1), add(&t.tw, 1), add(&t.th, 1);
        add(&state.texa.ta0, 1), add(&state.texa.aem, 1), add(&state.texa.ta1, 1);
        add(&u, sizeof u), add(&v, sizeof v), add(&content, 8);
        if (t.psm == GS_PSM_T8 || t.psm == GS_PSM_T4 || t.psm == GS_PSM_T8H || t.psm == GS_PSM_T4HL || t.psm == GS_PSM_T4HH)
            add(clut, t.psm == GS_PSM_T4 || t.psm == GS_PSM_T4HL || t.psm == GS_PSM_T4HH ? 64 : 1024);
        auto found = cache.find(key);
        if (found != cache.end())
            return lastTexture = found->second;
        lastTexture = kNone;

        const uint64_t start = nowUs();
        ps2prof::Scope profScope(ps2prof::TEX);
        // The opening scene's working set is about 96 MB; the RSX has 256 MB and the rest of the backend uses ~20.
        if (textureBytes > 192u * 1024 * 1024 || textures.size() > 8000)
            dropTextures();
        // Whole texels at whole coordinates: the bilinear path would fetch four and weight three of them by zero.
        GSDrawState nearest = state;
        nearest.linearFilter = false;
        GSMem::TexturePageCache pages;
        auto sampler = gs.MakeTextureSampler(nearest, pages);
        Tex out{u.size, v.size, u.wrap == 0 || v.wrap == 0, 0, 0};
        out.pitch = out.swizzled ? u.size * 4 : (u.size * 4 + 63) & ~63u;
        std::vector<uint32_t> texels(size_t(out.pitch / 4) * v.size);
        std::vector<uint32_t> column(u.size);
        for (uint32_t x = 0; x < u.size; ++x)
            column[x] = out.swizzled ? swizzle(x, 0, u.size, v.size) : x;
        for (uint32_t y = 0; y < v.size; ++y)
        {
            const size_t row = out.swizzled ? swizzle(0, y, u.size, v.size) : size_t(y) * (out.pitch / 4);
            for (uint32_t x = 0; x < u.size; ++x)
            {
                const uint32_t texel = gs.SampleTextureAxes(sampler, {int(u.lo + x), int(u.lo + x), 0}, {int(v.lo + y), int(v.lo + y), 0});
                texels[row + column[x]] = (texel & 0xFF00FF00u) | (texel & 0xFF) << 16 | (texel >> 16 & 0xFF);
            }
        }
        if (decoded < 8)
        {
            size_t lit = 0, opaque = 0;
            for (uint32_t texel : texels)
                lit += (texel & 0xFFFFFF) != 0, opaque += texel >> 24 != 0;
            std::cerr << "[rsx] texture " << decoded << ": " << u.size << "x" << v.size << " psm " << int(t.psm) << " tbp " << t.tbp0 << ", " << lit << " lit and " << opaque << " non-zero-alpha texels of " << texels.size() << std::endl;
        }
        void *p = rsxMemalign(128, texels.size() * 4);
        if (!p)
        {
            dropTextures();
            p = rsxMemalign(128, texels.size() * 4);
        }
        if (!p)
        {
            std::cerr << "[rsx] out of texture memory" << std::endl;
            return kNone;
        }
        std::memcpy(p, texels.data(), texels.size() * 4);
        rsxAddressToOffset(p, &out.offset);
        textures.push_back(out);
        texturePtrs.push_back(p);
        textureBytes += texels.size() * 4;
        ++decoded;
        decodeUs += nowUs() - start;
        return lastTexture = cache[key] = textures.size() - 1;
    }
    std::vector<void *> texturePtrs;

    void dropTextures()
    {
        flushBatch();
        waitIdle(); // nothing queued on the RSX may still read them
        for (void *p : texturePtrs)
            rsxFree(p);
        textures.clear();
        texturePtrs.clear();
        cache.clear();
        textureBytes = 0;
    }

    bool lower(const GSPrimitiveBatch &b)
    {
        const GSDrawState &st = b.state;
        const GSContext &ctx = st.context;
        const int target = targetOf(ctx.frame.fbp);
        const bool sprite = st.prim.type == GS_PRIM_SPRITE;
        if (target < 0 || (ctx.test >> 14 & 3) == 3 || ((ctx.test >> 14 & 1) && !ctx.fba) || (!sprite && b.vertexCount != 3))
        {
            ++unsupported;
            return false;
        }
        State d{};
        d.target = target;
        d.texture = kNone;
        d.date = ctx.test >> 14 & 1;
        d.x0 = std::min<uint32_t>(ctx.scissor.x0, T - 1), d.y0 = std::min<uint32_t>(ctx.scissor.y0, T - 1);
        d.x1 = std::min<uint32_t>(ctx.scissor.x1, T - 1), d.y1 = std::min<uint32_t>(ctx.scissor.y1, T - 1);
        d.ztest = ctx.test >> 16 & 1 ? ctx.test >> 17 & 3 : 1;
        d.zwrite = !ctx.zbuf.zmask;
        d.atest = ctx.test & 1 ? ctx.test >> 1 & 7 : 1;
        d.aref = ctx.test >> 4 & 0xFF;
        for (int i = 0; i < 4; ++i)
            d.mask |= ((ctx.frame.fbmsk >> (8 * i) & 0xFF) == 0xFF ? 0u : 1u) << i;
        float alphaScale = 1.0f;
        if (st.prim.abe)
        {
            const uint32_t a = ctx.alpha & 3, bb = ctx.alpha >> 2 & 3, cc = ctx.alpha >> 4 & 3, dd = ctx.alpha >> 6 & 3;
            d.fix = std::min<uint32_t>(255, uint32_t(ctx.alpha >> 32 & 0xFF) * 255 / 128);
            const uint32_t k = a * 1000 + bb * 100 + cc * 10 + dd;
            if (k == 101)
                d.blend = SrcAlpha, d.fix = 128, alphaScale = 255.0f / 128.0f;
            else if (k == 121)
                d.blend = Fix;
            else if (k == 1020)
                d.blend = InvFix;
            else if (k == 221)
                d.blend = FixAdd;
            else if (k == 211)
                d.blend = DstAlphaAdd;
            else if (k == 2021)
                d.blend = FixSub;
            else
            {
                static int told = 0;
                if (told++ < 20)
                    std::cerr << "[rsx] blend mode " << k << " not implemented, drawn opaque" << std::endl;
                ++unsupported;
            }
            d.aref = std::min<uint32_t>(255, d.aref * alphaScale);
        }

        Axis u{0, 1, 1}, v{0, 1, 1};
        float texW = 1, texH = 1;
        bool self = false;
        if (st.prim.tme)
        {
            texW = st.textureWidth, texH = st.textureHeight;
            d.linear = st.linearFilter;
            const int src = ctx.tex0.psm == GS_PSM_CT32 && ctx.tex0.tbp0 % 32 == 0 && ctx.tex0.tbw == 8 ? targetOf(ctx.tex0.tbp0 / 32) : -1;
            if (src >= 0)
            {
                d.texture = kTarget | src;
                u = {0, T, 1}, v = {0, T, 1};
                self = src == target;
            }
            else
            {
                u = axisOf(ctx.clamp & 3, ctx.clamp >> 4 & 0x3FF, ctx.clamp >> 14 & 0x3FF, st.textureWidth);
                v = axisOf(ctx.clamp >> 2 & 3, ctx.clamp >> 24 & 0x3FF, ctx.clamp >> 34 & 0x3FF, st.textureHeight);
                d.texture = decode(st, u, v);
                if (d.texture == kNone)
                    return false;
            }
            d.wrapS = u.wrap, d.wrapT = v.wrap;
        }
        if (!late[0].empty() || !late[1].empty() || !late[2].empty())
            settleFor(target, d.texture != kNone && (d.texture & kTarget) ? int(d.texture & ~kTarget) : -1, b, d);

        if (!batchOpen || self || std::memcmp(&d, &batch, sizeof d) || vertUsed + 6 > kVertexCap)
        {
            flushBatch();
            if (vertUsed + 6 > kVertexCap)
            {
                waitIdle();
                vertUsed = 0;
            }
            batch = d;
            batchFirst = vertUsed;
            batchOpen = true;
        }

        auto emit = [&](const GSVertex &pos, const GSVertex &tx, const GSVertex &ty, const GSVertex &flat)
        {
            const float x = pos.x - ctx.xyoffset.ofx / 16.0f + 0.5f, y = pos.y - ctx.xyoffset.ofy / 16.0f + 0.5f;
            const GSVertex &col = sprite || !st.prim.iip ? flat : pos;
            const double z = std::min(sprite ? flat.z : pos.z, 65535.0);
            float s, t, q;
            if (st.prim.fst)
                s = tx.u / 16.0f / texW, t = ty.v / 16.0f / texH, q = 1;
            else if (sprite)
                s = tx.s / (flat.q ? flat.q : 1), t = ty.t / (flat.q ? flat.q : 1), q = 1;
            else
                s = pos.s, t = pos.t, q = pos.q;
            if (st.prim.tme)
            {
                s = (s * texW - float(u.lo) * q) / u.size;
                t = (t * texH - float(v.lo) * q) / v.size;
            }
            float mul[4] = {col.r / 255.0f, col.g / 255.0f, col.b / 255.0f, col.a / 255.0f};
            float addA = 0, addRgb = 0;
            if (st.prim.tme)
            {
                for (int i = 0; i < 4; ++i)
                    mul[i] *= 255.0f / 128.0f;
                if (ctx.tex0.tfx == 1)
                    mul[0] = mul[1] = mul[2] = mul[3] = 1;
                else if (ctx.tex0.tfx >= 2)
                    addRgb = col.a / 255.0f, mul[3] = 1, addA = ctx.tex0.tfx == 2 ? col.a / 255.0f : 0;
                if (!ctx.tex0.tcc)
                    mul[3] = 0, addA = col.a / 255.0f;
            }
            mul[3] *= alphaScale, addA *= alphaScale;
            const float row[20] = {x / 256.0f - 1, 1 - y / 256.0f, float(z / 65535.0 * 2 - 1), 1,
                                   s, t, 0, q,
                                   st.prim.fge ? pos.fog / 255.0f : 1.0f, 0, addA, addRgb,
                                   st.fogR / 255.0f, st.fogG / 255.0f, st.fogB / 255.0f, 1,
                                   mul[0], mul[1], mul[2], mul[3]};
            std::memcpy(verts + size_t(vertUsed++) * 20, row, sizeof row);
        };
        const auto &p = b.vertices;
        if (sprite)
        {
            GSVertex tr = p[1], bl = p[0];
            tr.y = p[0].y, bl.y = p[1].y;
            emit(p[0], p[0], p[0], p[1]), emit(tr, p[1], p[0], p[1]), emit(bl, p[0], p[1], p[1]);
            emit(bl, p[0], p[1], p[1]), emit(tr, p[1], p[0], p[1]), emit(p[1], p[1], p[1], p[1]);
        }
        else
            for (int i = 0; i < 3; ++i)
                emit(p[i], p[i], p[i], p[2]);
        return true;
    }
};

// USRDIR/frame_capture (Kernel/Stubs/Pad.cpp): the three surfaces (512x512 ARGB each), complete up to the frame before
// this one, as capture_<played>.raw. On the game thread, which is the only one that gives the others work.
extern void (*g_frameCapture)(unsigned played, unsigned frame);
namespace
{
    GSAsyncBackend *g_captureBackend = nullptr;
    void captureSurfaces(unsigned played, unsigned)
    {
        ps2vif::idle();
        (void)g_captureBackend->GetTransferSnapshot(); // waits for the GS queue
        std::vector<uint8_t> copy(3 * T * T * 4);
        {
            std::lock_guard<std::mutex> lock(g_lock);
            flushBatch();
            waitIdle();
            for (int i = 0; i < 3; ++i)
                std::memcpy(copy.data() + i * T * T * 4, targetPtr[i], T * T * 4);
        }
        const std::string path = "/dev_hdd0/game/SH2PS3000/USRDIR/capture_" + std::to_string(played) + ".raw";
        if (std::FILE *f = std::fopen(path.c_str(), "wb"))
        {
            std::fwrite(copy.data(), 1, copy.size(), f);
            std::fclose(f);
        }
        std::cerr << "[capture] saved " << played << ", showing page " << ((g_regs->pmode & 2 ? g_regs->dispfb2 : g_regs->dispfb1) & 0x1FF) << std::endl;
    }
}

// At the exit: nothing is drawn after this. The lock is never given back; if a draw holds it for a second, go on without.
void ps3StopDrawing()
{
    for (int k = 0; k < 1000 && !g_lock.try_lock(); ++k)
        usleep(1000);
}

std::unique_ptr<GSRasterBackend> ps3MakeRsxBackend(const GSRegisters *regs)
{
    if (access("/dev_hdd0/game/SH2PS3000/USRDIR/no_gs_spu", F_OK) != 0)
        spuUpload::start();
        spuGather::start();
    if (!ps3RsxContext())
        return nullptr;
    // USRDIR/gs_async: the backend runs on the second PPU thread while the game carries on.
    if (access("/dev_hdd0/game/SH2PS3000/USRDIR/gs_async", F_OK) != 0)
        return std::make_unique<GSRsxBackend>(regs);
    auto async = std::make_unique<GSAsyncBackend>(regs, ps3RequestQuit);
    auto rsx = std::make_unique<GSRsxBackend>(async->displayRegisters());
    rsx->deferSurfaces = true;
    async->beforeShow = [p = rsx.get()](const uint64_t (&display)[3]) { p->beforeShow(display); };
    async->start(std::move(rsx));
    g_captureBackend = async.get(), g_frameCapture = captureSurfaces;
    std::cerr << "[rsx] on its own thread" << std::endl;
    return async;
}
