// CT32 host-to-local uploads on an SPU (ps3/spu/gs_upload_spu.cpp), one 64x32-pixel page tile at a time: a tile's
// pixels land in one contiguous 8 KB stretch of GS memory, so the SPU fetches it, writes the pixels and puts it back.
// Portable, so tools/gs_upload_check.cpp can compare it with GSMem::UploadRect on the PC. Both sides are big-endian
// on the PS3 with the same layout.
#pragma once
#include <cstdint>
#include <cstring>

struct alignas(128) GsUploadJob
{
    uint32_t vramEa, srcEa, bp, bw, x0, y0, rrw, c, r, px, seq; // in; srcEa: px pixels, 4 bytes each in PS2 order
    uint32_t ticks;                                              // out: SPU decrementer ticks (80 MHz) for the job
    alignas(128) volatile uint32_t done;                         // out: seq, written last on its own line
    alignas(128) uint16_t tab[32][64];                           // in: GSMem::PageTableC32[0], pixel offsets in a page
};

// Whether gsUploadTiles gives the same GS memory as the PPU's pixel-order loop: the tiles must not alias each other
// (the rectangle stays inside the buffer width) or wrap past the end of GS memory, or the order of writes would matter.
inline bool gsUploadTilesFit(uint32_t bp, uint32_t bw, uint32_t x0, uint32_t y0, uint32_t rrw, uint32_t c, uint32_t r, uint32_t px)
{
    if (!bw || !rrw || !px || (x0 + rrw - 1) / 64 >= bw)
        return false;
    const uint32_t lastY = y0 + (r * rrw + c + px - 1) / rrw;
    const uint64_t lastPage = bp / 32 + uint64_t(lastY / 32) * bw + (x0 + rrw - 1) / 64;
    return (lastPage * 2048 + bp % 32 * 64) * 4 + 8192 <= 4u << 20;
}

// get(local, ea, bytes) and put(local, ea, bytes) queue transfers (16-byte aligned, multiples of 16); wait() finishes them.
// tile: 8192 bytes; rows: 32 * 288 bytes; both 128-byte aligned.
template <class Get, class Put, class Wait>
void gsUploadTiles(const GsUploadJob &j, uint8_t *tile, uint8_t *rows, Get get, Put put, Wait wait)
{
    const uint32_t g0 = j.r * j.rrw + j.c, g1 = g0 + j.px; // pixels of the rectangle, row-major, this job covers
    const uint32_t yA = j.y0 + j.r, yB = j.y0 + (g1 - 1) / j.rrw, xA = j.x0, xB = j.x0 + j.rrw - 1;
    struct Row { uint32_t y, a, b, off; } run[32];
    for (uint32_t ty = yA / 32; ty <= yB / 32; ++ty)
        for (uint32_t tx = xA / 64; tx <= xB / 64; ++tx)
        {
            const uint32_t xs = tx * 64 > xA ? tx * 64 : xA, xe = tx * 64 + 63 < xB ? tx * 64 + 63 : xB;
            const uint32_t ys = ty * 32 > yA ? ty * 32 : yA, ye = ty * 32 + 31 < yB ? ty * 32 + 31 : yB;
            uint32_t n = 0;
            for (uint32_t y = ys; y <= ye; ++y)
            {
                const uint32_t rowG = (y - j.y0) * j.rrw;
                const uint32_t a = rowG + xs - j.x0 > g0 ? rowG + xs - j.x0 : g0, b = rowG + xe - j.x0 + 1 < g1 ? rowG + xe - j.x0 + 1 : g1;
                if (a >= b)
                    continue;
                const uint32_t ea = j.srcEa + (a - g0) * 4, off = ea & 15;
                get(rows + n * 288, ea - off, (off + (b - a) * 4 + 15) & ~15u);
                run[n++] = {y, a, b, off};
            }
            if (!n)
                continue;
            const uint32_t base = ((j.bp / 32 + ty * j.bw + tx) * 2048 + j.bp % 32 * 64) * 4;
            get(tile, j.vramEa + base, 8192);
            wait();
            for (uint32_t k = 0; k < n; ++k)
            {
                const Row &w = run[k];
                const uint8_t *s = rows + k * 288 + w.off;
                const uint16_t *t = j.tab[w.y % 32];
                for (uint32_t g = w.a, x = j.x0 + (w.a - (w.y - j.y0) * j.rrw); g < w.b; ++g, ++x, s += 4)
                    std::memcpy(tile + t[x % 64] * 4u, s, 4);
            }
            put(tile, j.vramEa + base, 8192);
            wait();
        }
}
