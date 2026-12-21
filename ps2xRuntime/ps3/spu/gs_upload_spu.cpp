// The sixth SPU's helper jobs, picked by the mailbox word: a job's address, with bit 0 set for a DMA gather.
// - CT32 uploads into GS memory (ps3/gs_upload_tiles.h), from the GS thread.
// - DMA chain copies (ps3/dma_gather_job.h, DmaGatherOverride in runtime/ps2_memory.h), from the game thread.
// The PPU writes the address to the inbound mailbox and polls the job's done for its seq; each thread waits on its own
// job, so the two can share this SPU. No event: sending one waits for the kernel's reply in the inbound mailbox, where
// the PPU's next job could arrive first.
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stddef.h>
#include <string.h>
#include "gs_upload_tiles.h"
#include "dma_gather_job.h"

static GsUploadJob job;
static uint8_t tile[8192] __attribute__((aligned(128)));
static uint8_t rows[32 * 288] __attribute__((aligned(128)));

static void waitTag() { mfc_write_tag_mask(1 << 1), mfc_read_tag_status_all(); }

// Copies the job's stretches, in order, to dstEa. Stretches start on 8-byte boundaries and their lengths are
// multiples of 8; dstEa is 16-byte aligned. Gets each piece (up to 4 KB) into in, packs it into out, puts out every 16 KB.
static DmaGatherJob gjob;
static DmaSegSpu segs[512] __attribute__((aligned(128)));
static uint8_t in[4096 + 32] __attribute__((aligned(128)));
static uint8_t out[16384] __attribute__((aligned(128)));

static void gather(uint32_t ea)
{
    mfc_get(&gjob, ea, sizeof gjob, 1, 0, 0);
    waitTag();
    uint32_t pos = 0, dst = gjob.dstEa;
    for (uint32_t first = 0; first < gjob.count; first += 512)
    {
        const uint32_t n = gjob.count - first < 512 ? gjob.count - first : 512;
        mfc_get(segs, gjob.segsEa + first * sizeof(DmaSegSpu), n * sizeof(DmaSegSpu), 1, 0, 0);
        waitTag();
        for (uint32_t i = 0; i < n; ++i)
        {
            uint32_t src = static_cast<uint32_t>(segs[i].ea), len = segs[i].len;
            while (len)
            {
                uint32_t piece = len < 4096 ? len : 4096;
                if (piece > sizeof out - pos)
                    piece = sizeof out - pos;
                const uint32_t a = src & ~15u;
                mfc_get(in, a, (src + piece - a + 15) & ~15u, 1, 0, 0);
                waitTag();
                memcpy(out + pos, in + (src - a), piece);
                pos += piece, src += piece, len -= piece;
                if (pos == sizeof out)
                {
                    mfc_put(out, dst, sizeof out, 1, 0, 0);
                    waitTag();
                    dst += sizeof out, pos = 0;
                }
            }
        }
    }
    const uint32_t whole = pos & ~15u;
    if (whole)
        mfc_put(out, dst, whole, 1, 0, 0);
    if (pos & 8)
        mfc_put(out + whole, dst + whole, 8, 1, 0, 0);
    gjob.done = gjob.seq;
    mfc_putf(const_cast<uint32_t *>(&gjob.done), ea + offsetof(DmaGatherJob, done), 4, 1, 0, 0); // fenced: after the data
    waitTag();
}

int main()
{
    spu_writech(SPU_WrDec, 0xFFFFFFFFu);
    for (;;)
    {
        const uint32_t word = spu_read_in_mbox();
        if (word & 1)
        {
            gather(word & ~1u);
            continue;
        }
        const uint32_t ea = word;
        const uint32_t t0 = spu_readch(SPU_RdDec);
        mfc_get(&job, ea, sizeof job, 1, 0, 0);
        waitTag();
        gsUploadTiles(
            job, tile, rows, [](uint8_t *local, uint32_t at, uint32_t bytes) { mfc_get(local, at, bytes, 1, 0, 0); },
            [](uint8_t *local, uint32_t at, uint32_t bytes) { mfc_put(local, at, bytes, 1, 0, 0); }, waitTag);
        job.ticks = t0 - spu_readch(SPU_RdDec);
        job.done = job.seq;
        mfc_put(&job, ea, 128, 1, 0, 0); // the line with ticks
        mfc_putf(const_cast<uint32_t *>(&job.done), ea + offsetof(GsUploadJob, done), 16, 1, 0, 0); // fenced: after the rest
        waitTag();
    }
}
