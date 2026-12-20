// The SPU side of CT32 uploads into GS memory (ps3/gs_upload_tiles.h). The PPU writes a GsUploadJob's address to the
// inbound mailbox; when the pixels are in GS memory the SPU writes the job's seq to done, which the PPU polls. No event:
// sending one waits for the kernel's reply in the inbound mailbox, where the PPU's next job could arrive first.
#include <spu_intrinsics.h>
#include <spu_mfcio.h>
#include <stddef.h>
#include "gs_upload_tiles.h"

static GsUploadJob job;
static uint8_t tile[8192] __attribute__((aligned(128)));
static uint8_t rows[32 * 288] __attribute__((aligned(128)));

int main()
{
    spu_writech(SPU_WrDec, 0xFFFFFFFFu);
    for (;;)
    {
        const uint32_t ea = spu_read_in_mbox();
        const uint32_t t0 = spu_readch(SPU_RdDec);
        mfc_get(&job, ea, sizeof job, 1, 0, 0);
        mfc_write_tag_mask(1 << 1);
        mfc_read_tag_status_all();
        gsUploadTiles(
            job, tile, rows, [](uint8_t *local, uint32_t at, uint32_t bytes) { mfc_get(local, at, bytes, 1, 0, 0); },
            [](uint8_t *local, uint32_t at, uint32_t bytes) { mfc_put(local, at, bytes, 1, 0, 0); },
            [] { mfc_write_tag_mask(1 << 1), mfc_read_tag_status_all(); });
        job.ticks = t0 - spu_readch(SPU_RdDec);
        job.done = job.seq;
        mfc_put(&job, ea, 128, 1, 0, 0); // the line with ticks
        mfc_putf(const_cast<uint32_t *>(&job.done), ea + offsetof(GsUploadJob, done), 16, 1, 0, 0); // fenced: after the rest
        mfc_write_tag_mask(1 << 1);
        mfc_read_tag_status_all();
    }
}
