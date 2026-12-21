// A DMA gather job for ps3/spu/dma_gather_spu.cpp. Shared by the PPU and the SPU: fixed-width fields only.
#pragma once
#include <stdint.h>

struct DmaSegSpu { uint64_t ea; uint32_t len, pad; }; // the same layout as DmaSeg in runtime/ps2_memory.h
struct DmaGatherJob
{
    uint32_t segsEa, count, dstEa, total, seq;
    volatile uint32_t done; // on its own 16 bytes: written last, by a fenced 4-byte put
} __attribute__((aligned(128)));
