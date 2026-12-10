#ifndef PS2_OVERLAY_H
#define PS2_OVERLAY_H

#include "ps2_runtime.h"

// Recompiled code of a Metrowerks overlay (MWo3 header: magic, id, ...) that shares its address with other overlays.
// A guest address resolves to this function only while the header at `base` carries this `id`.
void ps2RegisterOverlayFunction(uint32_t base, uint32_t id, uint32_t address, PS2Runtime::RecompiledFunction func);

#endif
