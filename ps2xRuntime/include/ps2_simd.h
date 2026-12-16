// The SIMD operations the runtime and the generated code use: the real SSE intrinsics where there are any, otherwise the
// portable ones (ps2_simd_portable.h). PS2X_PORTABLE_SIMD forces them on x86 as well, to test them in the whole program.
#pragma once
#if defined(PS2X_PORTABLE_SIMD) || defined(__powerpc__) || defined(__PPC__)
#include "ps2_simd_portable_global.h"
#elif defined(_MSC_VER)
#include <intrin.h>
#elif defined(USE_SSE2NEON)
#include "sse2neon.h"
#else
#include <immintrin.h> // For SSE/AVX instructions
#include <smmintrin.h> // For SSE4.1 instructions
#endif
