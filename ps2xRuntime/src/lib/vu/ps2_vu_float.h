// PS2 add, subtract and multiply on host floats. The caller runs with rounding toward zero and passes operands
// already normalised (normalizeOperand), so only two differences from the PS2 remain:
//  - the adder has no guard bits: the smaller operand loses the bits that fall off when it is aligned;
//  - the multiplier is sometimes one unit below the truncated product.
// Checked against ps2autotests' EE FPU results; the VUs are assumed to match, which is not measured.
// The multiplier model is ported from PCSX2's soft-float work (https://github.com/PCSX2/pcsx2/pull/12001,
// GitHubProUser67/pcsx2 0392a64e, pcsx2/PS2Float.cpp), GPL-3.0+.
#pragma once

#include <cstdint>
#include <bit>
#include "ps2_endian.h"
#include <cstring>

namespace ps2vu
{
inline unsigned booth(unsigned a, unsigned b, int bit, unsigned *negate)
{
    unsigned t = (bit ? b >> (bit * 2 - 1) : b << 1) & 7, pos = 1u << (bit * 2), neg = t >= 4 && t <= 6 ? ~0u : 0;
    a <<= bit * 2;
    if (t == 3 || t == 4)
        a += a;
    a ^= neg & -pos;
    *negate = neg & pos;
    return t >= 1 && t <= 6 ? a : 0;
}

#define PS2VU_CSA(lo, hi, a, b, c) \
    (lo = (a) ^ (b) ^ (c), hi = ((((a) ^ (b)) & (c)) | ((a) & (b))) << 1)

/* What the PS2 takes off the exact 48-bit mantissa product: 0 or 0x8000. */
inline unsigned mulLoss(unsigned a, unsigned b)
{
    unsigned d[8], n[8], i, lo0, hi0, lo1, hi1, lo2, hi2, lo3, hi3, lo4, hi4, lo5, hi5;
    for (i = 0; i < 8; i++)
        d[i] = booth(a, b, i, &n[i]);
    PS2VU_CSA(lo0, hi0, d[1], d[2], d[3]);
    PS2VU_CSA(lo1, hi1, d[4] & ~0x7ffu, d[5] & ~0xfffu, d[6]);
    hi1 |= n[6] | (d[5] & 0x800);
    d[7] += (d[5] & 0x400) + n[5];
    PS2VU_CSA(lo2, hi2, d[0], lo0, hi0);
    PS2VU_CSA(lo3, hi3, d[7], lo1, hi1);
    PS2VU_CSA(lo4, hi4, hi2, lo3, hi3);
    PS2VU_CSA(lo5, hi5, lo2, lo4, hi4);
    hi5 += n[7];
    return (((lo5 & ~0x7fffu) + (hi5 & ~0x7fffu)) ^ (a * b)) & 0x8000;
}
#undef PS2VU_CSA

inline uint32_t bitsOf(float f)
{
    uint32_t u;
    u = std::bit_cast<uint32_t>(f);
    return u;
}

inline float floatOf(uint32_t u)
{
    float f;
    f = std::bit_cast<float>(u);
    return f;
}

inline float add(float a, float b)
{
    const uint32_t x = bitsOf(a), y = bitsOf(b);
    const int d = static_cast<int>((x >> 23) & 0xFFu) - static_cast<int>((y >> 23) & 0xFFu);
    if (d > 1)
        b = floatOf(y & (d >= 25 ? 0x80000000u : 0xFFFFFFFFu << (d - 1)));
    else if (d < -1)
        a = floatOf(x & (d <= -25 ? 0x80000000u : 0xFFFFFFFFu << (-d - 1)));
    return a + b;
}

inline float sub(float a, float b) { return add(a, floatOf(bitsOf(b) ^ 0x80000000u)); }

inline float mul(float a, float b)
{
    float result = a * b;
    if ((bitsOf(result) & 0x7F800000u) == 0u) // a tiny product is flushed before a multiply-add uses it
        result = floatOf(bitsOf(result) & 0x80000000u);
    const uint32_t x = bitsOf(a), y = bitsOf(b);
    const uint32_t ex = (x >> 23) & 0xFFu, ey = (y >> 23) & 0xFFu;
    const uint32_t ma = (x & 0x7FFFFFu) | 0x800000u, mb = (y & 0x7FFFFFu) | 0x800000u;
    // The model can only differ when bits 15..22 of the mantissa product are zero.
    if (((ma * mb) & 0x7F8000u) != 0u || ex == 0u || ey == 0u)
        return result;
    const uint64_t exact = static_cast<uint64_t>(ma) * mb;
    const uint64_t ps2 = exact - mulLoss(ma, mb);
    const uint32_t shift = (exact >> 47) != 0u ? 24u : 23u;
    if ((ps2 >> shift) == (exact >> shift))
        return result;
    const int exponent = static_cast<int>(ex + ey) - 127 + static_cast<int>(shift - 23u);
    if (exponent < 1 || exponent > 254) // flushed or clamped by the caller
        return result;
    return floatOf(bitsOf(result) - 1u);
}
} // namespace ps2vu
