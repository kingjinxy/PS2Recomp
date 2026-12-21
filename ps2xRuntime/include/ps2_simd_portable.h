// The x86 SSE operations this runtime and its generated code use, in plain C++ with x86 semantics, for hosts that have
// no SSE (the PS3's PPU). A register is held as two 64-bit integers (lo = bits 0..63, lane 0 is the lowest), so every
// operation means the same on a little- and a big-endian host. Only loads and stores look at memory bytes, and they are
// little-endian, as guest memory is.
// Everything is in namespace ps2simd; ps2_simd_portable_global.h makes the usual names available. Tested against the
// real intrinsics by tools/simd_test.cpp.
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <cstring>

// Always inlined, loops fully unrolled: GCC otherwise keeps some out of line, and these are a few instructions each.
#define PS2SIMD_INLINE inline __attribute__((always_inline))

#define _MM_SHUFFLE(z, y, x, w) (((z) << 6) | ((y) << 4) | ((x) << 2) | (w))

namespace ps2simd
{
struct m128;
struct m128d;

struct alignas(16) m128i
{
    uint64_t lo, hi;
    m128i() = default;
    constexpr m128i(uint64_t l, uint64_t h) : lo(l), hi(h) {}
    m128i(const m128 &v);
    m128i(const m128d &v);
};

struct alignas(16) m128
{
    float f[4];
    m128() = default;
    PS2SIMD_INLINE m128(const m128i &v)
    {
        _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
            f[i] = std::bit_cast<float>(static_cast<uint32_t>((i < 2 ? v.lo : v.hi) >> ((i & 1) * 32)));
    }
};

// Only moved and cast: held as raw bits.
struct alignas(16) m128d
{
    uint64_t lo, hi;
    m128d() = default;
    m128d(const m128i &v) : lo(v.lo), hi(v.hi) {}
};

PS2SIMD_INLINE m128i::m128i(const m128 &v)
    : lo(static_cast<uint64_t>(std::bit_cast<uint32_t>(v.f[0])) | static_cast<uint64_t>(std::bit_cast<uint32_t>(v.f[1])) << 32),
      hi(static_cast<uint64_t>(std::bit_cast<uint32_t>(v.f[2])) | static_cast<uint64_t>(std::bit_cast<uint32_t>(v.f[3])) << 32) {}
PS2SIMD_INLINE m128i::m128i(const m128d &v) : lo(v.lo), hi(v.hi) {}

// ---- lanes ----------------------------------------------------------------------------------------------------------
template <class T>
PS2SIMD_INLINE T lane(const m128i &v, int i)
{
    constexpr int bits = sizeof(T) * 8;
    const int at = i * bits;
    return static_cast<T>((at < 64 ? v.lo : v.hi) >> (at & 63));
}

template <class T>
PS2SIMD_INLINE void setLane(m128i &v, int i, T x)
{
    constexpr int bits = sizeof(T) * 8;
    const int at = i * bits, sh = at & 63;
    uint64_t &half = at < 64 ? v.lo : v.hi;
    const uint64_t mask = (bits == 64 ? ~0ull : ((1ull << bits) - 1)) << sh;
    half = (half & ~mask) | ((static_cast<uint64_t>(static_cast<std::make_unsigned_t<T>>(x)) << sh) & mask);
}

template <class T, class F>
PS2SIMD_INLINE m128i map1(const m128i &a, F f)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 16 / static_cast<int>(sizeof(T)); ++i)
        setLane<T>(r, i, static_cast<T>(f(lane<T>(a, i))));
    return r;
}

template <class T, class F>
PS2SIMD_INLINE m128i map2(const m128i &a, const m128i &b, F f)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 16 / static_cast<int>(sizeof(T)); ++i)
        setLane<T>(r, i, static_cast<T>(f(lane<T>(a, i), lane<T>(b, i))));
    return r;
}

template <class T>
PS2SIMD_INLINE T satAdd(int64_t a, int64_t b)
{
    const int64_t s = a + b;
    return static_cast<T>(s > std::numeric_limits<T>::max() ? std::numeric_limits<T>::max() : s < std::numeric_limits<T>::min() ? std::numeric_limits<T>::min() : s);
}

// ---- construction and extraction -------------------------------------------------------------------------------------
PS2SIMD_INLINE m128i _mm_setzero_si128() { return m128i(0, 0); }
PS2SIMD_INLINE m128i _mm_set_epi64x(int64_t hi, int64_t lo) { return m128i(static_cast<uint64_t>(lo), static_cast<uint64_t>(hi)); }
PS2SIMD_INLINE m128i _mm_set1_epi64x(int64_t v) { return _mm_set_epi64x(v, v); }
PS2SIMD_INLINE m128i _mm_set_epi32(int e3, int e2, int e1, int e0)
{
    return m128i(static_cast<uint32_t>(e0) | static_cast<uint64_t>(static_cast<uint32_t>(e1)) << 32,
                 static_cast<uint32_t>(e2) | static_cast<uint64_t>(static_cast<uint32_t>(e3)) << 32);
}
PS2SIMD_INLINE m128i _mm_set1_epi32(int v) { return _mm_set_epi32(v, v, v, v); }
PS2SIMD_INLINE m128i _mm_set_epi16(short e7, short e6, short e5, short e4, short e3, short e2, short e1, short e0)
{
    const short e[8] = {e0, e1, e2, e3, e4, e5, e6, e7};
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 8; ++i)
        setLane<uint16_t>(r, i, static_cast<uint16_t>(e[i]));
    return r;
}
PS2SIMD_INLINE m128i _mm_setr_epi8(char e0, char e1, char e2, char e3, char e4, char e5, char e6, char e7, char e8, char e9, char e10,
                           char e11, char e12, char e13, char e14, char e15)
{
    const char e[16] = {e0, e1, e2, e3, e4, e5, e6, e7, e8, e9, e10, e11, e12, e13, e14, e15};
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 16; ++i)
        setLane<uint8_t>(r, i, static_cast<uint8_t>(e[i]));
    return r;
}
PS2SIMD_INLINE m128i _mm_cvtsi64_si128(int64_t v) { return m128i(static_cast<uint64_t>(v), 0); }
PS2SIMD_INLINE int _mm_cvtsi128_si32(const m128i &a) { return static_cast<int>(static_cast<uint32_t>(a.lo)); }
PS2SIMD_INLINE int64_t _mm_cvtsi128_si64(const m128i &a) { return static_cast<int64_t>(a.lo); }
PS2SIMD_INLINE int _mm_extract_epi16(const m128i &a, int i) { return lane<uint16_t>(a, i & 7); }
PS2SIMD_INLINE int _mm_extract_epi32(const m128i &a, int i) { return static_cast<int>(lane<uint32_t>(a, i & 3)); }
PS2SIMD_INLINE int64_t _mm_extract_epi64(const m128i &a, int i) { return static_cast<int64_t>(lane<uint64_t>(a, i & 1)); }
PS2SIMD_INLINE m128i _mm_insert_epi8(m128i a, int v, int i)
{
    setLane<uint8_t>(a, i & 15, static_cast<uint8_t>(v));
    return a;
}

PS2SIMD_INLINE m128 _mm_set_ps(float e3, float e2, float e1, float e0)
{
    m128 r;
    r.f[0] = e0, r.f[1] = e1, r.f[2] = e2, r.f[3] = e3;
    return r;
}
PS2SIMD_INLINE m128 _mm_set1_ps(float v) { return _mm_set_ps(v, v, v, v); }
PS2SIMD_INLINE float _mm_cvtss_f32(const m128 &a) { return a.f[0]; }

// ---- casts and conversions -------------------------------------------------------------------------------------------
PS2SIMD_INLINE m128 _mm_castsi128_ps(const m128i &a) { return m128(a); }
PS2SIMD_INLINE m128i _mm_castps_si128(const m128 &a) { return m128i(a); }
PS2SIMD_INLINE m128d _mm_castsi128_pd(const m128i &a) { return m128d(a); }
PS2SIMD_INLINE m128i _mm_castpd_si128(const m128d &a) { return m128i(a.lo, a.hi); }
PS2SIMD_INLINE m128d _mm_move_sd(const m128d &a, const m128d &b)
{
    m128d r = a;
    r.lo = b.lo;
    return r;
}
PS2SIMD_INLINE m128i _mm_cvttps_epi32(const m128 &a)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
    {
        const float x = a.f[i];
        setLane<uint32_t>(r, i, x >= -2147483648.0f && x < 2147483648.0f ? static_cast<uint32_t>(static_cast<int32_t>(x)) : 0x80000000u);
    }
    return r;
}
PS2SIMD_INLINE m128 _mm_cvtepi32_ps(const m128i &a)
{
    m128 r;
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        r.f[i] = static_cast<float>(static_cast<int32_t>(lane<uint32_t>(a, i)));
    return r;
}

// ---- float arithmetic ------------------------------------------------------------------------------------------------
#define PS2SIMD_PS2(name, expr)                                  \
    PS2SIMD_INLINE m128 name(const m128 &a, const m128 &b)               \
    {                                                            \
        m128 r;                                                  \
        _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)                              \
        {                                                        \
            const float x = a.f[i], y = b.f[i];                  \
            r.f[i] = (expr);                                     \
        }                                                        \
        return r;                                                \
    }
PS2SIMD_PS2(_mm_add_ps, x + y)
PS2SIMD_PS2(_mm_sub_ps, x - y)
PS2SIMD_PS2(_mm_mul_ps, x * y)
PS2SIMD_PS2(_mm_div_ps, x / y)
PS2SIMD_PS2(_mm_max_ps, x > y ? x : y) // either operand NaN gives b, as SSE does
PS2SIMD_PS2(_mm_min_ps, x < y ? x : y)
#undef PS2SIMD_PS2

PS2SIMD_INLINE m128 _mm_cmplt_ps(const m128 &a, const m128 &b)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint32_t>(r, i, a.f[i] < b.f[i] ? ~0u : 0u);
    return m128(r);
}
PS2SIMD_INLINE m128 _mm_cmpgt_ps(const m128 &a, const m128 &b)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint32_t>(r, i, a.f[i] > b.f[i] ? ~0u : 0u);
    return m128(r);
}
PS2SIMD_INLINE m128 _mm_and_ps(const m128 &a, const m128 &b) { m128i x(a), y(b); return m128(m128i(x.lo & y.lo, x.hi & y.hi)); }
PS2SIMD_INLINE m128 _mm_xor_ps(const m128 &a, const m128 &b) { m128i x(a), y(b); return m128(m128i(x.lo ^ y.lo, x.hi ^ y.hi)); }
PS2SIMD_INLINE m128 _mm_blendv_ps(const m128 &a, const m128 &b, const m128 &mask)
{
    const m128i m(mask);
    m128 r;
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        r.f[i] = (lane<uint32_t>(m, i) >> 31) ? b.f[i] : a.f[i];
    return r;
}
PS2SIMD_INLINE m128 _mm_shuffle_ps(const m128 &a, const m128 &b, int imm)
{
    m128 r;
    r.f[0] = a.f[imm & 3], r.f[1] = a.f[(imm >> 2) & 3], r.f[2] = b.f[(imm >> 4) & 3], r.f[3] = b.f[(imm >> 6) & 3];
    return r;
}
PS2SIMD_INLINE int _mm_movemask_ps(const m128 &a)
{
    const m128i m(a);
    int r = 0;
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        r |= static_cast<int>(lane<uint32_t>(m, i) >> 31) << i;
    return r;
}

// ---- integer logic and arithmetic -------------------------------------------------------------------------------------
PS2SIMD_INLINE m128i _mm_and_si128(const m128i &a, const m128i &b) { return m128i(a.lo & b.lo, a.hi & b.hi); }
PS2SIMD_INLINE m128i _mm_or_si128(const m128i &a, const m128i &b) { return m128i(a.lo | b.lo, a.hi | b.hi); }
PS2SIMD_INLINE m128i _mm_xor_si128(const m128i &a, const m128i &b) { return m128i(a.lo ^ b.lo, a.hi ^ b.hi); }
PS2SIMD_INLINE m128i _mm_andnot_si128(const m128i &a, const m128i &b) { return m128i(~a.lo & b.lo, ~a.hi & b.hi); }

PS2SIMD_INLINE m128i _mm_add_epi8(const m128i &a, const m128i &b) { return map2<uint8_t>(a, b, [](unsigned x, unsigned y) { return x + y; }); }
PS2SIMD_INLINE m128i _mm_add_epi16(const m128i &a, const m128i &b) { return map2<uint16_t>(a, b, [](unsigned x, unsigned y) { return x + y; }); }
PS2SIMD_INLINE m128i _mm_add_epi32(const m128i &a, const m128i &b) { return map2<uint32_t>(a, b, [](uint32_t x, uint32_t y) { return x + y; }); }
PS2SIMD_INLINE m128i _mm_sub_epi8(const m128i &a, const m128i &b) { return map2<uint8_t>(a, b, [](unsigned x, unsigned y) { return x - y; }); }
PS2SIMD_INLINE m128i _mm_sub_epi16(const m128i &a, const m128i &b) { return map2<uint16_t>(a, b, [](unsigned x, unsigned y) { return x - y; }); }
PS2SIMD_INLINE m128i _mm_sub_epi32(const m128i &a, const m128i &b) { return map2<uint32_t>(a, b, [](uint32_t x, uint32_t y) { return x - y; }); }
PS2SIMD_INLINE m128i _mm_adds_epu8(const m128i &a, const m128i &b) { return map2<uint8_t>(a, b, [](unsigned x, unsigned y) { return x + y > 255 ? 255u : x + y; }); }
PS2SIMD_INLINE m128i _mm_adds_epi16(const m128i &a, const m128i &b) { return map2<int16_t>(a, b, [](int x, int y) { return satAdd<int16_t>(x, y); }); }
PS2SIMD_INLINE m128i _mm_subs_epi16(const m128i &a, const m128i &b) { return map2<int16_t>(a, b, [](int x, int y) { return satAdd<int16_t>(x, -static_cast<int64_t>(y)); }); }
PS2SIMD_INLINE m128i _mm_mullo_epi16(const m128i &a, const m128i &b) { return map2<uint16_t>(a, b, [](unsigned x, unsigned y) { return x * y; }); }
PS2SIMD_INLINE m128i _mm_mullo_epi32(const m128i &a, const m128i &b) { return map2<uint32_t>(a, b, [](uint32_t x, uint32_t y) { return x * y; }); }
PS2SIMD_INLINE m128i _mm_madd_epi16(const m128i &a, const m128i &b)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint32_t>(r, i, static_cast<uint32_t>(static_cast<int32_t>(lane<int16_t>(a, 2 * i)) * lane<int16_t>(b, 2 * i) +
                                                      static_cast<int32_t>(lane<int16_t>(a, 2 * i + 1)) * lane<int16_t>(b, 2 * i + 1)));
    return r;
}
PS2SIMD_INLINE m128i _mm_abs_epi8(const m128i &a) { return map1<uint8_t>(a, [](int x) { return x < 128 ? x : 256 - x; }); }
PS2SIMD_INLINE m128i _mm_abs_epi16(const m128i &a) { return map1<uint16_t>(a, [](int x) { return x < 32768 ? x : 65536 - x; }); }
PS2SIMD_INLINE m128i _mm_abs_epi32(const m128i &a) { return map1<uint32_t>(a, [](uint32_t x) { return static_cast<int32_t>(x) < 0 ? 0u - x : x; }); }
PS2SIMD_INLINE m128i _mm_min_epi16(const m128i &a, const m128i &b) { return map2<int16_t>(a, b, [](int x, int y) { return x < y ? x : y; }); }
PS2SIMD_INLINE m128i _mm_max_epi16(const m128i &a, const m128i &b) { return map2<int16_t>(a, b, [](int x, int y) { return x > y ? x : y; }); }
PS2SIMD_INLINE m128i _mm_min_epi32(const m128i &a, const m128i &b) { return map2<int32_t>(a, b, [](int32_t x, int32_t y) { return x < y ? x : y; }); }
PS2SIMD_INLINE m128i _mm_max_epi32(const m128i &a, const m128i &b) { return map2<int32_t>(a, b, [](int32_t x, int32_t y) { return x > y ? x : y; }); }

PS2SIMD_INLINE m128i _mm_cmpeq_epi8(const m128i &a, const m128i &b) { return map2<uint8_t>(a, b, [](unsigned x, unsigned y) { return x == y ? 255u : 0u; }); }
PS2SIMD_INLINE m128i _mm_cmpeq_epi16(const m128i &a, const m128i &b) { return map2<uint16_t>(a, b, [](unsigned x, unsigned y) { return x == y ? 65535u : 0u; }); }
PS2SIMD_INLINE m128i _mm_cmpeq_epi32(const m128i &a, const m128i &b) { return map2<uint32_t>(a, b, [](uint32_t x, uint32_t y) { return x == y ? ~0u : 0u; }); }
PS2SIMD_INLINE m128i _mm_cmpgt_epi8(const m128i &a, const m128i &b) { return map2<int8_t>(a, b, [](int x, int y) { return x > y ? -1 : 0; }); }
PS2SIMD_INLINE m128i _mm_cmpgt_epi16(const m128i &a, const m128i &b) { return map2<int16_t>(a, b, [](int x, int y) { return x > y ? -1 : 0; }); }
PS2SIMD_INLINE m128i _mm_cmpgt_epi32(const m128i &a, const m128i &b) { return map2<int32_t>(a, b, [](int32_t x, int32_t y) { return x > y ? -1 : 0; }); }

// ---- shifts ----------------------------------------------------------------------------------------------------------
PS2SIMD_INLINE m128i _mm_slli_epi16(const m128i &a, int n) { return map1<uint16_t>(a, [n](unsigned x) { return n > 15 ? 0u : x << n; }); }
PS2SIMD_INLINE m128i _mm_srli_epi16(const m128i &a, int n) { return map1<uint16_t>(a, [n](unsigned x) { return n > 15 ? 0u : x >> n; }); }
PS2SIMD_INLINE m128i _mm_srai_epi16(const m128i &a, int n) { return map1<int16_t>(a, [n](int x) { return x >> (n > 15 ? 15 : n); }); }
PS2SIMD_INLINE m128i _mm_srai_epi32(const m128i &a, int n) { return map1<int32_t>(a, [n](int32_t x) { return x >> (n > 31 ? 31 : n); }); }
PS2SIMD_INLINE m128i _mm_slli_epi64(const m128i &a, int n) { return n > 63 ? m128i(0, 0) : m128i(a.lo << n, a.hi << n); }
PS2SIMD_INLINE m128i _mm_srli_epi64(const m128i &a, int n) { return n > 63 ? m128i(0, 0) : m128i(a.lo >> n, a.hi >> n); }
PS2SIMD_INLINE m128i _mm_srli_si128(const m128i &a, int bytes)
{
    const int n = bytes * 8;
    if (n <= 0)
        return a;
    if (n >= 128)
        return m128i(0, 0);
    if (n >= 64)
        return m128i(a.hi >> (n - 64), 0);
    return m128i((a.lo >> n) | (a.hi << (64 - n)), a.hi >> n);
}
PS2SIMD_INLINE m128i _mm_bsrli_si128(const m128i &a, int bytes) { return _mm_srli_si128(a, bytes); }

// ---- shuffles --------------------------------------------------------------------------------------------------------
PS2SIMD_INLINE m128i _mm_shuffle_epi32(const m128i &a, int imm)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint32_t>(r, i, lane<uint32_t>(a, (imm >> (2 * i)) & 3));
    return r;
}
PS2SIMD_INLINE m128i _mm_shufflelo_epi16(const m128i &a, int imm)
{
    m128i r = a;
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint16_t>(r, i, lane<uint16_t>(a, (imm >> (2 * i)) & 3));
    return r;
}
PS2SIMD_INLINE m128i _mm_shufflehi_epi16(const m128i &a, int imm)
{
    m128i r = a;
    _Pragma("GCC unroll 16") for (int i = 0; i < 4; ++i)
        setLane<uint16_t>(r, 4 + i, lane<uint16_t>(a, 4 + ((imm >> (2 * i)) & 3)));
    return r;
}
PS2SIMD_INLINE m128i _mm_shuffle_epi8(const m128i &a, const m128i &mask)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 16; ++i)
    {
        const unsigned m = lane<uint8_t>(mask, i);
        setLane<uint8_t>(r, i, m & 0x80 ? 0 : lane<uint8_t>(a, m & 15));
    }
    return r;
}
PS2SIMD_INLINE m128i _mm_blendv_epi8(const m128i &a, const m128i &b, const m128i &mask)
{
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < 16; ++i)
        setLane<uint8_t>(r, i, lane<uint8_t>(mask, i) & 0x80 ? lane<uint8_t>(b, i) : lane<uint8_t>(a, i));
    return r;
}
template <class T>
PS2SIMD_INLINE m128i unpack(const m128i &a, const m128i &b, bool high)
{
    constexpr int n = 16 / sizeof(T);
    m128i r(0, 0);
    _Pragma("GCC unroll 16") for (int i = 0; i < n / 2; ++i)
    {
        const int from = i + (high ? n / 2 : 0);
        setLane<T>(r, 2 * i, lane<T>(a, from));
        setLane<T>(r, 2 * i + 1, lane<T>(b, from));
    }
    return r;
}
PS2SIMD_INLINE m128i _mm_unpacklo_epi8(const m128i &a, const m128i &b) { return unpack<uint8_t>(a, b, false); }
PS2SIMD_INLINE m128i _mm_unpackhi_epi8(const m128i &a, const m128i &b) { return unpack<uint8_t>(a, b, true); }
PS2SIMD_INLINE m128i _mm_unpacklo_epi16(const m128i &a, const m128i &b) { return unpack<uint16_t>(a, b, false); }
PS2SIMD_INLINE m128i _mm_unpackhi_epi16(const m128i &a, const m128i &b) { return unpack<uint16_t>(a, b, true); }
PS2SIMD_INLINE m128i _mm_unpacklo_epi32(const m128i &a, const m128i &b) { return unpack<uint32_t>(a, b, false); }
PS2SIMD_INLINE m128i _mm_unpackhi_epi32(const m128i &a, const m128i &b) { return unpack<uint32_t>(a, b, true); }
PS2SIMD_INLINE m128i _mm_unpacklo_epi64(const m128i &a, const m128i &b) { return m128i(a.lo, b.lo); }
PS2SIMD_INLINE m128i _mm_unpackhi_epi64(const m128i &a, const m128i &b) { return m128i(a.hi, b.hi); }
PS2SIMD_INLINE int _mm_movemask_epi8(const m128i &a)
{
    int r = 0;
    _Pragma("GCC unroll 16") for (int i = 0; i < 16; ++i)
        r |= static_cast<int>(lane<uint8_t>(a, i) >> 7) << i;
    return r;
}

// ---- memory ----------------------------------------------------------------------------------------------------------
// Integer vectors are read and written as little-endian bytes (guest memory). Float vectors are host floats.
PS2SIMD_INLINE uint64_t loadLe64(const void *p)
{
    uint64_t v;
    std::memcpy(&v, p, 8);
    return std::endian::native == std::endian::little ? v : __builtin_bswap64(v);
}
PS2SIMD_INLINE void storeLe64(void *p, uint64_t v)
{
    if (std::endian::native != std::endian::little)
        v = __builtin_bswap64(v);
    std::memcpy(p, &v, 8);
}
PS2SIMD_INLINE m128i _mm_loadu_si128(const m128i *p) { return m128i(loadLe64(p), loadLe64(reinterpret_cast<const uint8_t *>(p) + 8)); }
PS2SIMD_INLINE m128i _mm_load_si128(const m128i *p) { return _mm_loadu_si128(p); }
PS2SIMD_INLINE void _mm_storeu_si128(m128i *p, const m128i &a)
{
    storeLe64(p, a.lo);
    storeLe64(reinterpret_cast<uint8_t *>(p) + 8, a.hi);
}
PS2SIMD_INLINE void _mm_store_si128(m128i *p, const m128i &a) { _mm_storeu_si128(p, a); }
PS2SIMD_INLINE m128 _mm_loadu_ps(const float *p)
{
    m128 r;
    std::memcpy(r.f, p, 16);
    return r;
}
PS2SIMD_INLINE m128 _mm_load_ps(const float *p) { return _mm_loadu_ps(p); }
PS2SIMD_INLINE void _mm_storeu_ps(float *p, const m128 &a) { std::memcpy(p, a.f, 16); }
PS2SIMD_INLINE void _mm_store_ps(float *p, const m128 &a) { _mm_storeu_ps(p, a); }
} // namespace ps2simd
