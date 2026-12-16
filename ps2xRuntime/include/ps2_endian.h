// Guest memory is little-endian. These read and write it as such on any host (free on a little-endian one).
#pragma once
#include <bit>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include "ps2_simd.h"

template <class T>
static inline T Ps2LoadLE(const void *p)
{
    if constexpr (std::is_same_v<T, __m128i>)
        return _mm_loadu_si128(static_cast<const __m128i *>(p));
    else
    {
        T v;
        std::memcpy(&v, p, sizeof(v));
        if constexpr (std::endian::native == std::endian::big)
        {
            if constexpr (sizeof(T) == 2) v = std::bit_cast<T>(__builtin_bswap16(std::bit_cast<uint16_t>(v)));
            else if constexpr (sizeof(T) == 4) v = std::bit_cast<T>(__builtin_bswap32(std::bit_cast<uint32_t>(v)));
            else if constexpr (sizeof(T) == 8) v = std::bit_cast<T>(__builtin_bswap64(std::bit_cast<uint64_t>(v)));
        }
        return v;
    }
}

template <class T>
static inline void Ps2StoreLE(void *p, T v)
{
    if constexpr (std::is_same_v<T, __m128i>)
        _mm_storeu_si128(static_cast<__m128i *>(p), v);
    else
    {
        if constexpr (std::endian::native == std::endian::big)
        {
            if constexpr (sizeof(T) == 2) v = std::bit_cast<T>(__builtin_bswap16(std::bit_cast<uint16_t>(v)));
            else if constexpr (sizeof(T) == 4) v = std::bit_cast<T>(__builtin_bswap32(std::bit_cast<uint32_t>(v)));
            else if constexpr (sizeof(T) == 8) v = std::bit_cast<T>(__builtin_bswap64(std::bit_cast<uint64_t>(v)));
        }
        std::memcpy(p, &v, sizeof(v));
    }
}

// Whole structs or arrays made only of W-sized words (no byte fields, no padding).
template <class W, class T>
static inline void Ps2SwapWords(T &v)
{
    static_assert(sizeof(T) % sizeof(W) == 0);
    if constexpr (std::endian::native == std::endian::big && sizeof(W) > 1)
    {
        auto *p = reinterpret_cast<unsigned char *>(&v);
        for (size_t i = 0; i < sizeof(T); i += sizeof(W))
        {
            W w;
            std::memcpy(&w, p + i, sizeof(W));
            w = Ps2LoadLE<W>(&w); // swaps on big-endian
            std::memcpy(p + i, &w, sizeof(W));
        }
    }
}
template <class W, class T>
static inline void Ps2LoadWords(T &dst, const void *src)
{
    std::memcpy(&dst, src, sizeof(T));
    Ps2SwapWords<W>(dst);
}
template <class W, class T>
static inline void Ps2StoreWords(void *dst, T v)
{
    Ps2SwapWords<W>(v);
    std::memcpy(dst, &v, sizeof(T));
}

// Copy n W-sized words between guest bytes (little-endian) and a host array.
template <class W>
static inline void Ps2LoadArr(W *dst, const void *src, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        dst[i] = Ps2LoadLE<W>(static_cast<const unsigned char *>(src) + i * sizeof(W));
}
template <class W>
static inline void Ps2StoreArr(void *dst, const W *src, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        Ps2StoreLE<W>(static_cast<unsigned char *>(dst) + i * sizeof(W), src[i]);
}

// Pointer into guest memory that reads and writes little-endian: p[i] = v, T x = p[i], *p.
template <class T>
struct Ps2LePtr
{
    unsigned char *p;
    struct Ref
    {
        unsigned char *p;
        operator T() const { return Ps2LoadLE<T>(p); }
        Ref &operator=(T v) { Ps2StoreLE<T>(p, v); return *this; }
        Ref &operator=(const Ref &o) { return *this = static_cast<T>(o); }
    };
    Ps2LePtr(void *q) : p(static_cast<unsigned char *>(q)) {}
    Ps2LePtr(const void *q) : p(const_cast<unsigned char *>(static_cast<const unsigned char *>(q))) {}
    Ref operator[](size_t i) const { return Ref{p + i * sizeof(T)}; }
    Ref operator*() const { return Ref{p}; }
    explicit operator bool() const { return p != nullptr; }
};

// Convert fields of a struct read raw from a little-endian file, in place.
#define PS2_FROM_LE(x) ((x) = Ps2LoadLE<decltype(x)>(&(x)))
template <class H> static inline void Ps2ElfHeaderFromLE(H &h)
{
    PS2_FROM_LE(h.magic); PS2_FROM_LE(h.type); PS2_FROM_LE(h.machine); PS2_FROM_LE(h.entry);
    PS2_FROM_LE(h.phoff); PS2_FROM_LE(h.shoff); PS2_FROM_LE(h.flags); PS2_FROM_LE(h.ehsize);
    PS2_FROM_LE(h.phentsize); PS2_FROM_LE(h.phnum); PS2_FROM_LE(h.shentsize); PS2_FROM_LE(h.shnum); PS2_FROM_LE(h.shstrndx);
}
template <class H> static inline void Ps2ProgramHeaderFromLE(H &p)
{
    PS2_FROM_LE(p.type); PS2_FROM_LE(p.offset); PS2_FROM_LE(p.vaddr); PS2_FROM_LE(p.paddr);
    PS2_FROM_LE(p.filesz); PS2_FROM_LE(p.memsz); PS2_FROM_LE(p.flags); PS2_FROM_LE(p.align);
}
