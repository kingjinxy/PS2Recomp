// What newlib's C++ headers lack besides threads (see ps3_std_threads.h): C99 names in std and fenv.
// Force-include (-include) after ps3_std_threads.h when building the runtime library for the PS3.
#pragma once
#include <string>
#include <cstdlib>
// newlib's C++ headers do not export these C99 names into std, and the PPU has no fenv.h.
#include <cstdio>
#include <cmath>
namespace std
{
    using ::lrint;
    using ::lround;
    using ::_Exit;
    using ::nearbyint;
    using ::nearbyintf;
    using ::snprintf;

    enum { FE_TONEAREST = 0, FE_TOWARDZERO = 1, FE_UPWARD = 2, FE_DOWNWARD = 3 }; // the PPC FPSCR RN encoding
    inline int fegetround()
    {
        union { double d; unsigned long long u; } x;
        asm volatile("mffs %0" : "=f"(x.d));
        return static_cast<int>(x.u & 3u);
    }
    inline int fesetround(int mode)
    {
        union { double d; unsigned long long u; } x;
        asm volatile("mffs %0" : "=f"(x.d));
        x.u = (x.u & ~3ull) | static_cast<unsigned long long>(mode & 3);
        asm volatile("mtfsf 1, %0" : : "f"(x.d));
        return 0;
    }
    inline string to_string(double v) { char b[400]; snprintf(b, sizeof b, "%f", v); return b; }
    inline string to_string(float v) { return to_string(static_cast<double>(v)); }
}
using std::FE_TONEAREST;
using std::FE_TOWARDZERO;
using std::FE_UPWARD;
using std::FE_DOWNWARD;
