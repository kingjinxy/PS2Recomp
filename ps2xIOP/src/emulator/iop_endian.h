// IOP memory and IRX files are little-endian, whatever the host is.
#pragma once
#include <algorithm>
#include <bit>
#include <cstring>

namespace ps2x::iop::detail
{
    template <class T>
    T loadLE(const void *p)
    {
        T value;
        std::memcpy(&value, p, sizeof(value));
        if constexpr (std::endian::native == std::endian::big)
            std::reverse(reinterpret_cast<unsigned char *>(&value), reinterpret_cast<unsigned char *>(&value) + sizeof(value));
        return value;
    }

    template <class T>
    void storeLE(void *p, T value)
    {
        if constexpr (std::endian::native == std::endian::big)
            std::reverse(reinterpret_cast<unsigned char *>(&value), reinterpret_cast<unsigned char *>(&value) + sizeof(value));
        std::memcpy(p, &value, sizeof(value));
    }
}
