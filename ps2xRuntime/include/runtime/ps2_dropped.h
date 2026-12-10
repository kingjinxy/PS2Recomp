#pragma once
// Reports work the runtime skips, which would otherwise fail silently. Each (what, detail) pair
// prints on its 1st, 10th, 100th... occurrence.
#include <cstdint>
#include <cstdio>
#include <map>
#include <mutex>
#include <utility>

inline void ps2Dropped(const char *what, uint64_t detail)
{
    static std::mutex mutex;
    static std::map<std::pair<const char *, uint64_t>, std::pair<uint64_t, uint64_t>> seen; // count, next report
    std::lock_guard<std::mutex> lock(mutex);
    auto &[count, next] = seen[{what, detail}];
    if (++count < next)
        return;
    next = count * 10u;
    std::fprintf(stderr, "[dropped] %s 0x%llx (x%llu)\n", what,
                 static_cast<unsigned long long>(detail), static_cast<unsigned long long>(count));
}
