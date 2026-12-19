#pragma once
// Frame profiler, on with PS2X_PROF=1 (on the PS3 also whenever the log stream is on). Prints one [prof] block to
// stderr every 5 s: for the game thread and for each worker that called attach(), that thread's time per game frame,
// split into exclusive categories. All times are wall clock, so they include time the thread was preempted.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <algorithm>
#include <string>
#include <vector>
#include <unistd.h>
#include "ps2_thread.h"

namespace ps2prof
{
    enum Cat { EE, DMA, VU0, VU1, SPU, GS, TEX, GSWAIT, IDLE, MMIO, SYSCALL, SCHED, IOP, EVENTS, COUNT };
    inline const char *const kNames[COUNT] = {"ee", "dma/vif", "vu0", "vu1", "spu-wait", "gs", "tex-decode", "wait", "idle",
                                              "mmio", "syscall", "sched", "iop", "events"};
    inline uint64_t guestCalls = 0, checkpoints = 0; // game thread only: dispatchGuestBranch and eeCheckpointDue calls
    enum Slot { GameThread, VifThread, GsThread, SLOTS };

    inline uint64_t ticks()
    {
#ifdef __powerpc64__
        return __builtin_ppc_get_timebase(); // no syscall; scaled to ms against steady_clock in report()
#else
        return static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
#endif
    }

    // Written only by its own thread; the game thread reads the totals when it reports.
    struct PerThread;
    inline thread_local PerThread *tlSelf = nullptr;
    struct PerThread
    {
        std::atomic<uintptr_t> stackTop{0};
        const char *name = "";
        std::atomic<int> cur{IDLE};
        std::atomic<uint64_t> last{0};
        std::atomic<uint64_t> acc[COUNT] = {};
        uint64_t reported[COUNT] = {}; // game thread only
    };

    struct State
    {
        bool on = false;
        PerThread thread[SLOTS];
        uint64_t frameStart = 0, reportStart = 0, worstTicks = 0;
        std::chrono::steady_clock::time_point reportTime{};
        uint32_t gameFrame = 0, frameAddr = 0x1101BAC; // retail NTSC-U v2.01 frame counter
        unsigned frames = 0, vblanks = 0;
        std::atomic<uint64_t> gsThread{0};
    };
    inline State s;
    // GS thread work by command kind (ps3/gs_async_backend.h): ticks and counts, printed once per report
    inline std::atomic<uint64_t> gsKindTicks[9], gsKindCount[9];
    inline std::atomic<uint32_t> padReads{0}; // port 0 scePadRead calls so far (Pad.cpp), to place a profile block in a recorded replay

    // The translated VU programs (map, characters, shadow, VU0) on the SPUs: runs, wall-clock ticks from the mailbox
    // write to the answer, VU cycles and bytes of GIF packets. Updated by the calling thread, printed with the report.
    struct ProgStats
    {
        std::atomic<uint64_t> runs{0}, ticks{0}, cycles{0}, bytes{0};
    };
    inline ProgStats prog[4];
    inline const char *const kProgNames[4] = {"map", "char", "shadow", "vu0"};

    // Call on the thread itself, near the top of its stack. Threads are told apart by their stacks (4 MB or more each):
    // the PS3 toolchain's this_thread::get_id() is the same on every thread.
    inline void attach(Slot slot, const char *name, Cat initial)
    {
        char here;
        PerThread &t = s.thread[slot];
        t.name = name;
        t.cur = initial;
        t.last = ticks();
        t.stackTop.store(reinterpret_cast<uintptr_t>(&here) + 4096, std::memory_order_release);
        tlSelf = &t;
    }

    inline PerThread *self()
    {
        if (tlSelf) // guest code may run on another stack (EeScheduler's fibers), so the stack address is not enough
            return tlSelf;
        char here;
        const uintptr_t p = reinterpret_cast<uintptr_t>(&here);
        for (PerThread &t : s.thread)
            if (t.stackTop.load(std::memory_order_acquire) - p < (4u << 20) - 8192)
                return &t;
        return nullptr;
    }

    // Where the game thread spends its time: a sampler thread reads the running guest thread's pc (EeScheduler publishes it)
    // every millisecond into 256-byte buckets of the guest address space; report() prints the busiest ones.
    inline std::atomic<const volatile uint32_t *> eePc{nullptr};
    inline uint32_t pcHist[1u << 17];
    // The same samples per instruction, for the main program (0x100000-0x300000) and the overlay area
    // (0x1e00000-0x1f00000): printed in full, cumulative, every sixth report, as "[pcx] address:count" pairs.
    inline uint32_t pcMain[0x200000 / 4], pcOverlay[0x100000 / 4];
    inline const uint8_t *guestRam = nullptr; // for the overlay entries' instruction words (overlays share addresses)
    inline uint32_t *pcExact(uint32_t pc)
    {
        if (pc - 0x100000u < 0x200000u)
            return &pcMain[(pc - 0x100000u) / 4];
        if (pc - 0x1e00000u < 0x100000u)
            return &pcOverlay[(pc - 0x1e00000u) / 4];
        return nullptr;
    }
    inline void startSampler()
    {
        new Ps2Thread([] { // never joined or destroyed
            for (;;)
            {
                usleep(1000);
                if (const volatile uint32_t *p = eePc.load(std::memory_order_relaxed))
                {
                    const uint32_t pc = *p;
                    ++pcHist[(pc >> 8) & ((1u << 17) - 1)];
                    if (uint32_t *at = pcExact(pc))
                        ++*at;
                }
            }
        });
    }

    inline void start() // call on the game thread
    {
        s.on = std::getenv("PS2X_PROF") != nullptr;
#ifdef PS2X_PLATFORM_PS3
        s.on = s.on || std::getenv("PS2X_HEARTBEAT") != nullptr;
#endif
        if (const char *a = std::getenv("PS2X_PROF_FRAME_ADDR"))
            s.frameAddr = static_cast<uint32_t>(std::strtoul(a, nullptr, 0)) & 0x1FFFFFCu;
        attach(GameThread, "game", EE);
        if (s.on)
            startSampler();
        s.frameStart = s.reportStart = ticks();
        s.reportTime = std::chrono::steady_clock::now();
    }

    inline int enter(PerThread &t, int cat)
    {
        const uint64_t now = ticks();
        const int prev = t.cur.load(std::memory_order_relaxed);
        t.acc[prev].store(t.acc[prev].load(std::memory_order_relaxed) + now - t.last.load(std::memory_order_relaxed), std::memory_order_relaxed);
        t.last.store(now, std::memory_order_relaxed);
        t.cur.store(cat, std::memory_order_relaxed);
        return prev;
    }

    struct Scope
    {
        PerThread *t = nullptr;
        int prev = 0;
        explicit Scope(Cat cat)
        {
            if (s.on && (t = self()))
                prev = enter(*t, cat);
        }
        ~Scope()
        {
            if (t)
                enter(*t, prev);
        }
    };

    struct GsThreadScope
    {
        uint64_t t0 = s.on ? ticks() : 0;
        ~GsThreadScope()
        {
            if (t0)
                s.gsThread.fetch_add(ticks() - t0, std::memory_order_relaxed);
        }
    };

    inline void report(uint64_t now, double seconds)
    {
        const double ms = seconds * 1000.0 / static_cast<double>(now - s.reportStart); // ms per tick
        const double n = s.frames ? s.frames : 1;
        const uint64_t gs = s.gsThread.exchange(0, std::memory_order_relaxed);
        char buf[256]; // printed through std::cerr: on the PS3 each thread has its own stderr, and only main's is the log file
        std::snprintf(buf, sizeof buf, "[prof] %.1f s  game frames %u (%.1f fps)  vblanks %u (%.1f/s)  worst frame %.0f ms  pad read %u",
                      seconds, s.frames, s.frames / seconds, s.vblanks, s.vblanks / seconds, s.worstTicks * ms, padReads.load());
        std::string out = buf;
        if (gs)
        {
            std::snprintf(buf, sizeof buf, "  gs thread busy %.0f%%", gs * ms / (seconds * 10.0));
            out += buf;
        }
        out += '\n';
        for (PerThread &t : s.thread)
        {
            if (!t.stackTop.load(std::memory_order_acquire))
                continue;
            std::snprintf(buf, sizeof buf, "[prof]   %-4s thread, ms/%s:", t.name, s.frames ? "frame" : "interval (no frames)");
            out += buf;
            for (int i = 0; i < COUNT; ++i)
            {
                uint64_t total = t.acc[i].load(std::memory_order_relaxed);
                const uint64_t since = t.last.load(std::memory_order_relaxed);
                if (i == t.cur.load(std::memory_order_relaxed) && now > since)
                    total += now - since; // a category still running, e.g. a long wait
                const double v = total > t.reported[i] ? (total - t.reported[i]) * ms / n : 0;
                if (total > t.reported[i])
                    t.reported[i] = total;
                if (v < 0.05)
                    continue;
                std::snprintf(buf, sizeof buf, "  %s %.1f", kNames[i], v);
                out += buf;
            }
            out += '\n';
        }
        {
            uint64_t total = 0;
            std::vector<std::pair<uint32_t, uint32_t>> top;
            for (uint32_t b = 0; b < (1u << 17); ++b)
                if (pcHist[b])
                    total += pcHist[b], top.emplace_back(pcHist[b], b);
            std::sort(top.rbegin(), top.rend());
            if (total)
            {
                out += "[prof]   game pc, 256-byte blocks (share of " + std::to_string(total) + " samples):";
                for (size_t i = 0; i < top.size() && i < 14; ++i)
                {
                    std::snprintf(buf, sizeof buf, "  %06x %.1f%%", top[i].second << 8, 100.0 * top[i].first / total);
                    out += buf;
                }
                out += '\n';
                std::fill(std::begin(pcHist), std::end(pcHist), 0u);
            }
            static unsigned reports = 0;
            if (++reports % 6 == 0)
            {
                std::string line;
                unsigned n = 0;
                auto dump = [&](const uint32_t *hist, size_t count, uint32_t base)
                {
                    for (size_t k = 0; k < count; ++k)
                        if (hist[k])
                        {
                            std::snprintf(buf, sizeof buf, " %x:%u", base + static_cast<uint32_t>(k) * 4, hist[k]);
                            line += buf;
                            if (++n % 24 == 0)
                                out += "[pcx]" + line + '\n', line.clear();
                        }
                };
                dump(pcMain, std::size(pcMain), 0x100000u);
                for (size_t k = 0; k < std::size(pcOverlay); ++k) // with the instruction now loaded there
                    if (pcOverlay[k] && guestRam)
                    {
                        const uint8_t *w = guestRam + 0x1e00000u + k * 4; // guest memory is little-endian
                        const uint32_t word = w[0] | w[1] << 8 | w[2] << 16 | static_cast<uint32_t>(w[3]) << 24;
                        std::snprintf(buf, sizeof buf, " %x:%u:%08x", 0x1e00000u + static_cast<uint32_t>(k) * 4, pcOverlay[k], word);
                        line += buf;
                        if (++n % 24 == 0)
                            out += "[pcx]" + line + '\n', line.clear();
                    }
                if (!line.empty())
                    out += "[pcx]" + line + '\n';
            }
        }
        {
            static const char *const kinds[9] = {"submit", "clut", "begin-xfer", "upload", "tex-flush", "clear", "write-vram", "finish", "display"};
            std::string line = "[prof]   gs commands per frame (ms, count):";
            bool any = false;
            for (int k = 0; k < 9; ++k)
            {
                const uint64_t t = gsKindTicks[k].exchange(0, std::memory_order_relaxed), c = gsKindCount[k].exchange(0, std::memory_order_relaxed);
                if (!c)
                    continue;
                std::snprintf(buf, sizeof buf, "  %s %.1f/%.0f", kinds[k], t * ms / n, c / n);
                line += buf, any = true;
            }
            if (any)
                out += line + '\n';
        }
        for (int k = 0; k < 4; ++k)
        {
            const uint64_t runs = prog[k].runs.exchange(0, std::memory_order_relaxed), t = prog[k].ticks.exchange(0, std::memory_order_relaxed),
                           cyc = prog[k].cycles.exchange(0, std::memory_order_relaxed), by = prog[k].bytes.exchange(0, std::memory_order_relaxed);
            if (!runs)
                continue;
            std::snprintf(buf, sizeof buf, "[prof]   spu %-6s per frame: runs %.1f  %.1f ms (%.2f ms/run)  vu cycles %.0f (%.0f/run)  packets %.1f KB\n",
                          kProgNames[k], runs / n, t * ms / n, t * ms / runs, cyc / n, static_cast<double>(cyc) / runs, by / 1024.0 / n);
            out += buf;
        }
        std::cerr << out;
        s.worstTicks = 0;
        s.frames = s.vblanks = 0;
    }

    inline void vblank(const uint8_t *rdram) // on the game thread, once per guest vblank
    {
        if (!s.on)
            return;
        guestRam = rdram;
        ++s.vblanks;
        const uint64_t now = ticks();
        const uint8_t *p = rdram + s.frameAddr;
        const uint32_t frame = p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24;
        if (frame != s.gameFrame)
        {
            s.gameFrame = frame;
            ++s.frames;
            if (now - s.frameStart > s.worstTicks)
                s.worstTicks = now - s.frameStart;
            s.frameStart = now;
        }
        const auto t = std::chrono::steady_clock::now();
        const double seconds = std::chrono::duration<double>(t - s.reportTime).count();
        if (seconds >= 5.0)
        {
            report(now, seconds);
            s.reportTime = t;
            s.reportStart = now;
        }
    }
}
