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
#include <string>

namespace ps2prof
{
    enum Cat { EE, DMA, VU0, VU1, SPU, GS, TEX, GSWAIT, IDLE, COUNT };
    inline const char *const kNames[COUNT] = {"ee", "dma/vif", "vu0", "vu1", "spu-wait", "gs", "tex-decode", "wait", "idle"};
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
    }

    inline PerThread *self()
    {
        char here;
        const uintptr_t p = reinterpret_cast<uintptr_t>(&here);
        for (PerThread &t : s.thread)
            if (t.stackTop.load(std::memory_order_acquire) - p < (4u << 20) - 8192)
                return &t;
        return nullptr;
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
        std::snprintf(buf, sizeof buf, "[prof] %.1f s  game frames %u (%.1f fps)  vblanks %u (%.1f/s)  worst frame %.0f ms",
                      seconds, s.frames, s.frames / seconds, s.vblanks, s.vblanks / seconds, s.worstTicks * ms);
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
        std::cerr << out;
        s.worstTicks = 0;
        s.frames = s.vblanks = 0;
    }

    inline void vblank(const uint8_t *rdram) // on the game thread, once per guest vblank
    {
        if (!s.on)
            return;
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
