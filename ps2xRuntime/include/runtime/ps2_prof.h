#pragma once
// Frame profiler, on with PS2X_PROF=1 (on the PS3 also whenever the log stream is on). Prints one [prof] block to
// stderr every 5 s. The game thread's time is split into exclusive categories that add up to wall time; the GS
// thread has one busy counter. All times are wall clock, so they include time the thread was preempted.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <thread>

namespace ps2prof
{
    enum Cat { EE, DMA, VU0, VU1, GS, GSWAIT, IDLE, COUNT };

    inline uint64_t ticks()
    {
#ifdef __powerpc64__
        return __builtin_ppc_get_timebase(); // no syscall; scaled to ms against steady_clock in report()
#else
        return static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
#endif
    }

    struct State
    {
        bool on = false;
        std::thread::id owner{}; // the game thread; scopes on other threads do nothing
        int cur = EE;
        uint64_t last = 0;
        uint64_t acc[COUNT] = {};   // since the last game frame
        uint64_t total[COUNT] = {}; // since the last report
        uint64_t worst[COUNT] = {}, worstTicks = 0;
        uint64_t frameStart = 0, reportStart = 0;
        std::chrono::steady_clock::time_point reportTime{};
        uint32_t gameFrame = 0, frameAddr = 0x1101BAC; // retail NTSC-U v2.01 frame counter
        unsigned frames = 0, vblanks = 0;
        std::atomic<uint64_t> gsThread{0};
    };
    inline State s;

    inline void start() // call on the game thread
    {
        s.on = std::getenv("PS2X_PROF") != nullptr;
#ifdef PS2X_PLATFORM_PS3
        s.on = s.on || std::getenv("PS2X_HEARTBEAT") != nullptr;
#endif
        if (const char *a = std::getenv("PS2X_PROF_FRAME_ADDR"))
            s.frameAddr = static_cast<uint32_t>(std::strtoul(a, nullptr, 0)) & 0x1FFFFFCu;
        s.owner = std::this_thread::get_id();
        s.last = s.frameStart = s.reportStart = ticks();
        s.reportTime = std::chrono::steady_clock::now();
    }

    inline int enter(int cat)
    {
        const uint64_t now = ticks();
        s.acc[s.cur] += now - s.last;
        s.last = now;
        const int prev = s.cur;
        s.cur = cat;
        return prev;
    }

    struct Scope
    {
        int prev = -1;
        explicit Scope(Cat cat)
        {
            if (s.on && std::this_thread::get_id() == s.owner)
                prev = enter(cat);
        }
        ~Scope()
        {
            if (prev >= 0)
                enter(prev);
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
        for (int i = 0; i < COUNT; ++i) // include the unfinished frame
            s.total[i] += s.acc[i], s.acc[i] = 0;
        const double ms = seconds * 1000.0 / static_cast<double>(now - s.reportStart); // ms per tick
        const double n = s.frames ? s.frames : 1;
        const uint64_t gs = s.gsThread.exchange(0, std::memory_order_relaxed);
        char buf[256]; // printed through std::cerr: on the PS3 each thread has its own stderr, and only main's is the log file
        auto line = [&buf](const char *what, const uint64_t *t, double k) {
            std::snprintf(buf, sizeof buf, "[prof]   %s ms: ee %.1f  dma/vif %.1f  vu0 %.1f  vu1 %.1f  gs %.1f  gs-wait %.1f  idle %.1f\n",
                         what, t[EE] * k, t[DMA] * k, t[VU0] * k, t[VU1] * k, t[GS] * k, t[GSWAIT] * k, t[IDLE] * k);
            std::cerr << buf;
        };
        std::snprintf(buf, sizeof buf, "[prof] %.1f s  game frames %u (%.1f fps)  vblanks %u (%.1f/s)  gs thread busy %.0f%%\n",
                     seconds, s.frames, s.frames / seconds, s.vblanks, s.vblanks / seconds, gs * ms / (seconds * 10.0));
        std::cerr << buf;
        line(s.frames ? "avg/frame" : "no frames, whole interval", s.total, ms / n);
        if (s.worstTicks)
        {
            char label[48];
            std::snprintf(label, sizeof label, "worst frame %.1f", s.worstTicks * ms);
            line(label, s.worst, ms);
        }
        for (int i = 0; i < COUNT; ++i)
            s.total[i] = s.worst[i] = 0;
        s.worstTicks = 0;
        s.frames = s.vblanks = 0;
    }

    inline void vblank(const uint8_t *rdram) // on the game thread, once per guest vblank
    {
        if (!s.on)
            return;
        ++s.vblanks;
        enter(s.cur);
        const uint64_t now = s.last;
        const uint8_t *p = rdram + s.frameAddr;
        const uint32_t frame = p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24;
        if (frame != s.gameFrame)
        {
            s.gameFrame = frame;
            ++s.frames;
            if (now - s.frameStart > s.worstTicks)
            {
                s.worstTicks = now - s.frameStart;
                for (int i = 0; i < COUNT; ++i)
                    s.worst[i] = s.acc[i];
            }
            for (int i = 0; i < COUNT; ++i)
                s.total[i] += s.acc[i], s.acc[i] = 0;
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
