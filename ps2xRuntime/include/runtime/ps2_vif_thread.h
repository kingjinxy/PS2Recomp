// VIF1, VU1 and GIF on their own thread (what PCSX2 calls MTVU), so the EE keeps running while they work.
// On the PS2 these run beside the EE after a DMA kick; the runtime otherwise does the whole transfer inside the EE's
// write to CHCR. Off unless ps2vif::start() is called.
//
// The EE thread copies each kick's data into a job; the worker processes jobs in order. Everything else that touches
// VIF1, VU1, the GIF or the GS frontend from the EE thread calls ps2vif::idle() first, so that state is only ever
// used by one thread at a time. VU0 and VIF0 stay on the EE thread.
#pragma once
#include "ps2_thread.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_prof.h"
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <utility>
#include <vector>
#ifdef __lv2ppu__
#include <sys/thread.h>
#endif

namespace ps2vif
{
    struct Chunk
    {
        bool vif1; // else PATH3
        std::vector<uint8_t> data;
    };

    class Worker
    {
    public:
        Worker(const GSRegisters *live, std::function<void()> onStuck) : m_live(live), m_onStuck(std::move(onStuck))
        {
            show(live->pmode, live->dispfb1, live->dispfb2);
        }

        // The display registers as of the work being done: a page flip the EE makes after a kick must not reach the
        // GS backend before that kick's drawing has.
        const GSRegisters *displayRegisters() const { return &m_shown; }
        bool busy() const { return m_tail.load(std::memory_order_acquire) != m_head.load(std::memory_order_acquire); }
        uint64_t queued() const { return m_head.load(std::memory_order_acquire) - m_tail.load(std::memory_order_acquire); }

        // Set once before the first submit, on the EE thread.
        std::function<void(const std::vector<Chunk> &)> process;
        std::function<uint32_t()> fbrst; // the running EE thread's VU FBRST

        void submit(std::vector<Chunk> &&chunks)
        {
            if (!m_started)
            {
                m_started = true;
                m_thread = Ps2Thread([this]() { run(); });
            }
            size_t bytes = 0;
            for (const Chunk &c : chunks)
                bytes += c.data.size();
            waitFor([&] { return m_head.load() - m_tail.load() < kSlots && (m_bytes == 0 || m_bytes + bytes <= kMaxBytes); });
            Job &job = m_ring[m_head.load(std::memory_order_relaxed) % kSlots];
            job.chunks = std::move(chunks);
            job.bytes = bytes;
            job.display[0] = m_live->pmode;
            job.display[1] = m_live->dispfb1;
            job.display[2] = m_live->dispfb2;
            m_bytes += bytes;
            m_head.store(m_head.load(std::memory_order_relaxed) + 1, std::memory_order_release);
        }

        void idle() const
        {
            waitFor([this] { return !busy(); });
        }

    private:
        static constexpr size_t kSlots = 256, kMaxBytes = 16u << 20;
        struct Job
        {
            std::vector<Chunk> chunks;
            size_t bytes;
            uint64_t display[3];
        };

        template <class Done>
        void waitFor(Done done) const
        {
            using clock = std::chrono::steady_clock;
            if (done())
                return;
            ps2prof::Scope profScope(ps2prof::GSWAIT);
            uint64_t seen = m_tail.load();
            auto since = clock::now();
            for (unsigned n = 1; !done(); ++n)
            {
                usleep(100);
                if (n % 1024)
                    continue;
                const uint64_t tail = m_tail.load();
                if (tail != seen)
                    seen = tail, since = clock::now();
                else if (!m_told && clock::now() - since > std::chrono::seconds(30))
                {
                    m_told = true;
                    std::cerr << "[vif-async] no progress for 30 s at kick " << tail << " of " << m_head.load() << std::endl;
                    m_onStuck();
                }
            }
        }

        void show(uint64_t pmode, uint64_t dispfb1, uint64_t dispfb2)
        {
            m_shown.pmode = pmode;
            m_shown.dispfb1 = dispfb1;
            m_shown.dispfb2 = dispfb2;
        }

        void run()
        {
            ps2prof::attach(ps2prof::VifThread, "vif", ps2prof::IDLE);
#ifdef __lv2ppu__
            // LV2 does not time-slice equal priorities. This thread is the frame's critical path and sleeps through most
            // of each SPU job, so it has to preempt the EE and GS threads when it wakes. (Lower number: higher priority.)
            sys_ppu_thread_t self;
            s32 priority;
            if (!sysThreadGetId(&self) && !sysThreadGetPriority(self, &priority))
                std::cerr << "[vif-async] thread priority " << priority << " -> " << priority - 10 << ", result "
                          << sysThreadSetPriority(self, priority - 10) << std::endl;
#endif
            for (;;)
            {
                const uint64_t tail = m_tail.load(std::memory_order_relaxed);
                // Registers before the emptiness check: if nothing is queued after reading them, all earlier work is done.
                const uint64_t live[3] = {m_live->pmode, m_live->dispfb1, m_live->dispfb2};
                std::atomic_thread_fence(std::memory_order_seq_cst);
                if (tail == m_head.load(std::memory_order_acquire))
                {
                    show(live[0], live[1], live[2]);
                    usleep(200);
                    continue;
                }
                Job &job = m_ring[tail % kSlots];
                show(job.display[0], job.display[1], job.display[2]);
                process(job.chunks);
                std::vector<Chunk>().swap(job.chunks);
                m_bytes -= job.bytes;
                m_tail.store(tail + 1, std::memory_order_release);
            }
        }

        const GSRegisters *m_live;
        GSRegisters m_shown{};
        std::function<void()> m_onStuck;
        Job m_ring[kSlots]{};
        std::atomic<uint64_t> m_head{0}, m_tail{0};
        std::atomic<size_t> m_bytes{0};
        mutable bool m_told = false;
        bool m_started = false;
        Ps2Thread m_thread; // runs until the process exits
    };

    inline Worker *worker = nullptr;

    // Returns the display registers the GS backend should read. Call before the guest starts.
    inline const GSRegisters *start(const GSRegisters *live, std::function<void()> onStuck)
    {
        worker = new Worker(live, std::move(onStuck));
        std::cerr << "[vif-async] VIF1, VU1 and GIF on their own thread" << std::endl;
        return worker->displayRegisters();
    }

    // On the EE thread, before it touches VIF1, VU1, the GIF or the GS frontend itself.
    inline void idle()
    {
        if (worker)
            worker->idle();
    }
}
