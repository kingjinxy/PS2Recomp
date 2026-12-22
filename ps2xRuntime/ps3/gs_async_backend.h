// Runs a GS backend on its own thread. Calls that only change GS state are queued and run in order; calls that
// read it back wait for the queue to empty first. The inner backend is therefore only ever touched by one thread
// at a time, which it (and the PS3 toolchain's non-atomic thread_local and shared_ptr) relies on.
// One producer: the GS frontend's caller, serialized by the frontend's state mutex.
// Portable, so tools/gs_async_test.cpp can check it against the synchronous backend on the PC.
#pragma once
#include "ps2_thread.h"
#include "runtime/gs/gs_backend.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_prof.h"
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <memory>

class GSAsyncBackend final : public GSRasterBackend
{
public:
    // live: the guest's display registers. onStuck: called once if a wait sees no progress for stuckSeconds.
    GSAsyncBackend(const GSRegisters *live, std::function<void()> onStuck, size_t slots = 4096,
                   size_t maxBytes = 8u << 20, int stuckSeconds = 30)
        : m_live(live), m_onStuck(std::move(onStuck)), m_slots(slots), m_maxBytes(maxBytes), m_stuckSeconds(stuckSeconds),
          m_ring(new Command[slots])
    {
    }
    ~GSAsyncBackend() override
    {
        m_stop = true;
        m_thread.join(); // the worker finishes what is queued first
    }

    // Called on the GS thread before the registers it is given become the shown ones. Set before start().
    std::function<void(const uint64_t (&display)[3])> beforeShow;

    // The display registers in step with the queue: a page flip appears here only after the drawing before it.
    const GSRegisters *displayRegisters() const { return &m_shown; }

    void start(std::unique_ptr<GSRasterBackend> inner)
    {
        m_inner = std::move(inner);
        m_shown.pmode = m_last[0] = m_live->pmode;
        m_shown.dispfb1 = m_last[1] = m_live->dispfb1;
        m_shown.dispfb2 = m_last[2] = m_live->dispfb2;
        m_thread = Ps2Thread([this]() { run(); });
    }

    void Initialize(uint8_t *vram, uint32_t size) override
    {
        drain();
        m_hasVram = vram != nullptr;
        m_inner->Initialize(vram, size);
    }
    void Reset() override
    {
        drain();
        m_inner->Reset();
    }
    void Submit(const GSPrimitiveBatch &batch) override
    {
        Command &c = next(Kind::Submit);
        c.batch = batch;
        publish();
    }
    void LoadClut(const GSTex0Reg &tex0, const GSTexClutReg &texclut) override
    {
        Command &c = next(Kind::LoadClut);
        c.tex0 = tex0;
        c.texclut = texclut;
        publish();
    }
    void BeginTransfer(const GSTransferCommand &command) override
    {
        Command &c = next(Kind::BeginTransfer);
        c.transfer = command;
        publish();
    }
    void UploadImage(const uint8_t *data, uint32_t size) override
    {
        if (!data || !size)
            return;
        waitFor([&] { return m_bytes == 0 || m_bytes + size <= m_maxBytes; });
        Command &c = next(Kind::UploadImage);
        c.data.assign(data, data + size);
        m_bytes += size;
        publish();
    }
    void TextureFlush() override
    {
        next(Kind::TextureFlush);
        publish();
    }
    bool ClearFramebuffer(const GSContext &context, uint32_t rgba) override
    {
        Command &c = next(Kind::Clear);
        c.context = context;
        c.args[0] = rgba;
        publish();
        // What GSCpuBackend::ClearFramebufferNow returns; it depends on nothing else.
        const uint8_t psm = context.frame.psm;
        return m_hasVram && context.frame.fbw != 0 &&
               (psm == GS_PSM_CT32 || psm == GS_PSM_CT24 || psm == GS_PSM_CT16 || psm == GS_PSM_CT16S);
    }
    void WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value) override
    {
        Command &c = next(Kind::WriteVram);
        const uint32_t args[6] = {psm, base, bw, x, y, value};
        std::copy(args, args + 6, c.args);
        publish();
    }

    // Flush and a presentation sync also come from the host's main loop, so they must not touch the queue or the
    // inner backend. Every reader below flushes through the inner backend itself.
    void Flush() override {}
    void Sync(GSSyncReason reason) override
    {
        if (reason == GSSyncReason::Presentation)
            return;
        if (reason == GSSyncReason::Finish)
        {
            next(Kind::Finish);
            publish();
            return;
        }
        drain();
        m_inner->Sync(reason);
    }
    PresentationFrame Present(const GSPresentationRequest &) override { return {}; } // the RSX backend shows its own surfaces

    uint32_t ConsumeLocalToHostBytes(uint8_t *dst, uint32_t maxBytes) override
    {
        drain();
        return m_inner->ConsumeLocalToHostBytes(dst, maxBytes);
    }
    uint32_t ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const override
    {
        drain();
        return m_inner->ReadVram(psm, base, bw, x, y);
    }
    void SnapshotVram(std::vector<uint8_t> &out) const override
    {
        drain();
        m_inner->SnapshotVram(out);
    }
    GSTransferSnapshot GetTransferSnapshot() const override
    {
        drain();
        return m_inner->GetTransferSnapshot();
    }

private:
    enum class Kind : uint8_t { Submit, LoadClut, BeginTransfer, UploadImage, TextureFlush, Clear, WriteVram, Finish, Display };
    struct Command
    {
        Kind kind;
        GSPrimitiveBatch batch;
        GSTex0Reg tex0;
        GSTexClutReg texclut;
        GSTransferCommand transfer;
        GSContext context;
        uint32_t args[6];
        uint64_t display[3];
        std::vector<uint8_t> data;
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
            else if (!m_told && clock::now() - since > std::chrono::seconds(m_stuckSeconds))
            {
                m_told = true;
                std::cerr << "[gs-async] no progress for " << m_stuckSeconds << " s at command " << tail << " of " << m_head.load() << std::endl;
                m_onStuck();
            }
        }
    }
    void drain() const
    {
        waitFor([this] { return m_tail.load(std::memory_order_acquire) == m_head.load(std::memory_order_relaxed); });
    }
    Command &slot(Kind kind)
    {
        waitFor([this] { return m_head.load(std::memory_order_relaxed) - m_tail.load(std::memory_order_acquire) < m_slots; });
        Command &c = m_ring[m_head.load(std::memory_order_relaxed) % m_slots];
        c.kind = kind;
        return c;
    }
    void publish() { m_head.store(m_head.load(std::memory_order_relaxed) + 1, std::memory_order_release); }
    Command &next(Kind kind)
    {
        const uint64_t now[3] = {m_live->pmode, m_live->dispfb1, m_live->dispfb2};
        if (now[0] != m_last[0] || now[1] != m_last[1] || now[2] != m_last[2])
        {
            Command &d = slot(Kind::Display);
            for (int i = 0; i < 3; ++i)
                d.display[i] = m_last[i] = now[i];
            publish();
        }
        return slot(kind);
    }

    void show(uint64_t pmode, uint64_t dispfb1, uint64_t dispfb2)
    {
        m_shown.pmode = pmode;
        m_shown.dispfb1 = dispfb1;
        m_shown.dispfb2 = dispfb2;
    }
    void run()
    {
        ps2prof::attach(ps2prof::GsThread, "gs", ps2prof::IDLE);
        for (;;)
        {
            const uint64_t tail = m_tail.load(std::memory_order_relaxed);
            // Registers before the emptiness check: if the queue is empty after reading them, everything drawn
            // before that flip is done and it can be shown without waiting for another command.
            const uint64_t live[3] = {m_live->pmode, m_live->dispfb1, m_live->dispfb2};
            std::atomic_thread_fence(std::memory_order_seq_cst);
            if (tail == m_head.load(std::memory_order_acquire))
            {
                if (beforeShow)
                    beforeShow(live);
                show(live[0], live[1], live[2]);
                if (m_stop)
                    return;
                usleep(200);
                continue;
            }
            ps2prof::Scope profScope(ps2prof::GS);
            Command &c = m_ring[tail % m_slots];
            const uint64_t kindStart = ps2prof::s.on ? ps2prof::ticks() : 0;
            switch (c.kind)
            {
            case Kind::Submit: m_inner->Submit(c.batch); break;
            case Kind::LoadClut: m_inner->LoadClut(c.tex0, c.texclut); break;
            case Kind::BeginTransfer: m_inner->BeginTransfer(c.transfer); break;
            case Kind::UploadImage:
            {
                const size_t size = c.data.size();
                m_inner->UploadImage(c.data.data(), static_cast<uint32_t>(size));
                std::vector<uint8_t>().swap(c.data);
                m_bytes -= size;
                break;
            }
            case Kind::TextureFlush: m_inner->TextureFlush(); break;
            case Kind::Clear: m_inner->ClearFramebuffer(c.context, c.args[0]); break;
            case Kind::WriteVram: m_inner->WriteVram(c.args[0], c.args[1], c.args[2], c.args[3], c.args[4], c.args[5]); break;
            case Kind::Finish:
                m_inner->Flush();
                m_inner->Sync(GSSyncReason::Finish);
                break;
            case Kind::Display:
                if (beforeShow)
                    beforeShow(c.display);
                show(c.display[0], c.display[1], c.display[2]); break;
            }
            if (kindStart)
            {
                const int k = static_cast<int>(c.kind);
                ps2prof::gsKindTicks[k].fetch_add(ps2prof::ticks() - kindStart, std::memory_order_relaxed);
                ps2prof::gsKindCount[k].fetch_add(1, std::memory_order_relaxed);
            }
            m_tail.store(tail + 1, std::memory_order_release);
        }
    }

    const GSRegisters *m_live;
    GSRegisters m_shown{};
    uint64_t m_last[3] = {};
    std::function<void()> m_onStuck;
    const size_t m_slots, m_maxBytes;
    const int m_stuckSeconds;
    std::unique_ptr<Command[]> m_ring;
    std::unique_ptr<GSRasterBackend> m_inner;
    std::atomic<uint64_t> m_head{0}, m_tail{0};
    std::atomic<size_t> m_bytes{0};
    std::atomic<bool> m_stop{false};
    mutable bool m_told = false;
    bool m_hasVram = false;
    Ps2Thread m_thread;
};
