// Records whole frames of GS work for offline replay (tools/gs_replay.cpp). Wraps another backend.
// PS2X_GSCAP=<dir> PS2X_GSCAP_FRAMES=<counter address, hex>:<value>,<value>,...
// When the guest word at the address first equals a listed value, everything until it changes is written to
// <dir>/frame_<value>.gscap: local memory at the start, the commands in order, local memory at the end.
// With recordInput(gs) the GIF packets entering the front end are recorded too, with the front end's drawing state
// at the start of the file; files then open and close only between packets, so a replay of the packets from that
// state must give exactly the recorded commands (tools/gs_front_check.cpp).
#pragma once
#include "runtime/gs/gs_backend.h"
#include "runtime/gs/gs_frontend.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <set>
#include <string>

namespace gscap
{
    enum Op : uint8_t { Submit, LoadClut, BeginTransfer, UploadImage, TextureFlush, Clear, WriteVram, ReadBack, ReadVram, Present, End, Gif, FrontState, NativeUpload };
    constexpr uint32_t kVramSize = 4u * 1024u * 1024u;
}

class GSCaptureBackend final : public GSRasterBackend
{
public:
    GSCaptureBackend(std::unique_ptr<GSRasterBackend> inner, const uint8_t *rdram, const char *dir, const char *frames)
        : m_inner(std::move(inner)), m_rdram(rdram), m_dir(dir)
    {
        char *p = nullptr;
        m_address = static_cast<uint32_t>(std::strtoul(frames, &p, 16));
        while (*p == ':' || *p == ',')
            m_wanted.insert(static_cast<uint32_t>(std::strtoul(p + 1, &p, 10)));
    }

    // Record the front end's input as well (see the top of this file).
    void recordInput(GS &gs)
    {
        m_input = true;
        gs.onGifPacketUser = this;
        gs.onGifPacket = [](void *user, const GS &g, const uint8_t *data, uint32_t size)
        { static_cast<GSCaptureBackend *>(user)->input(g, gscap::Gif, nullptr, 0, data, size); };
        gs.onNativeUpload = [](void *user, const GS &g, const uint64_t regs[4], const uint8_t *data, uint32_t size)
        { static_cast<GSCaptureBackend *>(user)->input(g, gscap::NativeUpload, regs, 32, data, size); };
    }

    void Initialize(uint8_t *vram, uint32_t size) override { m_inner->Initialize(vram, size); }
    void Reset() override { m_inner->Reset(); }
    void Submit(const GSPrimitiveBatch &b) override { rec(gscap::Submit, &b, sizeof b); m_inner->Submit(b); }
    void LoadClut(const GSTex0Reg &t, const GSTexClutReg &c) override
    {
        struct { GSTex0Reg t; GSTexClutReg c; } v{t, c};
        rec(gscap::LoadClut, &v, sizeof v);
        m_inner->LoadClut(t, c);
    }
    void BeginTransfer(const GSTransferCommand &c) override { rec(gscap::BeginTransfer, &c, sizeof c); m_inner->BeginTransfer(c); }
    void UploadImage(const uint8_t *d, uint32_t n) override { rec(gscap::UploadImage, d, n); m_inner->UploadImage(d, n); }
    void Flush() override { m_inner->Flush(); }
    void TextureFlush() override { rec(gscap::TextureFlush, nullptr, 0); m_inner->TextureFlush(); }
    void Sync(GSSyncReason r) override { m_inner->Sync(r); }
    PresentationFrame Present(const GSPresentationRequest &r) override
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_display = r;
        }
        return m_inner->Present(r);
    }
    bool ClearFramebuffer(const GSContext &c, uint32_t rgba) override
    {
        struct { GSContext c; uint32_t rgba; } v{c, rgba};
        rec(gscap::Clear, &v, sizeof v);
        return m_inner->ClearFramebuffer(c, rgba);
    }
    uint32_t ConsumeLocalToHostBytes(uint8_t *dst, uint32_t max) override
    {
        rec(gscap::ReadBack, &max, sizeof max);
        return m_inner->ConsumeLocalToHostBytes(dst, max);
    }
    uint32_t ReadVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y) const override
    {
        const uint32_t v[5] = {psm, base, bw, x, y};
        const_cast<GSCaptureBackend *>(this)->rec(gscap::ReadVram, v, sizeof v);
        return m_inner->ReadVram(psm, base, bw, x, y);
    }
    void WriteVram(uint32_t psm, uint32_t base, uint32_t bw, uint32_t x, uint32_t y, uint32_t value) override
    {
        const uint32_t v[6] = {psm, base, bw, x, y, value};
        rec(gscap::WriteVram, v, sizeof v);
        m_inner->WriteVram(psm, base, bw, x, y, value);
    }
    void SnapshotVram(std::vector<uint8_t> &out) const override { m_inner->SnapshotVram(out); }
    GSTransferSnapshot GetTransferSnapshot() const override { return m_inner->GetTransferSnapshot(); }

private:
    // A packet boundary: the only place files open and close when input is recorded.
    void input(const GS &gs, gscap::Op op, const void *head, uint32_t headSize, const uint8_t *data, uint32_t size)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        boundary(&gs);
        if (!m_file)
            return;
        std::fputc(op, m_file);
        const uint32_t total = headSize + size;
        std::fwrite(&total, 4, 1, m_file);
        if (headSize)
            std::fwrite(head, 1, headSize, m_file);
        std::fwrite(data, 1, size, m_file);
    }
    void boundary(const GS *gs)
    {
        uint32_t now;
        std::memcpy(&now, m_rdram + m_address, 4);
        if (m_file && now != m_frame && (gs || !m_input))
        {
            record(gscap::Present, &m_display, sizeof m_display);
            record(gscap::End, nullptr, 0);
            vram();
            std::fclose(m_file);
            m_file = nullptr;
            std::fprintf(stderr, "[gscap] frame %u saved\n", m_frame);
        }
        if (!m_file && (gs || !m_input) && m_wanted.erase(now))
        {
            m_frame = now;
            m_file = std::fopen((m_dir + "/frame_" + std::to_string(now) + ".gscap").c_str(), "wb");
            if (m_file)
                vram();
            if (m_file && gs)
            {
                const GS::FrontState state = gs->frontState();
                record(gscap::FrontState, &state, sizeof state);
            }
        }
    }
    void rec(gscap::Op op, const void *data, uint32_t size)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_input)
            boundary(nullptr);
        if (m_file)
            record(op, data, size);
    }
    void record(gscap::Op op, const void *data, uint32_t size)
    {
        std::fputc(op, m_file);
        std::fwrite(&size, 4, 1, m_file);
        if (size)
            std::fwrite(data, 1, size, m_file);
    }
    void vram()
    {
        std::vector<uint8_t> v;
        m_inner->SnapshotVram(v);
        v.resize(gscap::kVramSize);
        std::fwrite(v.data(), 1, v.size(), m_file);
    }

    std::unique_ptr<GSRasterBackend> m_inner;
    const uint8_t *m_rdram;
    std::string m_dir;
    uint32_t m_address = 0, m_frame = 0;
    std::set<uint32_t> m_wanted;
    std::FILE *m_file = nullptr;
    GSPresentationRequest m_display{};
    std::mutex m_mutex;
    bool m_input = false;
};
