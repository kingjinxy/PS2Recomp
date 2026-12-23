// Debug output over the network: if USRDIR/debug_host.txt exists, the game listens on TCP port 18194 and streams both
// log files to whoever connects (the PC connects to the PS3: connections the other way may not get through, e.g. to a
// PC in a virtual machine), and the runtime prints a heartbeat.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <net/net.h>
#include <sysmodule/sysmodule.h>
#include <unistd.h>
#include <cstdio>
#include <typeinfo>
#include <chrono>
void ps2Bench(double timebaseHz);
#include "runtime/ee_scheduler.h"
#include <cstdlib>
#include "runtime/ps2_prof.h"
extern "C"
{
#include <pthread.h>
}
#include <sys/spu.h>
void ps3StopDrawing(); // gs_rsx_backend.cpp

namespace
{
    void *logStreamThread(void *)
    {
        const int l = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET, a.sin_port = htons(18194), a.sin_addr.s_addr = htonl(INADDR_ANY);
        if (l < 0 || bind(l, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0 || listen(l, 1) != 0)
            return nullptr;
        const int c = accept(l, nullptr, nullptr);
        if (c < 0)
            return nullptr;
        const char hello[] = "[ps3] log stream connected\n";
        send(c, hello, sizeof hello - 1, 0);
        const char *paths[] = {"/dev_hdd0/game/SH2PS3000/USRDIR/sh2.log", "/dev_hdd0/game/SH2PS3000/USRDIR/sh2.err.log"};
        long sent[2] = {0, 0};
        for (;;)
        {
            for (int i = 0; i < 2; ++i)
                if (std::FILE *f = std::fopen(paths[i], "rb"))
                {
                    std::fseek(f, sent[i], SEEK_SET);
                    char buf[1024];
                    size_t n;
                    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0)
                    {
                        if (send(c, buf, n, 0) <= 0)
                        {
                            std::fclose(f);
                            close(c);
                            return nullptr;
                        }
                        sent[i] += static_cast<long>(n);
                    }
                    std::fclose(f);
                }
            usleep(100000);
        }
    }

    void startLogStream()
    {
        if (access("/dev_hdd0/game/SH2PS3000/USRDIR/debug_host.txt", F_OK) != 0)
            return;
        sysModuleLoad(SYSMODULE_NET);
        netInitialize();
        setenv("PS2X_HEARTBEAT", "1", 1);
        pthread_t t;
        pthread_create(&t, nullptr, logStreamThread, nullptr);
    }
}

// PS3 implementation of the raylib subset in raylib.h: RSX framebuffer, libaudio, libio pad.
// Video is a CPU blit into the display buffer (no RSX shaders yet); audio is a thread that fills libaudio blocks.
#include "raylib.h"
#include <malloc.h>
extern "C"
{
#include <pthread.h>
}
#include <sys/stat.h>
#include <unistd.h>
#include <cerrno>
#include <unistd.h>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <atomic>
#include <ppu-lv2.h>
#include <sys/event_queue.h>
#include <sysutil/sysutil.h>
#include <sysutil/video.h>
#include <malloc.h>
#include <sys/thread.h>
#include <ppu-lv2.h>
#include <rsx/rsx.h>
#include <audio/audio.h>
#include <io/pad.h>
#include <iostream>
#include <sys/process.h>

SYS_PROCESS_PARAM(1001, 0x100000); // 1 MB, the largest primary stack lv2 accepts; the game runs on its own 4 MB thread

namespace
{
    // Straight to the console TTY (RPCS3 prints it): shows how far a launch got before any log file exists.
    void beacon(const char *m) { write(1, m, std::strlen(m)); }
    constexpr u32 kCmdSize = 0x10000;
    constexpr u32 kHostSize = 1024 * 1024;

    gcmContextData *g_ctx = nullptr;
    bool g_rsx = false; // USRDIR/rsx: the GS draws on the RSX, and g_show puts its picture into the back buffer
    std::atomic<void (*)(u32, u32, u32, void (*)())> g_show{nullptr};
    int g_front = 0;
    void queueFlip()
    {
        gcmSetFlip(g_ctx, g_front);
        rsxFlushBuffer(g_ctx);
        gcmSetWaitFlip(g_ctx);
    }
    u32 g_fbOff[2] = {};
    u32 *g_fb[2] = {};
    u32 *g_stage = nullptr;           // main loop draws here; the present thread copies it out
    std::atomic<bool> g_full{false}; // g_stage holds a finished frame not yet copied
    u32 g_w = 0, g_h = 0, g_pitch = 0;
    bool g_windowReady = false;
    std::atomic<bool> g_exit{false};
    std::atomic<bool> g_quit{false}; // ask the present thread to leave the process

    std::atomic<u32> g_presentBeat{0};

    void sysCallback(u64 status, u64, void *)
    {
        if (status == SYSUTIL_EXIT_GAME)
            g_exit = true;
    }

    void waitFlip()
    {
        while (gcmGetFlipStatus() != 0)
            usleep(200);
        gcmResetFlipStatus();
    }

    void stopAudioPort();
    sys_spu_group_t g_spuGroups[8];
    std::atomic<u32> g_spuGroupCount{0};

    // Called on the present thread, the only one that drives the RSX. Exiting the game with the audio port running
    // and flips in flight hung the console.
    [[noreturn]] void quitProcess()
    {
        beacon("[ps3] quitting\n");
        stopAudioPort();
        // The other threads run until the process ends: without this the GS thread went on filling the RSX queue, and
        // the SPUs went on with their DMA, while it did (consoles hung at the exit, 2026-12-22).
        ps3StopDrawing();
        rsxFinish(g_ctx, 1);
        for (u32 k = 0; k < g_spuGroupCount.load(); ++k)
        {
            u32 cause, status;
            sysSpuThreadGroupTerminate(g_spuGroups[k], 0);
            sysSpuThreadGroupJoin(g_spuGroups[k], &cause, &status);
        }
        beacon("[ps3] drawing and SPUs stopped\n");
        usleep(500000);
        lv2syscall1(22, 0); // sys_process_exit
        for (;;) {}
    }

    // LV2 schedules strictly by priority and the game and GS threads are CPU-bound, so the main loop can go
    // a minute without running. The XMB is drawn on flips, so flips and system events get their own thread.
    void presentThread(void *)
    {
        int front = 0;
        int exitTicks = 0;
        gcmResetFlipStatus();
        for (;;)
        {
            ++g_presentBeat;
            sysUtilCheckCallback();
            if (g_quit || (g_exit && ++exitTicks > 120)) // the latter: the runtime did not stop in ~2 s
                quitProcess();
            if (g_rsx && !g_show.load())
                { usleep(5000); continue; } // the GS backend is still setting up the RSX
            if (auto show = g_show.load())
            {
                g_front ^= 1;
                show(g_fbOff[g_front], g_w, g_h, queueFlip);
                g_full.store(false, std::memory_order_release);
                waitFlip();
                continue;
            }
            if (g_full.load(std::memory_order_acquire))
            {
                front ^= 1;
                std::memcpy(g_fb[front], g_stage, g_pitch * g_h);
                g_full.store(false, std::memory_order_release);
            }
            gcmSetFlip(g_ctx, front);
            rsxFlushBuffer(g_ctx);
            gcmSetWaitFlip(g_ctx);
            waitFlip();
        }
    }

    // ---- audio ----
    bool g_audioReady = false;
    u32 g_port = 0;
    audioPortConfig g_acfg;
    sys_event_queue_t g_aq;
    pthread_t g_athread;
    std::atomic<bool> g_aquit{false};
    std::atomic<AudioCallback> g_acb{nullptr};
    std::atomic<bool> g_aplay{false};

    void *audioThread(void *)
    {
        const u32 n = static_cast<u32>(g_acfg.numBlocks);
        volatile u32 *readIndex = reinterpret_cast<volatile u32 *>(static_cast<u64>(g_acfg.readIndex));
        float *data = reinterpret_cast<float *>(static_cast<u64>(g_acfg.audioDataStart));
        constexpr u32 kFrames = AUDIO_BLOCK_SAMPLES;
        int16_t pcm[kFrames * 2];
        u32 last = n - 1;
        while (!g_aquit)
        {
            sys_event_t ev;
            sysEventQueueReceive(g_aq, &ev, 20 * 1000);
            const u32 target = (*readIndex + 3) % n;
            while (last != target)
            {
                last = (last + 1) % n;
                std::memset(pcm, 0, sizeof pcm);
                AudioCallback cb = g_acb;
                if (cb && g_aplay)
                    cb(pcm, kFrames);
                float *out = data + last * kFrames * 2;
                for (u32 i = 0; i < kFrames * 2; ++i)
                    out[i] = pcm[i] * (1.0f / 32768.0f);
            }
        }
        return nullptr;
    }

    void stopAudioPort()
    {
        if (!g_audioReady)
            return;
        g_aplay = false;
        g_aquit = true;
        usleep(100000); // the audio thread wakes at least every 20 ms
        audioPortStop(g_port);
        audioPortClose(g_port);
        audioQuit();
    }

    // ---- pad ----
    bool g_padInit = false;
    padData g_pad;
    bool readPad()
    {
        if (!g_padInit)
        {
            ioPadInit(7);
            g_padInit = true;
        }
        padInfo info;
        if (ioPadGetInfo(&info) != 0 || !info.status[0])
            return false;
        // libio reports len 0 when nothing new arrived since the last call, and the runtime asks once per button:
        // keep the last report (g_pad.len is only overwritten by a new one).
        padData fresh;
        if (ioPadGetData(0, &fresh) != 0)
            return false;
        if (fresh.len > 0)
            g_pad = fresh;
        else if (g_pad.len <= 0)
            return false;
        // Log each change of the buttons or of a stick (by more than 16), for checking input on the console.
        static unsigned last[8] = {};
        const unsigned now[8] = {static_cast<unsigned>(g_pad.BTN_UP | g_pad.BTN_DOWN << 1 | g_pad.BTN_LEFT << 2 | g_pad.BTN_RIGHT << 3 |
                                                       g_pad.BTN_CROSS << 4 | g_pad.BTN_CIRCLE << 5 | g_pad.BTN_SQUARE << 6 | g_pad.BTN_TRIANGLE << 7 |
                                                       g_pad.BTN_L1 << 8 | g_pad.BTN_R1 << 9 | g_pad.BTN_L2 << 10 | g_pad.BTN_R2 << 11 |
                                                       g_pad.BTN_START << 12 | g_pad.BTN_SELECT << 13),
                                 g_pad.ANA_L_H, g_pad.ANA_L_V, g_pad.ANA_R_H, g_pad.ANA_R_V};
        bool changed = now[0] != last[0];
        for (int k = 1; k < 5; ++k)
            changed |= (now[k] > last[k] ? now[k] - last[k] : last[k] - now[k]) > 16;
        if (changed)
        {
            std::cerr << "[pad] buttons 0x" << std::hex << now[0] << std::dec << " left " << now[1] << "," << now[2] << " right " << now[3] << "," << now[4] << std::endl;
            for (int k = 0; k < 5; ++k)
                last[k] = now[k];
        }
        return true;
    }
}

// newlib on the PS3 has no symlinks; the runtime only asks (std::filesystem).
extern "C"
{
    int symlink(const char *, const char *) { errno = ENOSYS; return -1; }
    ssize_t readlink(const char *, char *, size_t) { errno = ENOSYS; return -1; }
    long pathconf(const char *, int) { errno = ENOSYS; return -1; }
    int fchmod(int, mode_t) { errno = ENOSYS; return -1; }
}

// The runtime reads its options from the environment, which a PS3 launch cannot set. Same value the desktop runs have used:
// an unimplemented kernel stub returns instead of stopping the game.
namespace
{
    struct DefaultEnv
    {
        DefaultEnv()
        {
            beacon("[ps3] static init\n");
            setenv("PS2X_STUB_CONTINUE", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/vu_verify", F_OK) == 0)
                setenv("PS2X_VU_VERIFY", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/vu_sync", F_OK) == 0)
                setenv("PS2X_VU_SYNC", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/no_fibers", F_OK) == 0)
                setenv("PS2X_NO_FIBERS", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/bench", F_OK) == 0)
            {
                // Generated-code pattern timings (tools/ppu_bench.cpp), then quit.
                std::freopen("/dev_hdd0/game/SH2PS3000/USRDIR/sh2.err.log", "w", stderr);
                const auto c0 = std::chrono::steady_clock::now();
                const uint64_t t0 = __builtin_ppc_get_timebase();
                usleep(200000);
                const double hz = double(__builtin_ppc_get_timebase() - t0) /
                                  std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
                std::fprintf(stderr, "[bench] timebase %.0f Hz\n", hz);
                ps2Bench(hz);
                std::fflush(stderr);
                std::exit(0);
            }
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/sample_prof", F_OK) == 0)
                setenv("PS2X_SAMPLE_PROF", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/vu_async_check", F_OK) == 0)
                setenv("PS2X_VU_ASYNC_CHECK", "1", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/pad_replay.txt", F_OK) == 0)
                setenv("PS2X_PAD_REPLAY", "/dev_hdd0/game/SH2PS3000/USRDIR/pad_replay.txt", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/frame_capture", F_OK) == 0)
                setenv("PS2X_FRAME_CAPTURE", "/dev_hdd0/game/SH2PS3000/USRDIR/frame_capture", 0);
            if (access("/dev_hdd0/game/SH2PS3000/USRDIR/auto_input", F_OK) == 0)
                setenv("PS2X_AUTO_CROSS", "1", 0);
            // A launch from the XMB has no console: keep what the runtime prints, unbuffered so a crash loses nothing.
            if (std::freopen("/dev_hdd0/game/SH2PS3000/USRDIR/sh2.log", "w", stdout))
                setvbuf(stdout, nullptr, _IONBF, 0);
            if (std::freopen("/dev_hdd0/game/SH2PS3000/USRDIR/sh2.err.log", "w", stderr))
                setvbuf(stderr, nullptr, _IONBF, 0);
        }
    } g_defaultEnv __attribute__((init_priority(120))); // before the other files' static constructors
}

namespace
{
    // Quitting normally goes through the present thread. If that thread is stuck, or a quit it started does not finish,
    // this leaves for the XMB anyway: a console that cannot quit needs a reset.
    void quitWatchdog(void *)
    {
        u32 last = 0, stalled = 0, leaving = 0;
        for (;;)
        {
            usleep(1000000);
            const u32 beat = g_presentBeat;
            stalled = beat == last ? stalled + 1 : 0;
            last = beat;
            leaving = g_quit || g_exit ? leaving + 1 : 0;
            if (stalled >= 30 || leaving >= 15)
            {
                beacon("[ps3] watchdog: forcing the exit\n");
                stopAudioPort();
                lv2syscall1(22, 0); // sys_process_exit
            }
        }
    }

    // Unattended test runs: if USRDIR/exit_after holds a number of seconds, quit to the XMB after that long.
    void exitTimer(void *arg)
    {
        sleep(static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg)));
        beacon("[ps3] exit_after reached\n");
        g_quit = true;
        for (;;)
            sleep(60);
    }

    // USRDIR/exit_at_read holds "<pad read> <seconds>": quit that many seconds after the recorded pad replay reaches that
    // read, so that a run measures the slow scene for a few seconds and stops (exit_after stays as the backstop).
    void exitAtRead(void *arg)
    {
        const unsigned read = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg) >> 16), seconds = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg) & 0xFFFF);
        while (ps2prof::padReads.load() < read)
            sleep(1);
        sleep(seconds);
        beacon("[ps3] exit_at_read reached\n");
        g_quit = true;
        for (;;)
            sleep(60);
    }

    void startExitTimer()
    {
        if (std::FILE *g = std::fopen("/dev_hdd0/game/SH2PS3000/USRDIR/exit_at_read", "r"))
        {
            unsigned read = 0, seconds = 0;
            if (std::fscanf(g, "%u %u", &read, &seconds) == 2)
            {
                sys_ppu_thread_t t;
                sysThreadCreate(&t, exitAtRead, reinterpret_cast<void *>(static_cast<uintptr_t>((read << 16) | seconds)), 100, 0x10000, 0, const_cast<char *>("exit_at_read"));
            }
            std::fclose(g);
        }
        std::FILE *f = std::fopen("/dev_hdd0/game/SH2PS3000/USRDIR/exit_after", "r");
        if (!f)
            return;
        unsigned seconds = 0;
        if (std::fscanf(f, "%u", &seconds) == 1 && seconds > 0)
        {
            sys_ppu_thread_t t;
            sysThreadCreate(&t, exitTimer, reinterpret_cast<void *>(static_cast<uintptr_t>(seconds)), 100, 0x10000, 0, const_cast<char *>("exit_after"));
        }
        std::fclose(f);
    }
}

gcmContextData *ps3RsxContext() { return g_rsx ? g_ctx : nullptr; }
void ps3RsxSetShow(void (*show)(u32, u32, u32, void (*)())) { g_show = show; }

void SetConfigFlags(unsigned) {}
void SetTargetFPS(int) {} // vsync paces the flip

void InitWindow(int, int, const char *)
{
    beacon("[ps3] InitWindow\n");
    startLogStream();
    startExitTimer();
    g_rsx = access("/dev_hdd0/game/SH2PS3000/USRDIR/rsx", F_OK) == 0;
    const u32 hostSize = g_rsx ? 8 * 1024 * 1024 : kHostSize;
    void *host = memalign(1024 * 1024, hostSize);
    rsxInit(&g_ctx, g_rsx ? 0x400000 : kCmdSize, hostSize, host);
    videoState state;
    videoGetState(0, 0, &state);
    // Testing: 720x480 (the PS2's NTSC line count), if the display takes it; otherwise whatever mode is set.
    u8 mode = state.displayMode.resolution;
    u8 aspect = state.displayMode.aspect;
    if (videoGetResolutionAvailability(VIDEO_PRIMARY, VIDEO_RESOLUTION_480, VIDEO_ASPECT_4_3, 0) == 1)
    {
        mode = VIDEO_RESOLUTION_480;
        aspect = VIDEO_ASPECT_4_3;
    }
    videoResolution res;
    videoGetResolution(mode, &res);
    videoConfiguration vc{};
    vc.resolution = mode;
    vc.format = VIDEO_BUFFER_FORMAT_XRGB;
    vc.pitch = res.width * 4;
    vc.aspect = aspect;
    videoConfigure(0, &vc, nullptr, 0);
    gcmSetFlipMode(GCM_FLIP_VSYNC);
    g_w = res.width;
    g_h = res.height;
    g_pitch = res.width * 4;
    for (int i = 0; i < 2; ++i)
    {
        g_fb[i] = static_cast<u32 *>(rsxMemalign(64, g_pitch * g_h));
        u32 off = 0;
        gcmAddressToOffset(g_fb[i], &off);
        gcmSetDisplayBuffer(i, off, g_pitch, g_w, g_h);
        g_fbOff[i] = off;
        std::memset(g_fb[i], 0, g_pitch * g_h);
    }
    g_stage = static_cast<u32 *>(std::calloc(g_h, g_pitch));
    sysUtilRegisterCallback(0, sysCallback, nullptr);
    sys_ppu_thread_t presenter;
    sysThreadCreate(&presenter, presentThread, nullptr, 200, 0x10000, 0, const_cast<char *>("present"));
    sys_ppu_thread_t watchdog;
    sysThreadCreate(&watchdog, quitWatchdog, nullptr, 50, 0x10000, 0, const_cast<char *>("quit watchdog"));
    // Run on the EE (game) thread. Below the other default-priority threads (GS/RSX, audio, logging): LV2 does not
    // time-slice equal priorities, and the EE waiting on threads that could not run cost about 10% of progress in the
    // bathroom replay (tried 991, 996 for GS only, 1011 and 1021). Lower number: higher priority.
    sys_ppu_thread_t self;
    s32 priority;
    if (!sysThreadGetId(&self) && !sysThreadGetPriority(self, &priority))
        std::cerr << "[host] EE thread priority " << priority << " -> " << priority + 20 << ", result " << sysThreadSetPriority(self, priority + 20) << std::endl;
    g_windowReady = true;
}

void CloseWindow() { g_windowReady = false; }
bool IsWindowReady() { return g_windowReady; }
bool WindowShouldClose() { return g_exit; }
int GetScreenWidth() { return static_cast<int>(g_w); }
int GetScreenHeight() { return static_cast<int>(g_h); }

void BeginDrawing()
{
    while (g_full.load(std::memory_order_acquire))
        usleep(2000);
}
void ClearBackground(Color) { std::memset(g_stage, 0, g_pitch * g_h); }

void ps3RequestQuit() { g_quit = true; }
void ps3StopAtExit(uint32_t spuGroup) // SPU thread groups to stop before the process ends
{
    const u32 k = g_spuGroupCount.fetch_add(1);
    if (k < 8)
        g_spuGroups[k] = spuGroup;
}

// for the heartbeat: heap in use and free lv2 user memory, in KB
extern "C" void ps3MemStats(unsigned *heapKB, unsigned *freeKB)
{
    u32 info[2] = {};
    {
        lv2syscall1(352, reinterpret_cast<u64>(info)); // sys_memory_get_user_memory_size
    }
    const auto mi = mallinfo();
    static std::atomic<unsigned> grown{0};
    if (const unsigned arena = static_cast<unsigned>(mi.arena) >> 10; grown.exchange(arena) != arena) // free but not at the top: fragmented
        std::fprintf(stderr, "[heap] taken %u KB, in use %u, free inside %u in %u pieces, free at the top %u\n", arena, static_cast<unsigned>(mi.uordblks) >> 10,
                     static_cast<unsigned>(mi.fordblks - mi.keepcost) >> 10, static_cast<unsigned>(mi.ordblks), static_cast<unsigned>(mi.keepcost) >> 10);
    *heapKB = static_cast<unsigned>(mi.uordblks) >> 10;
    *freeKB = info[1] >> 10;
}

void EndDrawing() { g_full.store(true, std::memory_order_release); }

Image GenImageColor(int width, int height, Color)
{
    return Image{std::calloc(static_cast<size_t>(width) * height, 4), width, height, 1, 7};
}
void UnloadImage(Image image) { std::free(image.data); }

Texture2D LoadTextureFromImage(Image image)
{
    const size_t bytes = static_cast<size_t>(image.width) * image.height * 4;
    void *copy = std::malloc(bytes);
    std::memcpy(copy, image.data, bytes);
    return Texture2D{static_cast<unsigned>(reinterpret_cast<uintptr_t>(copy)), image.width, image.height, 1, 7};
}
void UpdateTexture(Texture2D t, const void *pixels)
{
    std::memcpy(reinterpret_cast<void *>(static_cast<uintptr_t>(t.id)), pixels, static_cast<size_t>(t.width) * t.height * 4);
}
void UnloadTexture(Texture2D t) { std::free(reinterpret_cast<void *>(static_cast<uintptr_t>(t.id))); }

// Nearest-neighbour scaled copy of the R8G8B8A8 texture into the back buffer (XRGB words).
void DrawTexturePro(Texture2D t, Rectangle s, Rectangle d, Vector2, float, Color)
{
    const u32 *src = reinterpret_cast<const u32 *>(static_cast<uintptr_t>(t.id));
    const int dw = static_cast<int>(d.width), dh = static_cast<int>(d.height);
    const int dx0 = static_cast<int>(d.x), dy0 = static_cast<int>(d.y);
    if (dw <= 0 || dh <= 0)
        return;
    static std::vector<u32> line;
    static std::vector<int> xmap;
    line.resize(dw);
    xmap.resize(dw);
    for (int x = 0; x < dw; ++x)
        xmap[x] = static_cast<int>(s.x) + static_cast<int>((static_cast<long long>(x) * static_cast<int>(s.width)) / dw);
    u32 *fb = g_stage;
    int lastSy = -1;
    for (int y = 0; y < dh; ++y)
    {
        const int dy = dy0 + y;
        if (dy < 0 || dy >= static_cast<int>(g_h))
            continue;
        const int sy = static_cast<int>(s.y) + static_cast<int>((static_cast<long long>(y) * static_cast<int>(s.height)) / dh);
        if (sy != lastSy)
        {
            const u32 *row = src + static_cast<size_t>(sy) * t.width;
            for (int x = 0; x < dw; ++x)
                line[x] = row[xmap[x]] >> 8; // bytes R,G,B,A in memory -> big-endian word 0xRRGGBBAA -> 0x00RRGGBB
            lastSy = sy;
        }
        std::memcpy(fb + static_cast<size_t>(dy) * (g_pitch / 4) + dx0, line.data(), static_cast<size_t>(dw) * 4);
    }
}

void InitAudioDevice()
{
    if (audioInit() != 0)
        return;
    audioPortParam p{};
    p.numChannels = AUDIO_PORT_2CH;
    p.numBlocks = AUDIO_BLOCK_8;
    if (audioPortOpen(&p, &g_port) != 0)
        return;
    audioGetPortConfig(g_port, &g_acfg);
    sys_ipc_key_t key;
    audioCreateNotifyEventQueue(&g_aq, &key);
    audioSetNotifyEventQueue(key);
    audioPortStart(g_port);
    pthread_create(&g_athread, nullptr, audioThread, nullptr);
    g_audioReady = true;
}
void CloseAudioDevice()
{
    if (!g_audioReady)
        return;
    g_aquit = true;
    pthread_join(g_athread, nullptr);
    audioPortStop(g_port);
    audioPortClose(g_port);
    audioQuit();
    g_audioReady = false;
}
bool IsAudioDeviceReady() { return g_audioReady; }
AudioStream LoadAudioStream(unsigned r, unsigned bits, unsigned ch) { return AudioStream{nullptr, nullptr, r, bits, ch}; }
bool IsAudioStreamValid(AudioStream s) { return s.sampleRate == 48000 && s.sampleSize == 16 && s.channels == 2; } // the port is fixed at 48 kHz stereo
void SetAudioStreamCallback(AudioStream, AudioCallback cb) { g_acb = cb; }
void PlayAudioStream(AudioStream) { g_aplay = true; }
void StopAudioStream(AudioStream) { g_aplay = false; }
void UnloadAudioStream(AudioStream) { g_acb = nullptr; }

Wave LoadWaveFromMemory(const char *, const unsigned char *, int) { return Wave{}; }
Sound LoadSoundFromWave(Wave) { return Sound{}; }
void UnloadWave(Wave) {}
void UnloadSound(Sound) {}
void PlaySound(Sound) {}
void StopSound(Sound) {}
bool IsSoundPlaying(Sound) { return false; }
void SetSoundPitch(Sound, float) {}
void SetSoundVolume(Sound, float) {}

bool IsKeyDown(int) { return false; }
bool IsKeyPressed(int) { return false; }
bool IsGamepadAvailable(int pad)
{
    if (pad != 0)
        return false;
    padInfo info;
    if (!g_padInit)
    {
        ioPadInit(7);
        g_padInit = true;
    }
    return ioPadGetInfo(&info) == 0 && info.status[0];
}
bool IsGamepadButtonDown(int pad, int b)
{
    if (pad != 0 || !readPad())
        return false;
    switch (b)
    {
    case GAMEPAD_BUTTON_LEFT_FACE_UP: return g_pad.BTN_UP;
    case GAMEPAD_BUTTON_LEFT_FACE_RIGHT: return g_pad.BTN_RIGHT;
    case GAMEPAD_BUTTON_LEFT_FACE_DOWN: return g_pad.BTN_DOWN;
    case GAMEPAD_BUTTON_LEFT_FACE_LEFT: return g_pad.BTN_LEFT;
    case GAMEPAD_BUTTON_RIGHT_FACE_UP: return g_pad.BTN_TRIANGLE;
    case GAMEPAD_BUTTON_RIGHT_FACE_RIGHT: return g_pad.BTN_CIRCLE;
    case GAMEPAD_BUTTON_RIGHT_FACE_DOWN: return g_pad.BTN_CROSS;
    case GAMEPAD_BUTTON_RIGHT_FACE_LEFT: return g_pad.BTN_SQUARE;
    case GAMEPAD_BUTTON_LEFT_TRIGGER_1: return g_pad.BTN_L1;
    case GAMEPAD_BUTTON_LEFT_TRIGGER_2: return g_pad.BTN_L2;
    case GAMEPAD_BUTTON_RIGHT_TRIGGER_1: return g_pad.BTN_R1;
    case GAMEPAD_BUTTON_RIGHT_TRIGGER_2: return g_pad.BTN_R2;
    case GAMEPAD_BUTTON_MIDDLE_LEFT: return g_pad.BTN_SELECT;
    case GAMEPAD_BUTTON_MIDDLE_RIGHT: return g_pad.BTN_START;
    case GAMEPAD_BUTTON_LEFT_THUMB: return g_pad.BTN_L3;
    case GAMEPAD_BUTTON_RIGHT_THUMB: return g_pad.BTN_R3;
    }
    return false;
}
float GetGamepadAxisMovement(int pad, int axis)
{
    if (pad != 0 || !readPad())
        return 0.0f;
    unsigned v = 128;
    switch (axis)
    {
    case GAMEPAD_AXIS_LEFT_X: v = g_pad.ANA_L_H; break;
    case GAMEPAD_AXIS_LEFT_Y: v = g_pad.ANA_L_V; break;
    case GAMEPAD_AXIS_RIGHT_X: v = g_pad.ANA_R_H; break;
    case GAMEPAD_AXIS_RIGHT_Y: v = g_pad.ANA_R_V; break;
    case GAMEPAD_AXIS_LEFT_TRIGGER: return g_pad.PRE_L2 / 255.0f * 2.0f - 1.0f;
    case GAMEPAD_AXIS_RIGHT_TRIGGER: return g_pad.PRE_R2 / 255.0f * 2.0f - 1.0f;
    }
    return (static_cast<float>(v) - 128.0f) / 128.0f;
}

#include <sys/time.h>
// PSL1GHT's times() never fills in struct tms, so newlib's clock() returns stack garbage, and libpthread measures
// every timeout with clock(): timed waits never expire. It expects microseconds.
extern "C" clock_t clock()
{
    timeval tv;
    gettimeofday(&tv, nullptr);
    return static_cast<clock_t>(tv.tv_sec) * 1000000 + tv.tv_usec;
}

#include <sys/sem.h>
// PSL1GHT passes a timeout of 0 ("poll", which libpthread uses to clean up after a timed-out wait) to lv2, where 0
// means wait forever. Linked with -Wl,--wrap=pte_osSemaphorePend.
// This toolchain's libsupc++ keeps the C++ exception state (caught-exception stack, uncaught count) in one global for
// the whole process. With the game, VIF and GS threads all able to throw, give each thread its own. Linked with
// -Wl,--wrap=__cxa_get_globals,--wrap=__cxa_get_globals_fast. Same 16-byte layout as libsupc++'s __cxa_eh_globals.
namespace
{
    struct EhGlobals
    {
        void *caughtExceptions;
        unsigned int uncaughtExceptions;
    };
    static_assert(sizeof(EhGlobals) == 16, "libsupc++ __cxa_eh_globals layout");
    thread_local EhGlobals t_ehGlobals{};
}
extern "C" void *__wrap___cxa_get_globals() { return &t_ehGlobals; }
extern "C" void *__wrap___cxa_get_globals_fast() { return &t_ehGlobals; }

// libsupc++ here is built without thread support: a function-local static that two threads initialise at once
// throws recursive_init_error (seen as "[terminate] std::exception" when VU0 and VU1 first start the SPUs together).
// These guards wait instead. One recursive lock for all statics; byte 0 of the guard is the "done" flag.
namespace
{
    pthread_mutex_t g_guardLock;
    pthread_once_t g_guardOnce = PTHREAD_ONCE_INIT;
    void guardLockInit()
    {
        pthread_mutexattr_t a;
        pthread_mutexattr_init(&a);
        pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
        pthread_mutex_init(&g_guardLock, &a);
    }
}
extern "C" int __wrap___cxa_guard_acquire(uint64_t *g)
{
    if (__atomic_load_n(reinterpret_cast<uint8_t *>(g), __ATOMIC_ACQUIRE))
        return 0;
    pthread_once(&g_guardOnce, guardLockInit);
    pthread_mutex_lock(&g_guardLock);
    if (*reinterpret_cast<uint8_t *>(g))
    {
        pthread_mutex_unlock(&g_guardLock);
        return 0;
    }
    return 1;
}
extern "C" void __wrap___cxa_guard_release(uint64_t *g)
{
    __atomic_store_n(reinterpret_cast<uint8_t *>(g), uint8_t(1), __ATOMIC_RELEASE);
    pthread_mutex_unlock(&g_guardLock);
}
extern "C" void __wrap___cxa_guard_abort(uint64_t *) { pthread_mutex_unlock(&g_guardLock); }

// Logs every throw except the scheduler's own transfer, to find stray exceptions.
extern "C" [[noreturn]] void __real___cxa_throw(void *, std::type_info *, void (*)(void *));
extern "C" [[noreturn]] void __wrap___cxa_throw(void *obj, std::type_info *tinfo, void (*dest)(void *))
{
    if (*tinfo != typeid(EeDispatcherTransfer))
        { std::fprintf(stderr, "[throw] %s from %p\n", tinfo->name(), __builtin_return_address(0)); std::fflush(stderr); }
    __real___cxa_throw(obj, tinfo, dest);
}

extern "C" int __real_pte_osSemaphorePend(sys_sem_t sem, unsigned int *timeoutMs);
extern "C" int __wrap_pte_osSemaphorePend(sys_sem_t sem, unsigned int *timeoutMs)
{
    if (timeoutMs && *timeoutMs == 0)
        return sysSemTryWait(sem) == 0 ? 0 : 3; // PTE_OS_OK : PTE_OS_TIMEOUT
    return __real_pte_osSemaphorePend(sem, timeoutMs);
}
