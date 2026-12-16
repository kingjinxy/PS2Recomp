// Ps2Thread is std::thread, except on the PS3 (ppu-g++ is built single-threaded and has no std::thread start function).
#pragma once
#include <thread>
#if defined(__lv2ppu__)
extern "C"
{
#include <pthread.h>
}
#include <functional>
#include <memory>
class Ps2Thread
{
    pthread_t t_{};
    bool on_ = false;

public:
    Ps2Thread() = default;
    template <class F>
    explicit Ps2Thread(F f)
    {
        auto *fn = new std::function<void()>(std::move(f));
        pthread_attr_t a;
        pthread_attr_init(&a);
        pthread_attr_setstacksize(&a, 4u << 20);
        on_ = pthread_create(&t_, &a, [](void *p) -> void * { std::unique_ptr<std::function<void()>> g(static_cast<std::function<void()> *>(p)); (*g)(); return nullptr; }, fn) == 0;
        pthread_attr_destroy(&a);
        if (!on_)
            delete fn;
    }
    Ps2Thread(Ps2Thread &&o) noexcept : t_(o.t_), on_(o.on_) { o.on_ = false; }
    Ps2Thread &operator=(Ps2Thread &&o) noexcept { t_ = o.t_; on_ = o.on_; o.on_ = false; return *this; }
    bool joinable() const { return on_; }
    void join() { if (on_) { pthread_join(t_, nullptr); on_ = false; } }
    static unsigned hardware_concurrency() { return 2; } // PPU: one core, two hardware threads
};
#else
using Ps2Thread = std::thread;
#endif
