// The PS3 toolchain (ppu-g++ 13.2, thread model "single") has no std::mutex, std::recursive_mutex,
// std::condition_variable or std::shared_mutex, and std::thread has no start function. Provide them over PSL1GHT's libpthread.
// Force-include this header (-include) when building for the PS3.
#pragma once
extern "C"
{
#include <pthread.h>
}
#include <chrono>
#include <cstdint>
#include <mutex>
#include <system_error>

namespace std
{
    class mutex
    {
        pthread_mutex_t m_ = PTHREAD_MUTEX_INITIALIZER;

    public:
        constexpr mutex() noexcept = default;
        mutex(const mutex &) = delete;
        mutex &operator=(const mutex &) = delete;
        void lock() { pthread_mutex_lock(&m_); }
        bool try_lock() { return pthread_mutex_trylock(&m_) == 0; }
        void unlock() { pthread_mutex_unlock(&m_); }
        pthread_mutex_t *native_handle() { return &m_; }
    };

    class recursive_mutex
    {
        pthread_mutex_t m_;

    public:
        recursive_mutex()
        {
            pthread_mutexattr_t a;
            pthread_mutexattr_init(&a);
            pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
            pthread_mutex_init(&m_, &a);
            pthread_mutexattr_destroy(&a);
        }
        ~recursive_mutex() { pthread_mutex_destroy(&m_); }
        recursive_mutex(const recursive_mutex &) = delete;
        recursive_mutex &operator=(const recursive_mutex &) = delete;
        void lock() { pthread_mutex_lock(&m_); }
        bool try_lock() { return pthread_mutex_trylock(&m_) == 0; }
        void unlock() { pthread_mutex_unlock(&m_); }
    };

    class shared_mutex // plain exclusive lock; readers do not overlap
    {
        mutex m_;

    public:
        void lock() { m_.lock(); }
        bool try_lock() { return m_.try_lock(); }
        void unlock() { m_.unlock(); }
        void lock_shared() { m_.lock(); }
        bool try_lock_shared() { return m_.try_lock(); }
        void unlock_shared() { m_.unlock(); }
    };

    enum class cv_status { no_timeout, timeout };

    class condition_variable
    {
        pthread_cond_t c_ = PTHREAD_COND_INITIALIZER;

    public:
        condition_variable() = default;
        condition_variable(const condition_variable &) = delete;
        condition_variable &operator=(const condition_variable &) = delete;
        void notify_one() noexcept { pthread_cond_signal(&c_); }
        void notify_all() noexcept { pthread_cond_broadcast(&c_); }
        void wait(unique_lock<mutex> &l) { pthread_cond_wait(&c_, l.mutex()->native_handle()); }
        template <class P>
        void wait(unique_lock<mutex> &l, P pred)
        {
            while (!pred())
                wait(l);
        }
        template <class Clock, class Dur>
        cv_status wait_until(unique_lock<mutex> &l, const chrono::time_point<Clock, Dur> &t)
        {
            // pthread_cond_timedwait takes an absolute CLOCK_REALTIME time
            auto rel = t - Clock::now();
            auto abs = chrono::system_clock::now() + chrono::duration_cast<chrono::system_clock::duration>(rel);
            auto ns = chrono::duration_cast<chrono::nanoseconds>(abs.time_since_epoch()).count();
            timespec ts{static_cast<time_t>(ns / 1000000000), static_cast<long>(ns % 1000000000)};
            return pthread_cond_timedwait(&c_, l.mutex()->native_handle(), &ts) == 0 ? cv_status::no_timeout : cv_status::timeout;
        }
        template <class Rep, class Per>
        cv_status wait_for(unique_lock<mutex> &l, const chrono::duration<Rep, Per> &d)
        {
            return wait_until(l, chrono::steady_clock::now() + d);
        }
        template <class Rep, class Per, class P>
        bool wait_for(unique_lock<mutex> &l, const chrono::duration<Rep, Per> &d, P pred)
        {
            auto end = chrono::steady_clock::now() + d;
            while (!pred())
                if (wait_until(l, end) == cv_status::timeout)
                    return pred();
            return true;
        }
        template <class Clock, class Dur, class P>
        bool wait_until(unique_lock<mutex> &l, const chrono::time_point<Clock, Dur> &t, P pred)
        {
            while (!pred())
                if (wait_until(l, t) == cv_status::timeout)
                    return pred();
            return true;
        }
    };
}
