// SPDX-License-Identifier: MPL-2.0

#include "KeepWarm.h"

#include <pthread.h>
#if defined(__APPLE__)
#include <pthread/qos.h>
#endif

namespace oxrsys::keep_warm
{

bool Worker::Start(int pct)
{
    if (BusyPerPeriod(pct).count() == 0)
    {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (thread_.joinable())
    {
        return false;
    }
    stopRequested_ = false;
    pct_.store(pct, std::memory_order_relaxed);
    periods_.store(0, std::memory_order_relaxed);
    busyNs_.store(0, std::memory_order_relaxed);
    elapsedNs_.store(0, std::memory_order_relaxed);
    thread_ = std::thread(&Worker::Loop, this, pct);
    running_.store(true, std::memory_order_release);
    return true;
}

void Worker::Stop()
{
    std::thread thread;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopRequested_ = true;
        thread = std::move(thread_);
    }
    wake_.notify_all();
    if (thread.joinable())
    {
        thread.join();
    }
    running_.store(false, std::memory_order_release);
}

Worker::Totals Worker::GetTotals() const
{
    Totals totals;
    totals.periods = periods_.load(std::memory_order_relaxed);
    totals.busy = std::chrono::nanoseconds(busyNs_.load(std::memory_order_relaxed));
    totals.elapsed = std::chrono::nanoseconds(elapsedNs_.load(std::memory_order_relaxed));
    return totals;
}

void Worker::Loop(int pct)
{
#if defined(__APPLE__)
    pthread_setname_np("oxrsys.keepwarm");
    // macload's workers are separate processes at nice 0 and the default QoS; the thread that starts the stream may
    // be the app's (user-interactive) one, so set the default here rather than inherit it.
    pthread_set_qos_class_self_np(QOS_CLASS_DEFAULT, 0);
#endif
    using Clock = std::chrono::steady_clock;
    const std::chrono::nanoseconds busy = BusyPerPeriod(pct);
    double x = 1.0;
    const Clock::time_point first = Clock::now();
    while (true)
    {
        const Clock::time_point start = Clock::now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopRequested_)
            {
                break;
            }
        }
        // Busy: the same dependent multiply-add chain as macload's cpu worker, the clock read every kStepsPerCheck.
        Clock::time_point now = start;
        while (now - start < busy)
        {
            for (int i = 0; i < kStepsPerCheck; ++i)
            {
                x = x * 1.0000001 + 1e-9;
            }
            now = Clock::now();
        }
        busyNs_.fetch_add(std::chrono::duration_cast<std::chrono::nanoseconds>(now - start).count(),
                          std::memory_order_relaxed);
        // Rest: sleep what is left of the period (as macload, nothing when 100 % or when the busy part overran).
        const auto rest = kPeriod - (now - start);
        if (rest.count() > 0 && pct < 100)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait_for(lock, rest, [this] { return stopRequested_; });
        }
        periods_.fetch_add(1, std::memory_order_relaxed);
        elapsedNs_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - first).count(),
                         std::memory_order_relaxed);
    }
    // Keep the chain's result alive, so the compiler cannot drop the busy loop.
    volatile double sink = x;
    (void)sink;
}

} // namespace oxrsys::keep_warm
