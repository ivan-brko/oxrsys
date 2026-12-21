// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>

// keep_cpu_warm_pct (lab): one background thread with a duty cycle, the same load as the bench's `macload cpu1@N`:
// busy N % of every 10 ms on a chain of floating-point multiply-adds, asleep for the rest of the period. With such a
// load running the Mac stays out of a slow state (a slower pipeline and more late refreshes); this lets the runtime
// make it itself, for as long as the stream runs.
namespace oxrsys::keep_warm
{

// macload's PERIOD_S (0.010 s): each period starts when the previous one's sleep ends.
inline constexpr std::chrono::nanoseconds kPeriod{10'000'000};
// Multiply-adds between two clock reads, as macload's inner `for _ in range(2000)`.
inline constexpr int kStepsPerCheck = 2000;

// The busy part of each period for pct (1-100): pct % of kPeriod. 0 outside that range.
constexpr std::chrono::nanoseconds BusyPerPeriod(int pct)
{
    if (pct < 1 || pct > 100)
    {
        return std::chrono::nanoseconds{0};
    }
    return kPeriod * pct / 100;
}

class Worker
{
public:
    Worker() = default;
    ~Worker() { Stop(); }
    Worker(const Worker&) = delete;
    Worker& operator=(const Worker&) = delete;

    // Starts the thread for pct (1-100). False, and no thread, for any other pct or when it already runs.
    bool Start(int pct);
    // Ends the thread and waits for it. Safe at any time, also when it never started; may be called again.
    void Stop();

    bool Running() const { return running_.load(std::memory_order_acquire); }
    int Pct() const { return pct_.load(std::memory_order_relaxed); }

    // What the thread did since its last Start, for the stop log and the tests.
    struct Totals
    {
        uint64_t periods = 0;
        std::chrono::nanoseconds busy{0};    // the busy parts, measured with the clock the loop uses
        std::chrono::nanoseconds elapsed{0}; // from the first period's start to the last one's end
    };
    Totals GetTotals() const;

private:
    void Loop(int pct);

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    bool stopRequested_ = false;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<int> pct_{0};
    std::atomic<uint64_t> periods_{0};
    std::atomic<int64_t> busyNs_{0};
    std::atomic<int64_t> elapsedNs_{0};
};

} // namespace oxrsys::keep_warm
