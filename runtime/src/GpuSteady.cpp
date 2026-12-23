// SPDX-License-Identifier: MPL-2.0

#include "GpuSteady.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <pthread.h>
#include <utility>
#if defined(__APPLE__)
#include <pthread/qos.h>
#endif

namespace oxrsys::gpu_steady
{

const char* Describe(Rest rest)
{
    switch (rest)
    {
        case Rest::None:
            return "running";
        case Rest::NoPictures:
            return "no pictures are being sent";
        case Rest::Heat:
            return "macOS reports serious heat";
        case Rest::Battery:
            return "the Mac runs on battery";
        case Rest::LowPowerMode:
            return "Low Power Mode is on";
        case Rest::ChipFull:
            return "the application misses its rate and needs the whole chip";
        case Rest::CommandFailed:
            return "a command failed; off for the rest of this stream";
        case Rest::StreamEnded:
            return "the stream ended";
    }
    return "unknown";
}

void Policy::Pause(Clock::time_point now)
{
    if (running_ && now - runningSince_ >= limits_.goodAfter)
    {
        pause_ = limits_.firstPause;
    }
    chipFull_ = true;
    pauseEnd_ = now + pause_;
    pause_ = std::min(pause_ * 2, limits_.longestPause);
    lowWindows_ = 0;
    lastWindowGood_ = false; // a whole window without the filler has to be good first
    windowStart_ = now;
    windowPictures_ = pictures_;
}

Rest Policy::Step(Clock::time_point now, uint64_t pictures, uint32_t refreshHz, const Conditions& conditions)
{
    if (pictures != pictures_)
    {
        if (!streaming_)
        {
            streaming_ = true;
            streamStart_ = now;
            windowStart_ = now;
            windowPictures_ = pictures;
            lowWindows_ = 0;
        }
        pictures_ = pictures;
        lastPicture_ = now;
    }
    else if (streaming_ && now - lastPicture_ >= limits_.silence)
    {
        streaming_ = false;
    }

    if (conditions.heat >= Conditions::Heat::Serious)
    {
        hot_ = true;
        coolerSince_.reset();
    }
    else if (hot_)
    {
        if (!coolerSince_)
        {
            coolerSince_ = now;
        }
        hot_ = now - *coolerSince_ < limits_.coolFor;
    }

    if (streaming_ && now - windowStart_ >= limits_.rateWindow)
    {
        const double seconds = std::chrono::duration<double>(now - windowStart_).count();
        const bool good = (pictures_ - windowPictures_) / seconds >= limits_.lowShare * refreshHz;
        lastWindowGood_ = good;
        windowStart_ = now;
        windowPictures_ = pictures_;
        if (!running_ || good || now - streamStart_ < limits_.grace)
        {
            lowWindows_ = 0;
        }
        else if (++lowWindows_ >= limits_.lowWindows)
        {
            Pause(now);
        }
    }
    if (chipFull_ && now >= pauseEnd_ && lastWindowGood_)
    {
        chipFull_ = false;
    }

    const Rest rest = commandFailed_             ? Rest::CommandFailed
                      : !streaming_              ? Rest::NoPictures
                      : hot_                     ? Rest::Heat
                      : conditions.onBattery     ? Rest::Battery
                      : conditions.lowPowerMode  ? Rest::LowPowerMode
                      : chipFull_                ? Rest::ChipFull
                                                 : Rest::None;
    if (rest == Rest::None && !running_)
    {
        runningSince_ = now;
        lowWindows_ = 0;
    }
    running_ = rest == Rest::None;
    return rest;
}

bool Worker::Start(std::unique_ptr<Chip> chip, ReadConditions readConditions, const Limits& limits)
{
    std::lock_guard<std::mutex> lifecycle(lifecycle_);
    std::lock_guard<std::mutex> lock(mutex_);
    if (thread_.joinable() || chip == nullptr || !readConditions)
    {
        return false;
    }
    stopRequested_ = false;
    chip_ = std::move(chip);
    readConditions_ = std::move(readConditions);
    limits_ = limits;
    allBack_ = true;
    pictures_.store(0, std::memory_order_relaxed);
    starts_.store(0, std::memory_order_relaxed);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&Worker::Loop, this);
    return true;
}

bool Worker::Stop()
{
    std::lock_guard<std::mutex> lifecycle(lifecycle_);
    std::thread thread;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopRequested_ = true;
        thread = std::move(thread_);
    }
    wake_.notify_all();
    if (!thread.joinable())
    {
        return true;
    }
    thread.join();
    running_.store(false, std::memory_order_release);
    if (!allBack_)
    {
        (void)chip_.release(); // on purpose: the commands still in the chip may need it
        return false;
    }
    chip_.reset();
    return true;
}

void Worker::LogShare(const char* what, std::chrono::duration<double> time)
{
    const Chip::Totals totals = chip_->TakeTotals();
    const double seconds = std::max(time.count(), 1e-9);
    spdlog::info("GpuSteady: {} share={:.1f}% commands={} mean={:.3f}ms over={:.1f}s", what,
                 100.0 * totals.coveredSeconds / seconds, totals.commands,
                 totals.commands > 0 ? 1000.0 * totals.commandSeconds / static_cast<double>(totals.commands) : 0.0,
                 time.count());
}

void Worker::Loop()
{
#if defined(__APPLE__)
    pthread_setname_np("oxrsys.gpusteady");
    // Not the class of the application's thread that starts the stream (user-interactive).
    pthread_set_qos_class_self_np(QOS_CLASS_DEFAULT, 0);
#endif
    Policy policy(limits_);
    Conditions conditions;
    Clock::time_point nextConditions{};
    Clock::time_point lineStart{};
    bool prepared = false;
    Rest rest = Rest::NoPictures;

    while (true)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopRequested_)
            {
                break;
            }
        }
        const Clock::time_point now = Clock::now();
        const uint64_t pictures = pictures_.load(std::memory_order_relaxed);
        if (pictures > 0 && now >= nextConditions)
        {
            conditions = readConditions_();
            nextConditions = now + limits_.conditionsEvery;
        }
        const Rest next = policy.Step(now, pictures, refreshHz_.load(std::memory_order_relaxed), conditions);

        if (next == Rest::None && !prepared)
        {
            std::string error;
            if (!chip_->Prepare(error))
            {
                spdlog::warn("GpuSteady: not possible on this Mac ({}); the clock is not kept steady", error);
                break;
            }
            prepared = true;
            continue; // that took some time: look again
        }
        if (next != rest)
        {
            if (next == Rest::None)
            {
                spdlog::info("GpuSteady: start (keep_gpu_steady)");
                chip_->TakeTotals();
                lineStart = now;
                starts_.fetch_add(1, std::memory_order_release);
                filling_.store(true, std::memory_order_release);
            }
            else if (rest == Rest::None)
            {
                chip_->Drain(limits_.commandTimeout);
                LogShare((std::string("stop, ") + Describe(next) + ";").c_str(), Clock::now() - lineStart);
                filling_.store(false, std::memory_order_release);
            }
            else if (next != Rest::NoPictures)
            {
                spdlog::info("GpuSteady: rests, {}", Describe(next));
            }
            rest = next;
        }
        if (rest != Rest::None)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait_for(lock, limits_.restPoll, [this] { return stopRequested_; });
            continue;
        }
        if (now - lineStart >= limits_.logEvery)
        {
            LogShare("running", now - lineStart);
            lineStart = now;
        }
        switch (chip_->Submit(limits_.commandTimeout))
        {
            case Chip::Result::Submitted:
                break;
            case Chip::Result::Late:
                policy.OnCommandLate(Clock::now());
                break;
            case Chip::Result::Failed:
                policy.OnCommandFailed();
                break;
        }
    }

    // Also when it rested last: a rest on a full chip may have left a command behind.
    allBack_ = !prepared || chip_->Drain(limits_.endTimeout);
    if (!allBack_)
    {
        spdlog::warn("GpuSteady: the last commands have not come back from the graphics chip within {} ms; they are "
                     "left to it", limits_.endTimeout.count());
    }
    if (rest == Rest::None)
    {
        LogShare((std::string("stop, ") + Describe(Rest::StreamEnded) + ";").c_str(), Clock::now() - lineStart);
        filling_.store(false, std::memory_order_release);
    }
}

} // namespace oxrsys::gpu_steady
