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
        case Rest::SwitchedOff:
            return "keep_gpu_steady is false in the settings file now";
        case Rest::NotNeeded:
            return "keep_gpu_steady is auto and the copies have not shown that the clock swings";
        case Rest::NoPictures:
            return "no pictures are being sent";
        case Rest::Heat:
            return "macOS reports serious heat";
        case Rest::Battery:
            return "the Mac runs on battery";
        case Rest::LowPowerMode:
            return "Low Power Mode is on";
        case Rest::ChipFull:
            return "fewer than 90 % of the refreshes were sent, or a command waited too long: the chip may be full";
        case Rest::HeatAgain:
            return "macOS reports serious heat for the second time, or critical heat; off for the rest of this session";
        case Rest::ChipFullAgain:
            return "the chip seemed full once too often; off for the rest of this session";
        case Rest::TimeOver:
            return "it ran for keep_gpu_steady_minutes; off until the application starts its next session";
        case Rest::WeakCharger:
            return "the battery loses charge although a charger is connected; off for the rest of this session (use a "
                   "stronger charger)";
        case Rest::CommandFailed:
            return "a command failed; off for the rest of this session";
        case Rest::StreamEnded:
            return "the stream ended";
    }
    return "unknown";
}

Conditions::Heat HeatFromThermalState(long state)
{
    return state <= 0   ? Conditions::Heat::Nominal
           : state == 1 ? Conditions::Heat::Fair
           : state == 2 ? Conditions::Heat::Serious
                        : Conditions::Heat::Critical;
}

void SetPower(Conditions& conditions, const PowerReading& reading)
{
    // "AC Power" also on a Mac without a battery. "UPS Power" counts as battery: then the mains are gone.
    conditions.onBattery = !reading.providing.empty() && reading.providing != "AC Power";
    conditions.hasBattery = reading.battery && reading.max > 0;
    conditions.chargePercent = conditions.hasBattery ? std::clamp(100 * reading.current / reading.max, 0, 100) : 100;
    conditions.charging = conditions.hasBattery && reading.charging;
}

double SwingRule::Ratio(const CopySecond& second)
{
    return second.averageMs > 0.0 ? second.p95Ms / second.averageMs : 0.0;
}

bool SwingRule::Swings(const CopySecond& second)
{
    return second.pictures >= kFewest && Ratio(second) > kRatio;
}

bool SwingRule::Step(const CopySecond& second)
{
    if (fired_)
    {
        return false;
    }
    if (!started_ || second.length > kLongest)
    {
        started_ = true;
        streamed_ = {};
        last_.clear();
        return false;
    }
    streamed_ += second.length;
    if (streamed_ < kStart)
    {
        return false;
    }
    last_.push_back(second);
    if (last_.size() > kOf)
    {
        last_.pop_front();
    }
    ++judged_;
    swung_ += Swings(second) ? 1 : 0;
    fired_ = std::count_if(last_.begin(), last_.end(), Swings) >= kNeeded;
    return fired_;
}

void SwitchOnReport::OnPicture(Clock::time_point now, double tookMs)
{
    if (done_)
    {
        return;
    }
    pictures_.push_back({now, tookMs});
    // One more than two seconds: the time from it to the next belongs to them.
    while (!switch_ && pictures_.size() > 1 && now - pictures_[1].at > kAround)
    {
        pictures_.pop_front();
    }
}

void SwitchOnReport::OnSwitch(Clock::time_point now)
{
    if (!switch_)
    {
        switch_ = now;
    }
}

std::optional<SwitchOnReport::Report> SwitchOnReport::Take(Clock::time_point now, bool ends)
{
    if (done_ || !switch_ || (!ends && now - *switch_ < kAround))
    {
        return std::nullopt;
    }
    done_ = true;
    Report report;
    for (size_t i = 0; i < pictures_.size(); ++i)
    {
        const Picture& picture = pictures_[i];
        const double gapMs =
            i == 0 ? 0.0 : std::chrono::duration<double, std::milli>(picture.at - pictures_[i - 1].at).count();
        Side& side = picture.at < *switch_ ? report.before : report.after;
        if (picture.at > *switch_ - kAround) // a gap that ended before does not count
        {
            side.longestGapMs = std::max(side.longestGapMs, gapMs);
        }
        if (picture.at >= *switch_ - kAround)
        {
            ++side.pictures;
            side.longestMs = std::max(side.longestMs, picture.tookMs);
        }
    }
    pictures_.clear();
    return report;
}

void Policy::Pause(Clock::time_point now)
{
    lowWindows_ = 0;
    if (++fullChips_ >= limits_.fullChipAtMost)
    {
        End(Rest::ChipFullAgain);
        return;
    }
    chipFull_ = true;
    pauseEnd_ = now + limits_.firstPause * (1 << (fullChips_ - 1));
    lastWindowGood_ = false; // a whole window without the filler has to be good first
    windowStart_ = now;
    windowPictures_ = pictures_;
}

void Policy::WatchCharge(Clock::time_point now, const Conditions& conditions)
{
    if (!conditions.hasBattery || conditions.onBattery)
    {
        highestCharge_ = 0; // what was lost on battery is no fault of the next charger
        chargeLowSince_.reset();
        return;
    }
    highestCharge_ = std::max(highestCharge_, conditions.chargePercent);
    if (conditions.charging || conditions.chargePercent >= limits_.chargeLow)
    {
        chargeLowSince_.reset();
    }
    else if (!chargeLowSince_)
    {
        chargeLowSince_ = now;
    }
    if (highestCharge_ - conditions.chargePercent >= limits_.chargeLost ||
        (chargeLowSince_ && now - *chargeLowSince_ >= limits_.chargeLowFor))
    {
        End(Rest::WeakCharger);
    }
}

Rest Policy::Step(Clock::time_point now, uint64_t pictures, uint32_t refreshHz, const Conditions& conditions)
{
    if (running_)
    {
        ran_ += std::min<Clock::duration>(now - lastStep_, limits_.silence); // not the hours in which the Mac slept
        if (ran_ >= limits_.runAtMost)
        {
            End(Rest::TimeOver);
        }
    }
    lastStep_ = now;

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
        // Heat that begins while the filler rests is not its doing.
        heats_ += running_ ? 1 : 0;
        if (heats_ >= limits_.heatAtMost || conditions.heat == Conditions::Heat::Critical)
        {
            End(Rest::HeatAgain);
        }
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
    WatchCharge(now, conditions);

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

    const Rest rest = ended_ != Rest::None       ? ended_
                      : conditions.switchedOff   ? Rest::SwitchedOff
                      : conditions.notNeeded     ? Rest::NotNeeded
                      : !streaming_              ? Rest::NoPictures
                      : hot_                     ? Rest::Heat
                      : conditions.onBattery     ? Rest::Battery
                      : conditions.lowPowerMode  ? Rest::LowPowerMode
                      : chipFull_                ? Rest::ChipFull
                                                 : Rest::None;
    if (rest == Rest::None && !running_)
    {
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
    SetWanted(true, limits.automatic);
    swung_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> automatic(autoMutex_);
        rule_ = {};
        switchOn_ = {};
    }
    resting_.store(Rest::NoPictures, std::memory_order_relaxed);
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

void Worker::OnSecond(const CopySecond& second)
{
    if (wanted_.load(std::memory_order_relaxed) != Wanted::Auto || Resting() == Rest::StreamEnded)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(autoMutex_);
    if (!rule_.Step(second))
    {
        return;
    }
    std::string seconds;
    for (const CopySecond& one : rule_.Last())
    {
        seconds += fmt::format("{}{:.2f} ({:.2f}/{:.2f} ms, {} pictures, {} repeated)", seconds.empty() ? "" : ", ",
                               SwingRule::Ratio(one), one.p95Ms, one.averageMs, one.pictures, one.repeats);
    }
    spdlog::info("GpuSteady: auto: the clock swings, the filler is wanted until the session ends; p95/average of the "
                 "copy in the last {} seconds: {}", rule_.Last().size(), seconds);
    swung_.store(true, std::memory_order_release);
}

void Worker::OnEncoded(double tookMs)
{
    if (wanted_.load(std::memory_order_relaxed) != Wanted::Auto || Resting() == Rest::StreamEnded)
    {
        return;
    }
    const Clock::time_point now = Clock::now();
    std::lock_guard<std::mutex> lock(autoMutex_);
    switchOn_.OnPicture(now, tookMs);
    LogSwitchOn(switchOn_.Take(now));
}

void Worker::LogSwitchOn(const std::optional<SwitchOnReport::Report>& report)
{
    if (report)
    {
        spdlog::info("GpuSteady: auto: switched on; longest picture {:.1f} ms, longest gap {:.1f} ms in the 2 s after "
                     "({} pictures); {:.1f} ms, {:.1f} ms in the 2 s before ({} pictures)",
                     report->after.longestMs, report->after.longestGapMs, report->after.pictures,
                     report->before.longestMs, report->before.longestGapMs, report->before.pictures);
    }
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
    Clock::time_point fillStart{};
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
        const Wanted wanted = wanted_.load(std::memory_order_relaxed);
        conditions.switchedOff = wanted == Wanted::No;
        conditions.notNeeded = wanted == Wanted::Auto && !Swung();
        const Rest next = policy.Step(now, pictures, refreshHz_.load(std::memory_order_relaxed), conditions);

        // With auto already at the start of the stream, so that nothing is compiled in the middle of it.
        if ((next == Rest::None || (next == Rest::NotNeeded && pictures > 0)) && !prepared)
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
            resting_.store(next, std::memory_order_release); // before filling_: who sees that one finds this
            if (next == Rest::None)
            {
                spdlog::info("GpuSteady: start (keep_gpu_steady)");
                chip_->TakeTotals();
                lineStart = fillStart = now;
                if (wanted == Wanted::Auto)
                {
                    std::lock_guard<std::mutex> lock(autoMutex_);
                    switchOn_.OnSwitch(now);
                }
                filling_.store(true, std::memory_order_release);
                starts_.fetch_add(1, std::memory_order_release); // after filling_: who sees it may wait for the rest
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
        if (wanted == Wanted::Auto && now - fillStart < limits_.rampFor)
        {
            const std::chrono::duration<double, std::micro> pause =
                limits_.rampPause * (1.0 - std::chrono::duration<double>(now - fillStart) / limits_.rampFor);
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait_for(lock, pause, [this] { return stopRequested_; });
        }
    }

    resting_.store(Rest::StreamEnded, std::memory_order_release);
    if (wanted_.load(std::memory_order_relaxed) == Wanted::Auto && prepared)
    {
        std::lock_guard<std::mutex> lock(autoMutex_);
        LogSwitchOn(switchOn_.Take(Clock::now(), true));
        if (!rule_.Fired())
        {
            spdlog::info("GpuSteady: auto: the filler was never wanted; {} seconds judged, {} of them above {:.2f}",
                         rule_.Judged(), rule_.Swung(), SwingRule::kRatio);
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
