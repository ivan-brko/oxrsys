// SPDX-License-Identifier: MPL-2.0
// See PhaseLock.h.

#include "PhaseLock.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace oxrsys::phase_lock
{

namespace
{

constexpr int64_t kMinPeriodNs = 2'000'000;   // 500 Hz
constexpr int64_t kMaxPeriodNs = 100'000'000; // 10 Hz
constexpr int64_t kMaxDecodedBeforeWakeNs = 1'000'000'000;
constexpr size_t kMaxPending = 512;

double Ms(int64_t ns) { return static_cast<double>(ns) / 1.0e6; }

} // namespace

const char* StateName(State state)
{
    switch (state)
    {
    case State::NoData: return "no_data";
    case State::Holding: return "holding";
    case State::Acquiring: return "acquiring";
    case State::Locked: return "locked";
    case State::PeriodMismatch: return "period_mismatch";
    }
    return "unknown";
}

int64_t Wrap(int64_t x, int64_t period)
{
    if (period <= 0)
    {
        return x;
    }
    int64_t r = (x + period / 2) % period;
    if (r < 0)
    {
        r += period;
    }
    return r - period / 2;
}

Controller::Controller(Settings settings) : settings_(settings)
{
    settings_.window = std::max<size_t>(settings_.window, 1);
    settings_.minReports = std::clamp<size_t>(settings_.minReports, 1, settings_.window);
    settings_.repeatWindow = std::max<size_t>(settings_.repeatWindow, 1);
    settings_.maxStepNs = std::max<int64_t>(settings_.maxStepNs, 0);
    settings_.minTargetNs = std::min(settings_.minTargetNs, settings_.maxTargetNs);
    targetNs_ = std::clamp(settings_.targetNs, settings_.minTargetNs, settings_.maxTargetNs);
    phases_.reserve(settings_.window);
    repeats_.assign(settings_.repeatWindow, 0);
    pending_.reserve(64);
    draining_.reserve(64);
}

void Controller::Push(const Report& report)
{
    std::lock_guard<std::mutex> lock(pendingMutex_);
    if (report.presentationTimeNs <= 0 || report.displayPeriodNs < kMinPeriodNs ||
        report.displayPeriodNs > kMaxPeriodNs ||
        std::llabs(report.decodedBeforeWakeNs) > kMaxDecodedBeforeWakeNs || report.refreshes == 0)
    {
        ++pendingInvalid_;
        return;
    }
    if (pending_.size() >= kMaxPending)
    {
        ++pendingInvalid_; // the pacing thread is not running: these would be stale anyway
        return;
    }
    pending_.push_back(report);
}

bool Controller::OffsetAt(int64_t timeNs, int64_t* offsetNs) const
{
    // The newest frame that began before the picture was submitted.
    for (size_t i = 0; i < historyCount_; ++i)
    {
        const HistoryEntry& entry = history_[(historyNext_ + kHistory - 1 - i) % kHistory];
        if (entry.frameNs <= timeNs)
        {
            *offsetNs = entry.offsetNs;
            return true;
        }
    }
    return false;
}

void Controller::Use(const Report& report, int64_t nowNs, int64_t periodNs)
{
    ++stats_.reports;
    const double difference = std::fabs(static_cast<double>(report.displayPeriodNs - periodNs));
    if (difference > settings_.periodTolerance * static_cast<double>(periodNs))
    {
        ++stats_.periodMismatches;
        lastMismatchNs_ = nowNs;
        return;
    }
    int64_t offsetNs = 0;
    if (report.presentationTimeNs > nowNs || !OffsetAt(report.presentationTimeNs, &offsetNs))
    {
        ++stats_.unmatched;
        return;
    }
    ++stats_.used;

    const Phase phase = {report.decodedBeforeWakeNs + offsetNs, nowNs};
    if (phases_.size() < settings_.window)
    {
        phases_.push_back(phase);
    }
    else
    {
        phases_[phaseNext_] = phase;
    }
    phaseNext_ = (phaseNext_ + 1) % settings_.window;
    newestArrivalNs_ = nowNs;

    // Late: decoded after the wake-up it was aimed at, so it was shown one refresh later than planned.
    const bool late = targetNs_ + Wrap(report.decodedBeforeWakeNs - targetNs_, periodNs) < 0;
    stats_.lateReports += late ? 1 : 0;
    // Repeated refreshes: a late picture is usually overtaken by the next one and never reported, so only the
    // headset's count of refreshes without a new picture shows the misses.
    const bool freeze = report.refreshes > settings_.freezeRefreshes;
    if (!freeze)
    {
        stats_.refreshes += report.refreshes;
        stats_.repeatedRefreshes += report.refreshes - 1;
    }
    repeats_[repeatNext_] = freeze ? 0 : report.refreshes;
    repeatNext_ = (repeatNext_ + 1) % settings_.repeatWindow;
    repeatCount_ = std::min(repeatCount_ + 1, settings_.repeatWindow);
}

void Controller::AdaptTarget(int64_t nowNs)
{
    if (repeatCount_ < settings_.repeatWindow || nowNs - lastAdaptNs_ < settings_.adaptEveryNs)
    {
        return;
    }
    uint64_t refreshes = 0, repeated = 0;
    for (uint32_t r : repeats_)
    {
        refreshes += r;
        repeated += r > 0 ? r - 1 : 0;
    }
    if (refreshes == 0)
    {
        return;
    }
    const double share = static_cast<double>(repeated) / static_cast<double>(refreshes);
    int64_t target = targetNs_;
    if (share > settings_.raiseRepeatShare)
    {
        target = std::min(targetNs_ + settings_.targetStepNs, settings_.maxTargetNs);
    }
    else if (share < settings_.lowerRepeatShare)
    {
        target = std::max(targetNs_ - settings_.targetStepNs, settings_.minTargetNs);
    }
    if (target != targetNs_)
    {
        targetNs_ = target;
        lastAdaptNs_ = nowNs;
        // Repeats are judged with the new target from here on.
        repeatCount_ = 0;
        std::fill(repeats_.begin(), repeats_.end(), 0);
    }
}

int64_t Controller::OnFrame(int64_t frameNs, int64_t periodNs)
{
    ++stats_.frames;
    history_[historyNext_] = {frameNs, offsetNs_};
    historyNext_ = (historyNext_ + 1) % kHistory;
    historyCount_ = std::min(historyCount_ + 1, kHistory);

    if (forgetReports_.exchange(false, std::memory_order_acq_rel))
    {
        phases_.clear();
        phaseNext_ = 0;
        newestArrivalNs_ = 0;
        repeatCount_ = 0;
        std::fill(repeats_.begin(), repeats_.end(), 0);
        lastMismatchNs_ = 0;
    }
    {
        std::lock_guard<std::mutex> lock(pendingMutex_);
        draining_.swap(pending_);
        stats_.invalid += pendingInvalid_;
        pendingInvalid_ = 0;
    }
    for (const Report& report : draining_)
    {
        Use(report, frameNs, periodNs);
    }
    draining_.clear();

    const bool mismatch = lastMismatchNs_ != 0 && lastMismatchNs_ >= newestArrivalNs_;
    if (newestArrivalNs_ == 0 || frameNs - newestArrivalNs_ > settings_.forgetNs)
    {
        phases_.clear();
        phaseNext_ = 0;
        newestArrivalNs_ = 0;
        state_ = mismatch ? State::PeriodMismatch : State::NoData;
        return 0;
    }
    if (mismatch)
    {
        state_ = State::PeriodMismatch;
        return 0;
    }
    if (phases_.size() < settings_.minReports || frameNs - newestArrivalNs_ > settings_.staleNs || periodNs <= 0)
    {
        state_ = State::Holding;
        return 0;
    }

    std::array<int64_t, 256> errors = {};
    const size_t count = std::min(phases_.size(), errors.size());
    for (size_t i = 0; i < count; ++i)
    {
        errors[i] = Wrap(phases_[i].valueNs - offsetNs_ - targetNs_, periodNs);
    }
    std::nth_element(errors.begin(), errors.begin() + count / 2, errors.begin() + count);
    const int64_t errorNs = errors[count / 2];

    const int64_t step = std::clamp<int64_t>(std::llround(settings_.gain * static_cast<double>(errorNs)),
                                             -settings_.maxStepNs, settings_.maxStepNs);
    offsetNs_ += step;
    state_ = std::llabs(errorNs) < settings_.lockedNs ? State::Locked : State::Acquiring;

    const double errorMs = Ms(errorNs);
    stats_.errorMinMs = statsErrorSeen_ ? std::min(stats_.errorMinMs, errorMs) : errorMs;
    stats_.errorMaxMs = statsErrorSeen_ ? std::max(stats_.errorMaxMs, errorMs) : errorMs;
    stats_.errorMs = errorMs;
    stats_.errorKnown = true;
    statsErrorSeen_ = true;
    stats_.movedMs += Ms(step);

    if (state_ == State::Locked)
    {
        AdaptTarget(frameNs);
    }
    return step;
}

void Controller::ResetGrid()
{
    historyCount_ = 0;
    historyNext_ = 0;
    offsetNs_ = 0;
    phases_.clear();
    phaseNext_ = 0;
    newestArrivalNs_ = 0;
    repeatCount_ = 0;
    std::fill(repeats_.begin(), repeats_.end(), 0);
    lastMismatchNs_ = 0;
    state_ = State::NoData;
}

Stats Controller::TakeStats()
{
    Stats out = stats_;
    out.state = state_;
    out.targetMs = Ms(targetNs_);
    out.offsetMs = Ms(offsetNs_);
    stats_ = {};
    statsErrorSeen_ = false;
    return out;
}

} // namespace oxrsys::phase_lock
