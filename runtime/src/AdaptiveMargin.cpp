// SPDX-License-Identifier: MPL-2.0
#include "AdaptiveMargin.h"

#include <algorithm>

namespace oxrsys::phase_lock
{

MarginSettings Sanitized(MarginSettings s)
{
    s.minNs = std::clamp<int64_t>(s.minNs, 0, MarginSettings::kMaxMarginNs);
    s.maxNs = std::clamp<int64_t>(s.maxNs, s.minNs, MarginSettings::kMaxMarginNs);
    s.upStepNs = std::clamp<int64_t>(s.upStepNs, 1'000, MarginSettings::kMaxMarginNs);
    s.upMisses = std::max<uint32_t>(s.upMisses, 1);
    s.upWindowNs = std::clamp<int64_t>(s.upWindowNs, 10'000'000, 10'000'000'000);
    s.downStepNs = std::clamp<int64_t>(s.downStepNs, 0, MarginSettings::kMaxMarginNs);
    s.downEveryNs = std::clamp<int64_t>(s.downEveryNs, 10'000'000, 60'000'000'000);
    s.quietNs = std::clamp<int64_t>(s.quietNs, 0, 600'000'000'000);
    s.floorHoldNs = std::clamp<int64_t>(s.floorHoldNs, 0, 600'000'000'000);
    s.slewNs = std::clamp<int64_t>(s.slewNs, 1'000, MarginSettings::kMaxMarginNs);
    return s;
}

MarginController::MarginController(const MarginSettings& settings, int64_t startNs)
    : settings_(Sanitized(settings)), wantedNs_(std::clamp(startNs, settings_.minNs, settings_.maxNs))
{
}

void MarginController::OnMiss(int64_t frameStampNs)
{
    ++totals_.misses;
    if (!armed_ || frameStampNs < armedFromNs_)
    {
        return; // taken with a smaller margin than the one wanted now
    }
    ++totals_.counted;
    if (missCount_ == kMisses)
    {
        missFirst_ = (missFirst_ + 1) % kMisses;
        --missCount_;
    }
    misses_[(missFirst_ + missCount_) % kMisses] = frameStampNs;
    ++missCount_;
}

void MarginController::Prune(int64_t nowNs)
{
    const int64_t keepFromNs = nowNs - std::max(settings_.upWindowNs, settings_.downEveryNs);
    while (missCount_ > 0 && misses_[missFirst_] < keepFromNs)
    {
        missFirst_ = (missFirst_ + 1) % kMisses;
        --missCount_;
    }
}

uint32_t MarginController::CountSince(int64_t sinceNs) const
{
    uint32_t count = 0;
    for (size_t i = 0; i < missCount_; ++i)
    {
        count += misses_[(missFirst_ + i) % kMisses] >= sinceNs ? 1 : 0;
    }
    return count;
}

int64_t MarginController::Update(int64_t nowNs, int64_t appliedNs)
{
    if (!started_)
    {
        started_ = true;
        lastDownNs_ = nowNs; // the first step down a downEvery after the start at the earliest
    }
    if (!armed_ && appliedNs == wantedNs_)
    {
        // The grid aims at the raised margin from this frame on: misses count again from frames stamped now.
        armed_ = true;
        armedFromNs_ = nowNs;
    }
    Prune(nowNs);

    if (armed_ && CountSince(nowNs - settings_.upWindowNs) >= settings_.upMisses)
    {
        if (wantedNs_ < settings_.maxNs)
        {
            floorNs_ = wantedNs_;
            floorUntilNs_ = nowNs + settings_.floorHoldNs;
            wantedNs_ = std::min(wantedNs_ + settings_.upStepNs, settings_.maxNs);
            armed_ = false;
            missCount_ = 0;
            lastRaiseNs_ = nowNs;
            ++totals_.ups;
        }
        else if (lastRaiseNs_ == 0 || nowNs - lastRaiseNs_ >= settings_.upWindowNs)
        {
            // At the max: nothing more to give. It counts as a raise for the quiet time (no step down meanwhile).
            lastRaiseNs_ = nowNs;
            ++totals_.saturated;
        }
        return wantedNs_;
    }

    if (wantedNs_ > settings_.minNs && settings_.downStepNs > 0 && nowNs - lastDownNs_ >= settings_.downEveryNs &&
        (lastRaiseNs_ == 0 || nowNs - lastRaiseNs_ >= settings_.quietNs) &&
        CountSince(nowNs - settings_.downEveryNs) <= settings_.downMaxMisses)
    {
        lastDownNs_ = nowNs;
        const int64_t nextNs = std::max(wantedNs_ - settings_.downStepNs, settings_.minNs);
        if (floorNs_ >= 0 && nowNs < floorUntilNs_ && nextNs <= floorNs_)
        {
            ++totals_.floorHolds; // not back to the margin that failed, yet
        }
        else
        {
            wantedNs_ = nextNs;
            ++totals_.downs;
        }
    }
    return wantedNs_;
}

} // namespace oxrsys::phase_lock
