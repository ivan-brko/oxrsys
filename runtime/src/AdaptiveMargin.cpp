// SPDX-License-Identifier: MPL-2.0
#include "AdaptiveMargin.h"

#include <algorithm>

namespace oxrsys::phase_lock
{

const char* MissKindName(MissKind kind)
{
    switch (kind)
    {
    case MissKind::Fixable:
        return "fixable";
    case MissKind::Unknown:
        return "unknown";
    case MissKind::Unfixable:
        return "unfixable";
    case MissKind::Keyframe:
        return "keyframe";
    }
    return "?";
}

MissKind ClassifyMiss(const MarginSettings& settings, bool keyframe, bool excessKnown, int64_t excessNs)
{
    if (keyframe && !settings.countKeyframes)
    {
        return MissKind::Keyframe;
    }
    if (!excessKnown)
    {
        return MissKind::Unknown;
    }
    return settings.fixableExcessNs > 0 && excessNs > settings.fixableExcessNs ? MissKind::Unfixable
                                                                                : MissKind::Fixable;
}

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
    s.fixableExcessNs = std::clamp<int64_t>(s.fixableExcessNs, 0, 20'000'000);
    s.trialNs = std::clamp<int64_t>(s.trialNs, 0, 60'000'000'000);
    s.keepRatio = std::clamp(s.keepRatio, 0.0, 1.0);
    s.revertBlockNs = std::clamp<int64_t>(s.revertBlockNs, 0, 600'000'000'000);
    s.maxRevertBlockNs = std::clamp<int64_t>(s.maxRevertBlockNs, s.revertBlockNs, 3'600'000'000'000);
    return s;
}

MarginController::MarginController(const MarginSettings& settings, int64_t startNs)
    : settings_(Sanitized(settings)), wantedNs_(std::clamp(startNs, settings_.minNs, settings_.maxNs)),
      revertBlockNs_(settings_.revertBlockNs)
{
}

void MarginController::OnMiss(int64_t frameStampNs, MissKind kind)
{
    ++totals_.misses;
    if (kind == MissKind::Unfixable || kind == MissKind::Keyframe)
    {
        ++(kind == MissKind::Unfixable ? totals_.unfixable : totals_.keyframes);
        return; // no margin would have helped
    }
    if (!armed_ || frameStampNs < armedFromNs_)
    {
        return; // taken with a smaller margin than the one wanted now
    }
    ++totals_.counted;
    totals_.unknown += kind == MissKind::Unknown ? 1 : 0;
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
    const int64_t keepFromNs =
        nowNs - std::max({settings_.upWindowNs, settings_.downEveryNs, settings_.trialNs + settings_.upWindowNs});
    while (missCount_ > 0 && misses_[missFirst_] < keepFromNs)
    {
        missFirst_ = (missFirst_ + 1) % kMisses;
        --missCount_;
    }
}

uint32_t MarginController::CountBetween(int64_t fromNs, int64_t toNs) const
{
    uint32_t count = 0;
    for (size_t i = 0; i < missCount_; ++i)
    {
        const int64_t stamp = misses_[(missFirst_ + i) % kMisses];
        count += stamp >= fromNs && stamp < toNs ? 1 : 0;
    }
    return count;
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

    // The trial of the last chain of raises, once the grid has held its margin for trial (and the reports of that
    // time are in: another upWindow).
    if (trial_ == Trial::Testing && armed_ && nowNs >= armedFromNs_ + settings_.trialNs + settings_.upWindowNs)
    {
        // Probe: back to where the chain began, and compare. (Against the misses before the chain instead, the burst
        // that began it biases the test, and an episode that began with it has too few before it.)
        chainAfter_ = CountBetween(armedFromNs_, armedFromNs_ + settings_.trialNs);
        trial_ = Trial::Probing;
        chainTopNs_ = wantedNs_;
        wantedNs_ = std::max(wantedNs_ - settings_.upStepNs, chainStartMarginNs_);
        armed_ = false; // the probe counts from where the grid is back
        lastDownNs_ = nowNs;
        return wantedNs_;
    }
    if (trial_ == Trial::Probing && armed_)
    {
        // The chain paid if a step down, within as long a time, the misses come at least 1 / keepRatio times as often
        // as at its top (and upMisses of them). A fixed number to reach, so stopping as soon as it is reached does not
        // bias the test; a probe of an episode the chain cures ends after a few misses.
        const int64_t elapsedNs = std::max<int64_t>(nowNs - settings_.upWindowNs - armedFromNs_, 0);
        const uint32_t probe = CountBetween(armedFromNs_, armedFromNs_ + settings_.trialNs);
        if (probe >= settings_.upMisses &&
            static_cast<double>(probe) * settings_.keepRatio >= static_cast<double>(chainAfter_))
        {
            trial_ = Trial::None;
            ++totals_.kept;
            revertBlockNs_ = settings_.revertBlockNs;
            floorNs_ = wantedNs_;
            floorUntilNs_ = nowNs + settings_.floorHoldNs;
            wantedNs_ = chainTopNs_;
            armed_ = false;
            missCount_ = 0;
            lastRaiseNs_ = nowNs;
            return wantedNs_;
        }
        if (elapsedNs >= settings_.trialNs)
        {
            // As many misses a step lower as at the top: that step was not the margin's matter, and it is undone. The
            // steps below it may still cover an episode (a background miss can extend a chain past what an episode
            // needs): probe the next one down against this one, until a step pays (kept here) or the chain's start.
            ++totals_.reverts;
            if (wantedNs_ > chainStartMarginNs_)
            {
                chainTopNs_ = wantedNs_;
                chainAfter_ = probe;
                wantedNs_ = std::max(wantedNs_ - settings_.upStepNs, chainStartMarginNs_);
                armed_ = false;
                lastDownNs_ = nowNs;
                return wantedNs_;
            }
            // Back at the chain's start: no raise above it for a while. Raises up to it stay allowed, so a step down
            // below a need comes back at once.
            trial_ = Trial::None;
            floorNs_ = -1;
            raiseCapNs_ = wantedNs_;
            raiseBlockedUntilNs_ = nowNs + revertBlockNs_;
            revertBlockNs_ = std::min(revertBlockNs_ * 2, settings_.maxRevertBlockNs);
            lastDownNs_ = nowNs;
        }
        return wantedNs_;
    }
    if (trial_ == Trial::Probing)
    {
        return wantedNs_; // on the way back
    }

    if (armed_ && CountSince(nowNs - settings_.upWindowNs) >= settings_.upMisses)
    {
        if (nowNs < raiseBlockedUntilNs_ && wantedNs_ >= raiseCapNs_ &&
            CountSince(nowNs - 2 * settings_.upWindowNs) >= 4 * settings_.upMisses)
        {
            // Misses at twice the rate that raises, held for two windows: an episode, not the background the block is
            // for (random misses come in bursts of a few, not of 16 in a second). Lift it.
            raiseBlockedUntilNs_ = 0;
            ++totals_.lifted;
        }
        const bool blocked = nowNs < raiseBlockedUntilNs_ && wantedNs_ >= raiseCapNs_;
        if (blocked)
        {
            // Blocked after a chain that did not pay: the steps down go on (these misses are not the margin's).
            if (lastBlockedNs_ == 0 || nowNs - lastBlockedNs_ >= settings_.upWindowNs)
            {
                lastBlockedNs_ = nowNs;
                ++totals_.blocked;
            }
        }
        else if (wantedNs_ < settings_.maxNs)
        {
            totals_.chains += trial_ == Trial::None ? 1 : 0;
            if (settings_.trialNs > 0 && trial_ == Trial::None)
            {
                // A new chain: what it is judged against.
                trial_ = Trial::Testing;
                chainStartMarginNs_ = wantedNs_;
            }
            floorNs_ = wantedNs_;
            floorUntilNs_ = nowNs + settings_.floorHoldNs;
            wantedNs_ = std::min(wantedNs_ + settings_.upStepNs, settings_.maxNs);
            if (nowNs < raiseBlockedUntilNs_)
            {
                wantedNs_ = std::min(wantedNs_, raiseCapNs_); // up to the probed margin while blocked
            }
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

    if (trial_ == Trial::None && wantedNs_ > settings_.minNs && settings_.downStepNs > 0 &&
        nowNs - lastDownNs_ >= settings_.downEveryNs &&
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
