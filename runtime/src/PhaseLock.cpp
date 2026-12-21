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
constexpr int64_t kMaxWakeLeadNs = 200'000'000;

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
    case State::GaveUp: return "gave_up";
    }
    return "unknown";
}

const char* GiveUpReasonName(GiveUpReason reason)
{
    switch (reason)
    {
    case GiveUpReason::None: return "-";
    case GiveUpReason::NoLock: return "no_lock";
    case GiveUpReason::Slide: return "slide";
    case GiveUpReason::Budget: return "budget";
    case GiveUpReason::Repeats: return "repeats";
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
    if (settings_.targetFixed)
    {
        // No room to adapt: a raise (also the two-step one and its trial) needs targetNs_ < max, a lower ends at min,
        // and a repeats give-up resets the target to this same value.
        settings_.minTargetNs = settings_.maxTargetNs = targetNs_;
    }
    settings_.targetExtraNs = std::clamp<int64_t>(settings_.targetExtraNs, 0, Settings::maxTargetExtraNs);
    extraNs_ = settings_.targetExtraNs;
    if (settings_.margin.enabled)
    {
        settings_.margin = Sanitized(settings_.margin);
        settings_.margin.slewNs = std::min(settings_.margin.slewNs, std::max<int64_t>(settings_.maxStepNs, 1));
        extraNs_ = std::clamp(settings_.targetExtraNs, settings_.margin.minNs, settings_.margin.maxNs);
        margin_ = MarginController(settings_.margin, extraNs_);
        workScratch_.reserve(kSent);
    }
    marginStartNs_ = extraNs_;
    phases_.reserve(settings_.window);
    leads_.reserve(settings_.window);
    repeats_.assign(settings_.repeatWindow, 0);
    skipped_.assign(settings_.repeatWindow, 0);
    margins_.assign(settings_.repeatWindow, 0);
    pending_.reserve(64);
    draining_.reserve(64);
    settings_.retryAfterNs = std::max<int64_t>(settings_.retryAfterNs, 0);
    settings_.maxRetryAfterNs = std::max(settings_.maxRetryAfterNs, settings_.retryAfterNs);
    retryWaitNs_ = settings_.retryAfterNs;
}

void Controller::ResetGuard()
{
    worseSinceNs_ = 0;
    raiseOnTrial_ = false;
    raiseBlockedUntilNs_ = 0;
    raiseRetried_ = false;
    anchorNs_ = 0;
    anchorOffsetNs_ = 0;
    unlockedSinceValid_ = false;
    unlockedAtNs_ = 0;
    lockedSinceNs_ = 0;
    slowCheckNs_ = 0;
    locked_ = false;
    holdPending_ = true;
    holdActive_ = false;
    holdEndedNs_ = 0;
    ForgetLeads(false);
    explainedNs_ = 0;
    explainedAnchorNs_ = 0;
    alignPending_ = false;
    alignChangedNs_ = 0;
}

void Controller::ForgetLeads(bool carry)
{
    // A new connection or a retry: the leads count anew, but what they explained so far stays (carry), so that the
    // adjusted offsets the guard compares go on without a jump. A seeded grid starts from nothing.
    if (!carry)
    {
        explainedNs_ = 0;
    }
    leadOriginValid_ = false;
    leads_.clear();
    leadNext_ = 0;
    leadKnown_ = false;
    leadStableValid_ = false;
}

void Controller::UpdateLead(int64_t periodNs)
{
    if (leads_.size() < settings_.minReports)
    {
        leadKnown_ = false;
        return;
    }
    std::array<int64_t, 256> sorted = {};
    const size_t count = std::min(leads_.size(), sorted.size());
    std::copy(leads_.begin(), leads_.begin() + static_cast<std::ptrdiff_t>(count), sorted.begin());
    std::nth_element(sorted.begin(), sorted.begin() + count / 2, sorted.begin() + count);
    leadMedianNs_ = sorted[count / 2];
    leadKnown_ = true;
    if (!leadOriginValid_)
    {
        // The first median of the connection (or retry), of at least minReports leads: nothing explained yet.
        leadOriginValid_ = true;
        leadPreviousNs_ = leadMedianNs_;
    }
    // The wake came this much later than at the previous frame (a smaller lead): the grid has to move as much later.
    // Taken modulo the period, frame by frame (review SF3): a lead that changes by a whole period (the runtime aims at
    // another refresh) leaves the wake's phase where it was, and a jump of more than half a period is followed the
    // short way by the lock, as the error is wrapped; a slow ramp adds up across frames as it is followed.
    const int64_t limitNs = static_cast<int64_t>(settings_.leadDiscountPeriods * static_cast<double>(periodNs));
    explainedNs_ = std::clamp(explainedNs_ + Wrap(leadPreviousNs_ - leadMedianNs_, periodNs),
                              explainedAnchorNs_ - limitNs, explainedAnchorNs_ + limitNs);
    leadPreviousNs_ = leadMedianNs_;
}

void Controller::AlignExplained(int64_t frameNs, int64_t periodNs)
{
    // The leads say how much later the headset wakes only modulo the period, and the lock follows a change either
    // way: the short way after a fast step (its errors are wrapped), the long way along a slow ramp. The explained move
    // sums the lead's changes frame by frame, so a step that the 31-lead median passes in a few frames counts the long
    // way while the lock went the short way (review of 0984fd7, F1: a real wake step of 0.75 P gave up, no_lock). So
    // after the explained move changed by more than leadChange, it is shifted by whole periods to match the grid's own
    // move since before the change: the adjusted offset (offset - explained) stays within half a period of where it was.
    // A shift is taken when it leaves at most half a period + leadChange explained since the reference (a step near half
    // a period may be followed either way), or (v3f) when the grid's own move since the reference matches the explained
    // move after the shift to within alignMatch: the lock may go the other way round, farther than that (run bb30 of 18
    // December at 120 Hz: the headset woke 2.5 ms earlier, the grid went 5.9 ms later, a shift of 5.9 ms was refused,
    // and no_lock gave up at the end of the lead hold). Either way the clamp around the anchor stays, so a peer gains at
    // most one period by the leads, and the budget holds.
    if (!leadKnown_ || anchorNs_ == 0)
    {
        return; // before the grid's first anchor (the start-up hold) there is nothing to align to
    }
    if (!alignPending_)
    {
        // The reference is where things were alignLookback ago: before the change, which the 31-lead median shows
        // within a few frames (a reference that followed frame by frame would follow the change itself).
        const HistoryEntry* then = HistoryAt(frameNs - settings_.alignLookbackNs);
        if (then == nullptr || std::llabs(explainedNs_ - then->explainedNs) <= settings_.leadChangeNs)
        {
            return;
        }
        alignPending_ = true;
        alignLockedSinceNs_ = 0;
        alignChangedNs_ = frameNs;
        alignRefAdjustedNs_ = then->offsetNs - then->explainedNs;
        alignRefExplainedNs_ = then->explainedNs;
    }
    const int64_t adjustedNs = offsetNs_ - explainedNs_;
    const int64_t periods = std::llround(static_cast<double>(adjustedNs - alignRefAdjustedNs_) /
                                         static_cast<double>(periodNs));
    if (periods != 0)
    {
        const int64_t candidateNs = explainedNs_ + periods * periodNs;
        const int64_t limitNs = static_cast<int64_t>(settings_.leadDiscountPeriods * static_cast<double>(periodNs));
        const bool near = std::llabs(candidateNs - alignRefExplainedNs_) <= periodNs / 2 + settings_.leadChangeNs;
        // The grid's move less the explained move after the shift: the adjusted offset's move less the shift.
        const bool matches =
            std::llabs(adjustedNs - alignRefAdjustedNs_ - periods * periodNs) <= settings_.alignMatchNs;
        if (near || matches)
        {
            const int64_t shiftNs =
                std::clamp(candidateNs, explainedAnchorNs_ - limitNs, explainedAnchorNs_ + limitNs) - explainedNs_;
            explainedNs_ += shiftNs;
            // A hold's own references move with it: its phase rule and its no_lock judge the move as before the shift.
            holdFirstExplainedNs_ += shiftNs;
            holdLockedAdjustedNs_ -= shiftNs;
            ++stats_.leadAlignments;
            alignLockedSinceNs_ = 0;
        }
    }
    // Settled: locked for alignSettle since the change. The reference follows again.
    if (locked_)
    {
        alignLockedSinceNs_ = alignLockedSinceNs_ == 0 ? frameNs : alignLockedSinceNs_;
        if (frameNs - alignLockedSinceNs_ >= settings_.alignSettleNs)
        {
            alignPending_ = false;
        }
    }
    else
    {
        alignLockedSinceNs_ = 0;
    }
}

void Controller::StartHold(HoldKind kind, int64_t frameNs)
{
    holdActive_ = true;
    holdKind_ = kind;
    holdStartNs_ = frameNs;
    holdStartOffsetNs_ = offsetNs_;
    holdLockedOffsetNs_ = offsetNs_;
    holdLockedAdjustedNs_ = offsetNs_ - explainedNs_;
    holdPhaseValid_ = false;
}

bool Controller::TrackHold(int64_t frameNs, int64_t phaseNs, int64_t periodNs)
{
    if (!holdPhaseValid_)
    {
        holdPhaseValid_ = true;
        holdPhaseNs_ = phaseNs;
        holdFirstPhaseNs_ = phaseNs;
        holdFirstExplainedNs_ = explainedNs_;
        holdFlatSinceNs_ = frameNs;
        holdFlatMinNs_ = holdFlatMaxNs_ = phaseNs;
    }
    else
    {
        holdPhaseNs_ += Wrap(phaseNs - holdPhaseNs_, periodNs);
        holdFlatMinNs_ = std::min(holdFlatMinNs_, holdPhaseNs_);
        holdFlatMaxNs_ = std::max(holdFlatMaxNs_, holdPhaseNs_);
        if (holdFlatMaxNs_ - holdFlatMinNs_ > settings_.holdFlatBandNs)
        {
            holdFlatSinceNs_ = frameNs;
            holdFlatMinNs_ = holdFlatMaxNs_ = holdPhaseNs_;
        }
        // The headset's wake moved further than any start-up ramp: or the reports move with the grid (a stamp near the
        // target that looks locked while it slides). Reaching the target needs no move of this phase at all. What the
        // wake lead explains does not count.
        int64_t movedNs = holdPhaseNs_ - holdFirstPhaseNs_ - (explainedNs_ - holdFirstExplainedNs_);
        if (holdKind_ == HoldKind::Lead)
        {
            // v3f: in a hold for a lead change, one whole period of it is no move (see the end of the hold below).
            movedNs -= std::clamp<int64_t>(std::llround(static_cast<double>(movedNs) / static_cast<double>(periodNs)),
                                           -1, 1) *
                       periodNs;
        }
        if (std::llabs(movedNs) > settings_.holdAllowanceNs)
        {
            GiveUp(GiveUpReason::NoLock, frameNs);
            return true;
        }
    }
    if (frameNs - holdFlatSinceNs_ >= settings_.holdFlatNs || frameNs - holdStartNs_ >= settings_.holdMaxNs)
    {
        // The hold ends. After the start-up hold the guard starts from here: its budget and the no_lock reference where
        // the grid is now. A hold for a changed wake lead keeps both (review SF2): what the lead explains is already
        // taken off the offsets the guard compares, so the reference stays valid, and a peer that flips its lead
        // cannot renew it.
        holdActive_ = false;
        holdEndedNs_ = frameNs;
        if (holdKind_ == HoldKind::Start)
        {
            anchorNs_ = frameNs;
            anchorOffsetNs_ = offsetNs_ - explainedNs_;
            explainedAnchorNs_ = explainedNs_;
            unlockedSinceValid_ = true;
            unlockedSinceOffsetNs_ = offsetNs_ - explainedNs_;
            unlockedSinceRawNs_ = offsetNs_;
            noLockLockedNs_ = 0;
            noLockRefNs_ = frameNs;
        }
        else if (unlockedSinceValid_ && locked_)
        {
            // v3f: a lead hold renews no reference, but the lock may have gone round by a whole period in it that the
            // leads do not explain: the explained move is clamped to a period around the anchor, and after one event
            // that the lock followed the other way round it is there (runs 5308 and 1b14 of 18-19 December: the
            // headset woke 2-3 ms earlier for a few seconds about every minute, and the grid went a period later each
            // time). The no_lock reference then moves by that period, at most one per lead hold (at most one per
            // leadHoldGap), and only when the hold ends locked; what is left over is judged as before, and so is the
            // hold's phase rule (above). The budget's anchor does not move, so the bound is unchanged.
            const int64_t periods = std::llround(
                static_cast<double>(offsetNs_ - explainedNs_ - unlockedSinceOffsetNs_ - DriftNs(frameNs, periodNs)) /
                static_cast<double>(periodNs));
            unlockedSinceOffsetNs_ += std::clamp<int64_t>(periods, -1, 1) * periodNs;
        }
        lockedSinceNs_ = 0;
        slowCheckNs_ = 0;
        leadStableValid_ = leadKnown_;
        leadStableNs_ = leadMedianNs_;
    }
    return false;
}

void Controller::GiveUp(GiveUpReason reason, int64_t frameNs)
{
    ++giveUps_;
    ++stats_.gaveUp;
    lastGiveUp_ = reason;
    gaveUpUntilNs_ = std::max<int64_t>(frameNs + retryWaitNs_, 1);
    retryWaitNs_ = std::min(retryWaitNs_ * 2, settings_.maxRetryAfterNs);
    unlockedSinceValid_ = false;
    unlockedAtNs_ = 0; // a retry acquires at full pace
    lockedSinceNs_ = 0;
    slowCheckNs_ = 0;
    locked_ = false;
    holdActive_ = false; // a retry has no hold: that is once per seeded grid
    // The retry starts clean: no "worse" timer, no raise on trial or blocked from before.
    worseSinceNs_ = 0;
    raiseOnTrial_ = false;
    raiseBlockedUntilNs_ = 0;
    raiseRetried_ = false;
    state_ = State::GaveUp;
}

int64_t Controller::DriftNs(int64_t frameNs, int64_t periodNs) const
{
    // How far the headset's refresh moved against the Mac's grid since the no_lock reference, by the display period
    // the headset reports (its own clock; the clocks' rates differ by a few ppm). A longer period wakes it later each
    // refresh, and the lock moves the grid later with it. At most budgetPpm, so a peer gains nothing over the budget.
    if (displayPeriodNs_ <= 0.0 || periodNs <= 0 || noLockRefNs_ == 0)
    {
        return 0;
    }
    const double limit = settings_.budgetPpm * 1e-6;
    const double rate = std::clamp((displayPeriodNs_ - static_cast<double>(periodNs)) / static_cast<double>(periodNs),
                                   -limit, limit);
    return std::llround(rate * static_cast<double>(frameNs - noLockRefNs_));
}

bool Controller::Guard(int64_t frameNs, int64_t periodNs, int64_t nextOffsetNs, bool locked)
{
    if (holdActive_)
    {
        // Start-up hold: its own bound, and no_lock against the last frame that was locked at all (a wake ramp is
        // followed locked; a stamp far from the target never locks and gives up as it would without the hold).
        if (std::llabs(nextOffsetNs - holdStartOffsetNs_) > periodNs / 2 + settings_.holdAllowanceNs)
        {
            GiveUp(GiveUpReason::Budget, frameNs);
            return true;
        }
        // Both as is and less what the leads explain (review of 0984fd7): a wake ramp that the leads report moves the
        // offset with it, but the offset less the explained move only as far as the lock lags; while a fast step is
        // followed, the explained move runs ahead of the lock for a few frames, the plain offset does not. no_lock
        // only when both moved too far. Without leads the two are the same.
        if (locked)
        {
            holdLockedOffsetNs_ = nextOffsetNs;
            holdLockedAdjustedNs_ = nextOffsetNs - explainedNs_;
        }
        if (static_cast<double>(std::min(std::llabs(nextOffsetNs - holdLockedOffsetNs_),
                                         std::llabs(nextOffsetNs - explainedNs_ - holdLockedAdjustedNs_))) >
            settings_.noLockPeriods * static_cast<double>(periodNs))
        {
            GiveUp(GiveUpReason::NoLock, frameNs);
            return true;
        }
        if (holdKind_ == HoldKind::Start)
        {
            return false;
        }
        // A hold for a changed wake lead keeps the budget.
    }
    // From here on the guard compares offsets less what the headset's wake lead explains (0 without leads).
    const int64_t nextAdjustedNs = nextOffsetNs - explainedNs_;
    if (anchorNs_ == 0)
    {
        // The grid's first anchor, when its start-up hold did not end but gave up (GiveUp keeps the anchor, so a retry
        // never comes here once there is one): taken at the retry. What the leads may explain stays within one period
        // of its value here, for the rest of the grid.
        anchorNs_ = frameNs;
        anchorOffsetNs_ = offsetNs_ - explainedNs_;
        explainedAnchorNs_ = explainedNs_;
    }
    const double budget = settings_.budgetPeriods * static_cast<double>(periodNs) +
                          settings_.budgetPpm * 1e-6 * static_cast<double>(frameNs - anchorNs_);
    if (static_cast<double>(std::llabs(nextAdjustedNs - anchorOffsetNs_)) > budget)
    {
        GiveUp(GiveUpReason::Budget, frameNs);
        return true;
    }
    if (holdActive_)
    {
        return false;
    }
    // The reference of no_lock: where it was when the lock last held for fastSlideWindow. Short spells of "locked" do
    // not count (with the hysteresis of lockedNs/unlockedNs a held lock no longer flickers out of them).
    // no_lock and slide judge the smaller of two moves: of the offset less what the leads explain, and of the offset as
    // it is (review of 0984fd7). A change of the lead shows in the explained move a few frames before the lock starts to
    // follow it; meanwhile only the adjusted offset jumps, the grid does not. Where the grid itself did not move that
    // far, nothing is lost by not giving up; where it did, the adjusted move judges as before. Without leads the two are
    // the same. The budget (the bound) stays on the adjusted offset.
    if (!unlockedSinceValid_)
    {
        unlockedSinceValid_ = true;
        unlockedSinceOffsetNs_ = offsetNs_ - explainedNs_;
        unlockedSinceRawNs_ = offsetNs_;
        noLockLockedNs_ = 0;
        noLockRefNs_ = frameNs;
    }
    // The plain move counts only for alignTransient after a lead change: that is how long the explained move runs ahead.
    const bool transient =
        alignPending_ || (alignChangedNs_ != 0 && frameNs - alignChangedNs_ < settings_.alignTransientNs);
    auto judged = [transient](int64_t adjustedMoveNs, int64_t rawMoveNs) {
        return transient ? std::min(std::llabs(adjustedMoveNs), std::llabs(rawMoveNs)) : std::llabs(adjustedMoveNs);
    };
    if (locked)
    {
        lockedSinceNs_ = lockedSinceNs_ == 0 ? frameNs : lockedSinceNs_;
        if (frameNs - lockedSinceNs_ >= settings_.trustAfterNs)
        {
            retryWaitNs_ = settings_.retryAfterNs;
        }
        for (const auto& [windowNs, limitNs] : {std::pair{settings_.fastSlideWindowNs, settings_.fastSlideLimitNs},
                                                std::pair{settings_.slideWindowNs, settings_.slideLimitNs}})
        {
            const HistoryEntry* then = HistoryAt(frameNs - windowNs);
            if (frameNs - lockedSinceNs_ >= windowNs && then != nullptr &&
                judged(nextAdjustedNs - (then->offsetNs - then->explainedNs), nextOffsetNs - then->offsetNs) > limitNs)
            {
                GiveUp(GiveUpReason::Slide, frameNs);
                return true;
            }
        }
        // A steady slide, second by second.
        if (slowCheckNs_ == 0)
        {
            slowCheckNs_ = frameNs;
            slowCheckOffsetNs_ = nextAdjustedNs;
            slowCheckRawNs_ = nextOffsetNs;
            slowCount_ = 0;
        }
        else if (frameNs - slowCheckNs_ >= 1'000'000'000)
        {
            const int64_t movedAdjustedNs = nextAdjustedNs - slowCheckOffsetNs_;
            const int64_t movedRawNs = nextOffsetNs - slowCheckRawNs_;
            const int64_t movedNs =
                transient && std::llabs(movedRawNs) < std::llabs(movedAdjustedNs) ? movedRawNs : movedAdjustedNs;
            if (std::llabs(movedNs) <= settings_.slowSlideStepNs)
            {
                slowCount_ = 0;
            }
            else if (movedNs > 0)
            {
                slowCount_ = slowCount_ > 0 ? slowCount_ + 1 : 1;
            }
            else
            {
                slowCount_ = slowCount_ < 0 ? slowCount_ - 1 : -1;
            }
            slowCheckNs_ = frameNs;
            slowCheckOffsetNs_ = nextAdjustedNs;
            slowCheckRawNs_ = nextOffsetNs;
            if (std::abs(slowCount_) >= settings_.slowSlideSeconds)
            {
                GiveUp(GiveUpReason::Slide, frameNs);
                return true;
            }
        }
        if (frameNs - lockedSinceNs_ >= settings_.fastSlideWindowNs)
        {
            unlockedSinceOffsetNs_ = nextAdjustedNs; // an established lock
            unlockedSinceRawNs_ = nextOffsetNs;
            noLockLockedNs_ = 0;
            noLockRefNs_ = frameNs;
        }
    }
    else
    {
        lockedSinceNs_ = 0;
        slowCheckNs_ = 0;
    }
    // The headset's clock drifts against the Mac's (130 ppm in the runs of 18-19 December), and the lock follows it. A
    // lock whose reports are noisy rarely holds for fastSlideWindow without a break, so the reference stays old, and the
    // drift alone added up to 3/4 of a period in a minute (120 Hz: 6.25 ms in 50-80 s). So the reference moves with the
    // drift that the headset's display period says (DriftNs), and what that leaves out (the clocks' own rates, a few
    // ppm, and the pipeline's wander) is allowed: noLockPpm of the time locked since the reference, at most noLockCap
    // periods. A stamp far from the target never looks locked, so it gets none of that. The allowance is capped (review
    // of 049bd39, where it was not): one reference stayed from 156 to 328 s in run 5308, the allowance grew to 3.6
    // periods, and no_lock no longer saw the lock go round by whole periods. 1/8 keeps the limit an eighth of a period
    // short of a whole one (with 1/4 it would be the whole period, and noise would decide).
    if (locked)
    {
        noLockLockedNs_ += periodNs;
    }
    const double period = static_cast<double>(periodNs);
    const double noLockLimit =
        settings_.noLockPeriods * period +
        std::min(settings_.noLockPpm * 1e-6 * static_cast<double>(noLockLockedNs_), settings_.noLockCap * period);
    const int64_t driftNs = DriftNs(frameNs, periodNs);
    if (static_cast<double>(judged(nextAdjustedNs - unlockedSinceOffsetNs_ - driftNs,
                                   nextOffsetNs - unlockedSinceRawNs_ - driftNs)) > noLockLimit)
    {
        GiveUp(GiveUpReason::NoLock, frameNs);
        return true;
    }
    return false;
}

void Controller::NoteSent(int64_t presentationTimeNs, int64_t sentNs, bool keyframe)
{
    std::lock_guard<std::mutex> lock(pendingMutex_);
    if (presentationTimeNs > 0 && pendingSent_.size() < kMaxPending)
    {
        pendingSent_.push_back({presentationTimeNs, sentNs, keyframe});
    }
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
    if (report.wakeLeadNs < 0 || report.wakeLeadNs > kMaxWakeLeadNs)
    {
        pending_.back().wakeLeadNs = 0; // the report counts, its lead does not
        ++pendingInvalidLeads_;
    }
}

double Controller::StepFor(int64_t errorNs, bool locked) const
{
    const double error = static_cast<double>(errorNs);
    const double fine = static_cast<double>(settings_.fineErrorNs);
    if (!locked)
    {
        return settings_.gain * error;
    }
    if (std::fabs(error) <= fine)
    {
        return settings_.fineGain * error;
    }
    return std::copysign(settings_.fineGain * fine + settings_.gain * (std::fabs(error) - fine), error);
}

const Controller::HistoryEntry* Controller::HistoryAt(int64_t timeNs) const
{
    for (size_t i = 0; i < historyCount_; ++i)
    {
        const HistoryEntry& entry = history_[(historyNext_ + kHistory - 1 - i) % kHistory];
        if (entry.frameNs <= timeNs)
        {
            return &entry;
        }
    }
    return nullptr;
}

bool Controller::AdjustedOffsetAt(int64_t timeNs, int64_t* adjustedNs) const
{
    for (size_t i = 0; i < historyCount_; ++i)
    {
        const HistoryEntry& entry = history_[(historyNext_ + kHistory - 1 - i) % kHistory];
        if (entry.frameNs <= timeNs)
        {
            *adjustedNs = entry.offsetNs - entry.explainedNs;
            return true;
        }
    }
    return false;
}

bool Controller::OffsetAt(int64_t timeNs, int64_t* offsetNs) const
{
    // The newest frame that began before the picture was submitted. Where the grid was then: the lock's moves and the
    // adaptive margin's (0 without it).
    for (size_t i = 0; i < historyCount_; ++i)
    {
        const HistoryEntry& entry = history_[(historyNext_ + kHistory - 1 - i) % kHistory];
        if (entry.frameNs <= timeNs)
        {
            *offsetNs = entry.offsetNs + entry.marginMoveNs;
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
    // The display period, smoothed (it jitters by about 0.1 us): what the headset's refresh drifts by (DriftNs).
    // A new rate (or headset) starts it anew.
    displayPeriodNs_ = std::fabs(static_cast<double>(report.displayPeriodNs) - displayPeriodNs_) >
                               settings_.periodTolerance * static_cast<double>(periodNs)
                           ? static_cast<double>(report.displayPeriodNs)
                           : displayPeriodNs_ + (static_cast<double>(report.displayPeriodNs) - displayPeriodNs_) / 64.0;
    int64_t offsetNs = 0;
    if (report.presentationTimeNs > nowNs || !OffsetAt(report.presentationTimeNs, &offsetNs))
    {
        ++stats_.unmatched;
        return;
    }
    ++stats_.used;
    if (holdPending_ && gaveUpUntilNs_ == 0)
    {
        // The first report on a seeded grid: the start-up hold begins.
        holdPending_ = false;
        StartHold(HoldKind::Start, nowNs);
    }
    if (report.wakeLeadNs > 0)
    {
        if (leads_.size() < settings_.window)
        {
            leads_.push_back(report.wakeLeadNs);
        }
        else
        {
            leads_[leadNext_] = report.wakeLeadNs;
        }
        leadNext_ = (leadNext_ + 1) % settings_.window;
    }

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
    const bool late = AimNs() + Wrap(report.decodedBeforeWakeNs - AimNs(), periodNs) < 0;
    stats_.lateReports += late ? 1 : 0;
    // Repeated refreshes: a late picture is usually overtaken by the next one and never reported, so only the
    // headset's count of refreshes without a new picture shows the misses.
    const bool freeze = report.refreshes > settings_.freezeRefreshes;
    // Repeats for which the Mac sent no frame are no misses of the lock's: the grid's slots since the picture shown
    // before, less the frames sent in them. (A late picture overtaken by the next one was sent: its repeat counts.)
    uint32_t unsent = 0;
    if (!freeze && report.refreshes > 1 && sentCount_ > 0 && lastShownNs_ > 0 &&
        report.presentationTimeNs > lastShownNs_)
    {
        const int64_t slots = (report.presentationTimeNs - lastShownNs_ + periodNs / 2) / periodNs;
        int64_t sentIn = 0;
        for (size_t i = 0; i < sentCount_; ++i)
        {
            const int64_t sent = sent_[(sentNext_ + kSent - 1 - i) % kSent].stampNs;
            sentIn += sent > lastShownNs_ && sent <= report.presentationTimeNs ? 1 : 0;
        }
        unsent = static_cast<uint32_t>(
            std::clamp<int64_t>(slots - sentIn, 0, static_cast<int64_t>(report.refreshes) - 1));
    }
    const int64_t previousShownNs = lastShownNs_;
    lastShownNs_ = std::max(lastShownNs_, report.presentationTimeNs);
    if (!freeze)
    {
        stats_.refreshes += report.refreshes;
        stats_.repeatedRefreshes += report.refreshes - 1;
        stats_.unsentRepeats += unsent;
    }
    // Decoded a whole period or more before the wake that showed it: by its stamp it was there one wake earlier, so
    // it was not usable then. Every picture of a lock at too small a margin does this, without a single repeat. Counted
    // only without a repeat: a picture that came too late after a repeat is already counted by that repeat.
    const bool skipped = !freeze && report.refreshes == 1 && report.decodedBeforeWakeNs >= periodNs;
    stats_.skippedWakes += skipped ? 1 : 0;
    // Adaptive margin: a miss of a frame the Mac sent, taken while locked (not in a hold, when the headset moves its wake
    // and the lock follows): a repeated refresh, a picture decoded after its wake, or one that skipped a wake. `late` is
    // never true once the aim is half a period or more (Wrap's range): a picture late for its wake then looks like an
    // early one. The first picture of a run of late ones still comes with a repeated refresh, so the margin loses only
    // the rest of the run.
    if (settings_.margin.enabled && locked_ && !holdActive_ && !freeze &&
        (report.refreshes - 1 > unsent || late || skipped))
    {
        margin_.OnMiss(report.presentationTimeNs, ClassifyMarginMiss(report.presentationTimeNs, previousShownNs));
    }
    skipped_[repeatNext_] = skipped ? 1 : 0;
    // How long it waited for the wake that showed it (see AdaptTarget).
    margins_[repeatNext_] = report.decodedBeforeWakeNs;
    repeats_[repeatNext_] = freeze ? 0 : report.refreshes - unsent;
    repeatNext_ = (repeatNext_ + 1) % settings_.repeatWindow;
    repeatCount_ = std::min(repeatCount_ + 1, settings_.repeatWindow);
}

bool Controller::AdaptTarget(int64_t nowNs, int64_t periodNs)
{
    if (repeatCount_ < settings_.repeatWindow)
    {
        return false;
    }
    // Misses: repeated refreshes, and pictures that skipped a wake (each one shown a refresh late).
    uint64_t refreshes = 0, missed = 0, skipped = 0;
    for (size_t i = 0; i < repeats_.size(); ++i)
    {
        refreshes += repeats_[i];
        missed += (repeats_[i] > 0 ? repeats_[i] - 1 : 0) + skipped_[i];
        skipped += skipped_[i];
    }
    if (refreshes == 0)
    {
        return false;
    }
    const double share = std::min(1.0, static_cast<double>(missed) / static_cast<double>(refreshes));
    const double period = static_cast<double>(periodNs);

    // Locked against free running, both as the wait from decode to pick-up plus a period for each refresh without a new
    // picture, both measured from the reports (review of pl3c: the target and the margins of the shown pictures said
    // where the lock puts pictures, not what they need, and a noisy pipeline kept a lock worse than none).
    // Locked: the mean of the waits the window's pictures had (decodedBeforeWake: a picture that skipped a wake waited
    // that period too) and the repeated refreshes.
    // Free running: a picture waits what it needs after its stamp (usable) and half a period on average, and refreshes
    // go without a new picture where the pipeline's jitter moves a picture across a wake: for jitter e, the share is
    // about E|e(k+1) - e(k)| / 2P (normal, sd 0.6 ms: 3 % at 90 Hz, 4 % at 120; sd 1.5 ms: 8 % and 10 %), estimated
    // from consecutive reports, at least freeMissShare. Usable is the marginQuantile of the waits of the pictures that
    // did not skip a wake: none was shown before it was usable, and where the margin is short the lowest are where it
    // ends (a 2 ms need: about 2 ms; with no misses it is above the need, which only favours the lock where it costs
    // nothing). With most pictures skipping, the skipped ones' waits less a period bound it from below.
    int64_t usableNs = 0;
    double lockedWaitNs = 0.0, jitterStepNs = 0.0;
    uint64_t repeated = 0;
    {
        std::vector<int64_t>& onTime = marginScratch_;
        onTime.clear();
        std::vector<int64_t>& late = lateScratch_;
        late.clear();
        size_t count = 0, steps = 0;
        bool havePrevious = false;
        int64_t previous = 0;
        for (size_t n = 0; n < repeats_.size(); ++n)
        {
            const size_t i = (repeatNext_ + n) % repeats_.size(); // oldest first
            if (repeats_[i] == 0)
            {
                havePrevious = false;
                continue;
            }
            ++count;
            repeated += repeats_[i] - 1;
            lockedWaitNs += static_cast<double>(margins_[i]);
            (skipped_[i] != 0 ? late : onTime).push_back(skipped_[i] != 0 ? margins_[i] - periodNs : margins_[i]);
            // Consecutive reports: their difference is the jitter's step (a report after a repeat is not next to the
            // one before it).
            if (havePrevious && repeats_[i] == 1 && skipped_[i] == 0)
            {
                jitterStepNs += static_cast<double>(std::llabs(margins_[i] - previous));
                ++steps;
            }
            // A picture that skipped a wake (a lock at too small a margin) is a period further: no step of the jitter.
            havePrevious = skipped_[i] == 0;
            previous = margins_[i];
        }
        lockedWaitNs /= static_cast<double>(std::max<size_t>(count, 1));
        jitterStepNs /= static_cast<double>(std::max<size_t>(steps, 1));
        std::vector<int64_t>& from = onTime.size() * 2 >= count ? onTime : late;
        if (!from.empty())
        {
            const double q = &from == &onTime ? settings_.marginQuantile : 1.0 - settings_.marginQuantile;
            const size_t k =
                std::min(from.size() - 1, static_cast<size_t>(q * static_cast<double>(from.size())));
            std::nth_element(from.begin(), from.begin() + static_cast<std::ptrdiff_t>(k), from.end());
            usableNs = std::clamp<int64_t>(from[k], 0, periodNs);
        }
    }
    const double repeatShare = static_cast<double>(repeated) / static_cast<double>(refreshes);
    const double freeMissShare = std::max(settings_.freeMissShare, jitterStepNs / (2.0 * period));
    const double lockedCost = lockedWaitNs + repeatShare * period;
    const double freeCost = static_cast<double>(usableNs) + period / 2 + freeMissShare * period;
    stats_.usableMs = static_cast<double>(usableNs) / 1e6;
    stats_.lockedCostMs = lockedCost / 1e6;
    stats_.freeCostMs = freeCost / 1e6;
    // Only once raising cannot help any more: at the highest target, after a raise that did not pay, or with too few
    // misses for a raise (review of pl3d: else a lock between 1 and 4 % repeats never judged its cost).
    const bool wouldRaise =
        share > settings_.raiseRepeatShare ||
        static_cast<double>(skipped) > settings_.lagSkippedShare * static_cast<double>(repeatCount_);
    const bool cannotRaise = targetNs_ >= settings_.maxTargetNs || nowNs < raiseBlockedUntilNs_ || !wouldRaise;
    if (lockedCost > freeCost - static_cast<double>(settings_.keepMarginNs) && cannotRaise)
    {
        if (!raiseRetried_ && targetNs_ < settings_.maxTargetNs && wouldRaise)
        {
            // Worse while raises are blocked: a trial did not pay, which a noisy window can also make it look (a
            // pipeline with tails at 90 Hz gave up at 1.5 ms where 3 ms saved a millisecond). One more trial before
            // giving up, once per lock: it costs a few seconds, giving up costs the retry wait.
            raiseRetried_ = true;
            raiseBlockedUntilNs_ = 0;
            worseSinceNs_ = 0;
            return false;
        }
        worseSinceNs_ = worseSinceNs_ == 0 ? nowNs : worseSinceNs_;
        if (nowNs - worseSinceNs_ >= settings_.worseAfterNs)
        {
            targetNs_ = std::clamp(settings_.targetNs, settings_.minTargetNs, settings_.maxTargetNs);
            raiseOnTrial_ = false;
            GiveUp(GiveUpReason::Repeats, nowNs);
            return true;
        }
    }
    else
    {
        worseSinceNs_ = 0;
    }

    int64_t target = targetNs_;
    if (static_cast<double>(skipped) > settings_.lagSkippedShare * static_cast<double>(repeatCount_) &&
        targetNs_ < settings_.maxTargetNs)
    {
        // Most pictures are usable only after the wake their stamp aimed at: the margin is short by more than a step,
        // and one step cannot show it yet. Up by two steps, no trial.
        target = std::min(targetNs_ + 2 * settings_.targetStepNs, settings_.maxTargetNs);
        raiseOnTrial_ = false;
        raiseBlockedUntilNs_ = 0;
    }
    else if (raiseOnTrial_)
    {
        // The first full window since the raise: did it pay?
        raiseOnTrial_ = false;
        if (shareBeforeRaise_ - share < static_cast<double>(settings_.targetStepNs) / period)
        {
            target = std::max(targetNs_ - settings_.targetStepNs, settings_.minTargetNs);
            raiseBlockedUntilNs_ = nowNs + settings_.raiseBlockNs;
        }
    }
    else if (share > settings_.raiseRepeatShare && nowNs - lastAdaptNs_ >= settings_.raiseEveryNs &&
             nowNs >= raiseBlockedUntilNs_ && targetNs_ < settings_.maxTargetNs)
    {
        target = std::min(targetNs_ + settings_.targetStepNs, settings_.maxTargetNs);
        raiseOnTrial_ = true;
        shareBeforeRaise_ = share;
    }
    else if (share < settings_.lowerRepeatShare && nowNs - lastAdaptNs_ >= settings_.adaptEveryNs)
    {
        target = std::max(targetNs_ - settings_.targetStepNs, settings_.minTargetNs);
    }
    if (target != targetNs_)
    {
        targetNs_ = target;
        lastAdaptNs_ = nowNs;
        fastUntilNs_ = nowNs + settings_.fastAfterTargetNs; // reach the new target at the full gain
        // Misses are judged with the new target from here on.
        repeatCount_ = 0;
        std::fill(repeats_.begin(), repeats_.end(), 0);
        std::fill(skipped_.begin(), skipped_.end(), 0);
    }
    return false;
}

int64_t Controller::OnFrame(int64_t frameNs, int64_t periodNs)
{
    ++stats_.frames;
    history_[historyNext_] = {frameNs, offsetNs_, explainedNs_, marginMoveNs_};
    if (settings_.margin.enabled)
    {
        // Time at each margin (gaps over a second, a paused app, count as a second).
        if (marginLastFrameNs_ != 0 && frameNs > marginLastFrameNs_)
        {
            const size_t bucket = std::min<size_t>(static_cast<size_t>(extraNs_ / kMarginBucketNs), kMarginBuckets - 1);
            marginTimeNs_[bucket] += std::min<int64_t>(frameNs - marginLastFrameNs_, 1'000'000'000);
        }
        marginLastFrameNs_ = frameNs;
    }
    historyNext_ = (historyNext_ + 1) % kHistory;
    historyCount_ = std::min(historyCount_ + 1, kHistory);

    if (forgetReports_.exchange(false, std::memory_order_acq_rel))
    {
        phases_.clear();
        phaseNext_ = 0;
        newestArrivalNs_ = 0;
        repeatCount_ = 0;
        std::fill(repeats_.begin(), repeats_.end(), 0);
        std::fill(skipped_.begin(), skipped_.end(), 0);
        lastMismatchNs_ = 0;
        lastShownNs_ = 0;
        // Another headset, or the same one again: its reports count anew, but nothing of the guard is renewed (no new
        // budget, no early retry), or a peer could reconnect its way past the bound. Only the lock in progress ends.
        lockedSinceNs_ = 0;
        slowCheckNs_ = 0;
        locked_ = false;
        worseSinceNs_ = 0;
        raiseOnTrial_ = false;
        ForgetLeads(true);
        // A hold in progress goes on (its time and bounds count from where it began), but the phase it tracks is the
        // new connection's (review nit): the old one's would make the new phase look like a move.
        holdPhaseValid_ = false;
    }
    {
        std::lock_guard<std::mutex> lock(pendingMutex_);
        draining_.swap(pending_);
        drainingSent_.swap(pendingSent_);
        stats_.invalid += pendingInvalid_;
        pendingInvalid_ = 0;
        stats_.invalidLeads += pendingInvalidLeads_;
        pendingInvalidLeads_ = 0;
    }
    for (Sent sent : drainingSent_)
    {
        if (settings_.margin.enabled && sent.sentNs > 0)
        {
            // The Mac's work on it: from the start of the grid frame it was taken in to its send.
            const HistoryEntry* frame = HistoryAt(sent.stampNs);
            sent.workNs = frame != nullptr && sent.sentNs >= frame->frameNs ? sent.sentNs - frame->frameNs : -1;
        }
        sent_[sentNext_] = sent;
        sentNext_ = (sentNext_ + 1) % kSent;
        sentCount_ = std::min(sentCount_ + 1, kSent);
    }
    drainingSent_.clear();
    for (const Report& report : draining_)
    {
        Use(report, frameNs, periodNs);
    }
    draining_.clear();
    UpdateLead(periodNs);

    if (gaveUpUntilNs_ != 0)
    {
        if (frameNs < gaveUpUntilNs_)
        {
            state_ = State::GaveUp;
            return 0;
        }
        // Try again, with reports from now on only.
        gaveUpUntilNs_ = 0;
        phases_.clear();
        phaseNext_ = 0;
        ForgetLeads(true);
        repeatCount_ = 0;
        std::fill(repeats_.begin(), repeats_.end(), 0);
        std::fill(skipped_.begin(), skipped_.end(), 0);
    }

    const bool mismatch = lastMismatchNs_ != 0 && lastMismatchNs_ >= newestArrivalNs_;
    if (newestArrivalNs_ == 0 || frameNs - newestArrivalNs_ > settings_.forgetNs)
    {
        phases_.clear();
        phaseNext_ = 0;
        newestArrivalNs_ = 0;
        if (!leads_.empty())
        {
            ForgetLeads(true);
        }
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
        errors[i] = Wrap(phases_[i].valueNs - (offsetNs_ + marginMoveNs_) - AimNs(), periodNs);
    }
    std::nth_element(errors.begin(), errors.begin() + count / 2, errors.begin() + count);
    const int64_t errorNs = errors[count / 2];
    AlignExplained(frameNs, periodNs);
    if (!holdActive_ && leadKnown_)
    {
        // The headset changed its wake lead (Meta retunes Prd or CFL): hold the soft rules until the phase is flat
        // again. Not again within leadHoldGap after a hold, so that a peer cannot keep them off.
        if (!leadStableValid_)
        {
            leadStableValid_ = true;
            leadStableNs_ = leadMedianNs_;
        }
        else if (std::llabs(leadMedianNs_ - leadStableNs_) > settings_.leadChangeNs &&
                 frameNs - holdEndedNs_ >= settings_.leadHoldGapNs)
        {
            StartHold(HoldKind::Lead, frameNs);
        }
    }
    if (holdActive_)
    {
        // The median phase of the reports without the moves: errors are taken against offset + target.
        if (TrackHold(frameNs, errorNs + offsetNs_ + marginMoveNs_ + AimNs(), periodNs))
        {
            return 0;
        }
    }

    // Locked as of the last frame: the slower loop (fineGain) for small errors.
    const bool settled = locked_ && frameNs >= fastUntilNs_;
    // v3f: when a lock breaks, the grid moves at no more than the locked loop's pace (fineGain of fineError per frame,
    // 30 us) for patience (0.5 s). Run 5308's reports came in two groups about 6 ms apart, and the median flipped
    // between them for a few tenths of a second at a time; the full gain chased each flip at maxStep (6.9 ms in 1 s at
    // 61 s) until the lock went round, and no_lock gave up. An error that lasts longer than patience is chased as before,
    // and a retry or the start-up acquires at full pace. The bound: cap x patience frames must stay under the margin of
    // no_lock after a lock (3/4 less the half period a lock may need, P/4: 2.1 ms at 120 Hz); 30 us x 60 frames is
    // 1.8 ms. In the replay of the three runs of 18-19 December this removed every give-up (review of 049bd39, grid
    // over cap 20-50 us and patience 0.2-1 s); 40 us or more lost it.
    const bool patient = !locked_ && unlockedAtNs_ != 0 && frameNs - unlockedAtNs_ < settings_.patienceNs &&
                         frameNs >= fastUntilNs_;
    const int64_t maxStepNs =
        patient ? std::min(settings_.maxStepNs,
                           std::llround(settings_.fineGain * static_cast<double>(settings_.fineErrorNs)))
                : settings_.maxStepNs;
    int64_t step = std::clamp<int64_t>(std::llround(StepFor(errorNs, settled)), -maxStepNs, maxStepNs);
    // Adaptive margin: the aim moves by marginDelta towards the wanted margin, and the grid by -marginDelta with it (fed
    // forward: the error stays what it is). The lock's own step makes room so that the frame's whole move, step -
    // marginDelta, stays within maxStep.
    int64_t marginDeltaNs = 0;
    if (settings_.margin.enabled)
    {
        marginDeltaNs = std::clamp(margin_.WantedNs() - extraNs_, -settings_.margin.slewNs, settings_.margin.slewNs);
        step = std::clamp(step, std::max(-maxStepNs, marginDeltaNs - settings_.maxStepNs),
                          std::min(maxStepNs, marginDeltaNs + settings_.maxStepNs));
    }
    const int64_t magnitudeNs = std::llabs(errorNs);
    const bool locked = magnitudeNs < settings_.lockedNs || (locked_ && magnitudeNs <= settings_.unlockedNs);
    if (Guard(frameNs, periodNs, offsetNs_ + step, locked))
    {
        return 0;
    }
    offsetNs_ += step;
    extraNs_ += marginDeltaNs;
    marginMoveNs_ -= marginDeltaNs;
    if (!locked && locked_)
    {
        unlockedAtNs_ = frameNs;
    }
    locked_ = locked;
    state_ = locked ? State::Locked : State::Acquiring;

    const double errorMs = Ms(errorNs);
    stats_.errorMinMs = statsErrorSeen_ ? std::min(stats_.errorMinMs, errorMs) : errorMs;
    stats_.errorMaxMs = statsErrorSeen_ ? std::max(stats_.errorMaxMs, errorMs) : errorMs;
    stats_.errorMs = errorMs;
    stats_.errorKnown = true;
    statsErrorSeen_ = true;
    stats_.movedMs += Ms(step - marginDeltaNs);

    if (state_ == State::Locked)
    {
        AdaptTarget(frameNs, periodNs); // may give up: then this frame's step is the last one until the retry
    }
    if (settings_.margin.enabled)
    {
        margin_.Update(frameNs, extraNs_); // the wanted margin, for the next frames
    }
    return step - marginDeltaNs;
}

void Controller::ResetGrid()
{
    historyCount_ = 0;
    historyNext_ = 0;
    offsetNs_ = 0;
    marginMoveNs_ = 0; // the margin stays: a new grid is acquired at the aim with it
    phases_.clear();
    phaseNext_ = 0;
    newestArrivalNs_ = 0;
    repeatCount_ = 0;
    std::fill(repeats_.begin(), repeats_.end(), 0);
    std::fill(skipped_.begin(), skipped_.end(), 0);
    lastMismatchNs_ = 0;
    ResetGuard(); // a give-up stays: the reseed does not come from the headset
    state_ = gaveUpUntilNs_ != 0 ? State::GaveUp : State::NoData;
}

Stats Controller::TakeStats()
{
    Stats out = stats_;
    out.state = state_;
    out.targetMs = Ms(targetNs_);
    out.targetExtraMs = Ms(extraNs_);
    if (settings_.margin.enabled)
    {
        const MarginController::Counters& totals = margin_.Totals();
        out.marginAdaptive = true;
        out.marginWantedMs = Ms(margin_.WantedNs());
        out.marginUps = totals.ups - marginTaken_.ups;
        out.marginDowns = totals.downs - marginTaken_.downs;
        out.marginMisses = totals.counted - marginTaken_.counted;
        marginTaken_ = totals;
    }
    out.targetFixed = settings_.targetFixed;
    out.offsetMs = Ms(offsetNs_);
    out.lastGiveUp = lastGiveUp_;
    out.retryAtNs = gaveUpUntilNs_;
    out.holding = holdActive_;
    out.holdKind = holdKind_;
    out.leadKnown = leadKnown_;
    out.leadMs = Ms(leadMedianNs_);
    out.explainedMs = Ms(explainedNs_);
    stats_ = {};
    statsErrorSeen_ = false;
    return out;
}

MissKind Controller::ClassifyMarginMiss(int64_t presentationTimeNs, int64_t previousShownNs)
{
    // The culprits: the frames sent after the picture shown before, up to this one (one of them was late: overtaken,
    // or this one itself). Their largest work over the median work of the frames sent lately.
    bool keyframe = false, known = false;
    int64_t worstNs = 0;
    workScratch_.clear();
    for (size_t i = 0; i < sentCount_; ++i)
    {
        const Sent& sent = sent_[(sentNext_ + kSent - 1 - i) % kSent];
        if (sent.workNs >= 0)
        {
            workScratch_.push_back(sent.workNs);
        }
        // The reports carry the stamps in microseconds: a sent frame is the one reported when it is within 1 us below.
        const bool upToThis = sent.stampNs < presentationTimeNs + 1000;
        const bool afterShown =
            previousShownNs > 0 ? sent.stampNs >= previousShownNs + 1000 : sent.stampNs >= presentationTimeNs;
        if (!upToThis || !afterShown)
        {
            continue;
        }
        keyframe = keyframe || sent.keyframe;
        if (sent.workNs >= 0)
        {
            worstNs = known ? std::max(worstNs, sent.workNs) : sent.workNs;
            known = true;
        }
    }
    int64_t excessNs = 0;
    if (known && workScratch_.size() >= 16)
    {
        std::nth_element(workScratch_.begin(), workScratch_.begin() + static_cast<std::ptrdiff_t>(workScratch_.size() / 2),
                         workScratch_.end());
        excessNs = worstNs - workScratch_[workScratch_.size() / 2];
    }
    else
    {
        known = false; // too few to know the median
    }
    return ClassifyMiss(settings_.margin, keyframe, known, excessNs);
}

Controller::MarginSummary Controller::GetMarginSummary() const
{
    MarginSummary out;
    out.enabled = settings_.margin.enabled;
    out.appliedNs = extraNs_;
    out.wantedNs = settings_.margin.enabled ? margin_.WantedNs() : extraNs_;
    out.totals = margin_.Totals();
    out.timeNs = marginTimeNs_;
    out.marginMoveNs = marginMoveNs_;
    return out;
}

} // namespace oxrsys::phase_lock
