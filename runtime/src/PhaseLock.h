// SPDX-License-Identifier: MPL-2.0
// Phase lock of the Mac's frame grid to the headset's refresh (phase_sync).
//
// The headset reports, for every picture it shows for the first time, how long before the wake-up of its frame
// (xrWaitFrame returning) the picture came out of the decoder: decodedBeforeWake, on the headset's clock. With the
// picture's presentation time echoed back (the Mac's clock, set when the frame was submitted) the Mac knows which of its
// frames the report is about, and how much it has moved its grid since then. Both are differences on one clock, so no
// relation between the clocks is needed.
//
// Moving the Mac's grid later by d makes every later picture decode d later, so its decodedBeforeWake shrinks by d (modulo
// one period). The controller holds the median of the recent reports, corrected for the moves made since each report's
// frame, at a target of a little more than a millisecond: the picture is decoded just before the headset picks it up,
// instead of waiting a random 0-11 ms.
//
// Rules: the grid moves by at most max_step per frame (about 0.9 % of a 90 Hz period), so the frame rate never deviates
// by more than that, and only while the error is not yet corrected; locked, the average period equals the headset's.
// Without fresh reports the grid is not moved at all: the pacing is the plain 90 Hz grid of before. Reports with
// another display period than the Mac's are not used.
//
// Reports that do not follow the grid (a stuck stamp, a buggy or hostile peer, a pipeline not paced by the Mac's frame
// start) would otherwise move it without end. So the lock gives up, holds the grid where it is (the plain grid from
// then on) and logs why, when:
//   no_lock  it moved more than 3/4 of a period since it was last locked for 2 s, less the drift its display period
//            says, plus 200 ppm of the time locked since (at most 1/8 period): reaching any phase needs at most half;
//   slide    locked, it still moved more than 3 ms in 2 s or 5 ms in 10 s. Simulated real headsets (150 ppm, a long
//            decoder tail, 20 % of the reports lost) moved at most 1.7 and 2.9 ms; a stuck stamp near the target 5.5 and 25;
//   budget   the move since the anchor (the grid was seeded) would exceed one period + 200 ppm of the time since.
// It tries again after 30 s, then after 60, 120, up to 300 s, and back to 30 s once it has been locked for 60 s.
//
// Start-up hold (v3). When an app starts, the headset's runtime moves the app's wake-up later by 6-8 ms over about 8 s
// (Quest 3: VrApi's Prd 29 -> 23 ms). The lock follows, as it should, but that is a move of up to half a period plus
// 8 ms, which no_lock and slide took for reports that do not follow the grid (about 1 run in 3 gave up at the start).
// So after the grid is seeded, from the first report on, no_lock and slide are not checked until the reports' phase
// (where the headset wakes, seen from the grid without its moves) has stayed within holdFlatBand for holdFlat, or
// holdMax after the first report. The lock keeps moving towards the target meanwhile, but by at most half a period +
// holdAllowance from where the hold began (more gives up: budget), and by at most noLockPeriods since the last frame
// that was locked (no_lock: a ramp is followed locked, a stamp far from the target never locks). The reports' phase
// itself may move by at most holdAllowance in the hold (no_lock): acquiring moves the grid, not that phase, so only a
// ramp moves it, or reports that move with the grid (a stuck stamp near the target, which looks locked). The budget's
// anchor and the no_lock reference are taken where the hold ends, so after it everything is as before. The bound over a
// grid: the hold's moves (at most half a period + holdAllowance, once per seeded grid) plus the budget from the end of
// the hold. The hold begins at the first report used on a seeded grid: a retry or a new connection on the same grid has
// none, but a grid seeded anew while the lock is given up (by the Mac: another period, a hitch) gets its hold at the
// first report after the retry. holdAllowance is in milliseconds, not periods: it is the wake ramp's size, which is
// Meta's in time (at 120 Hz it is 1.4 periods + half a period of acquisition, at 90 Hz 1.1).
//
// Wake lead (v3, FrameTiming version 2). A headset that reports its wake lead (display time - wake) says itself how much
// later it wakes: the guard (budget, no_lock, slide) compares the grid's offsets less that change (the "explained"
// part: the changes of the median lead, over 31 reports, from its first median of at least minReports leads on, summed
// frame by frame modulo the period, so that a step of a whole period explains nothing). It is clamped to one period
// around its value at the grid's first anchor (the end of the start-up hold; retries keep it), so a peer that lies about
// it gains at most one period per grid: the bound is then the hold's bound + two periods + 200 ppm. After a change, the
// explained move is shifted by whole periods to the grid's own move (see AlignExplained: when that leaves at most half
// a period + leadChange explained, or, v3f, when the grid's move matches the explained move to within alignMatch), and
// no_lock and slide judge the smaller of the grid's plain and adjusted moves (the explained move runs a few frames ahead
// of the lock). A change of the lead by more than leadChange also starts a hold like the start-up hold (the budget
// stays checked in it, and its end renews neither the anchor nor the no_lock reference), at most once per leadHoldGap.
// In it one whole period is no move (v3f): the lock may go round by a period that the clamped leads cannot explain, so
// the hold's phase rule leaves it out, and a hold that ends locked moves the no_lock reference by it (at most one).
// Reports without a lead (version 1) explain nothing: the guard is the one above.
// The budget is the proof: between anchors |moves| <= period + 200 ppm x elapsed, so the mean frame period over any
// stretch from an anchor differs from the grid's by at most period / elapsed + 200 ppm, whatever the reports say
// (60 s at 90 Hz: 0.04 %). The give-up rules keep a stuck or hostile peer far below that bound in practice.
// A new connection does not renew any of this (anchor, give-up and its wait, the no_lock reference): a peer that
// reconnects gets no fresh budget. Only a grid seeded anew (by the Mac: start, other period, a hitch) moves the anchor.

#pragma once

#include "AdaptiveMargin.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace oxrsys::phase_lock
{

struct Settings
{
    int64_t targetNs = 1'500'000;    // wanted decodedBeforeWake (median)
    int64_t minTargetNs = 1'000'000; // the target is raised when pictures miss their refresh, lowered when they stop
    int64_t maxTargetNs = 5'000'000; // as far as phase_sync_target_ms goes: a picture that is usable only some time
                                     // after its output stamp needs that much more

    // Lab (phase_margin_extra_us): the lock aims at targetNs_ + this, the adapted target plus a fixed extra, so pictures
    // are decoded this much earlier before the headset's wake. The grid, and with it the Mac's pose read, render and
    // send, moves this much earlier: every picture waits this much longer on the headset (latency + extra), and a Mac
    // hiccup shorter than the margin no longer costs a repeat. The adaptation (raise, lower, its costs and limits) works
    // on the base target as before. 0: the lock of before, frame by frame. Clamped to [0, maxTargetExtraNs].
    int64_t targetExtraNs = 0;
    static constexpr int64_t maxTargetExtraNs = 5'000'000;
    // Lab (phase_sync_target_fixed): the target stays where it starts (targetNs, within min and max) for the whole
    // stream: min and max are both set to it, so there is no raise, no lower and no raise on trial. The repeats give-up
    // stays, as at the highest target: a lock that costs more than no lock still gives up. false: the adaptive target.
    bool targetFixed = false;
    // Lab (phase_margin_adaptive, AdaptiveMargin.h): with margin.enabled the extra is not fixed but steered between
    // margin.minNs and margin.maxNs by the misses, starting at targetExtraNs (clamped into that range). The grid follows a
    // change of it at margin.slewNs per frame, fed forward (the step and the aim change together, so the lock's error
    // does not jump and the lock stays locked), and the frame's whole move stays within maxStepNs. The guard (budget,
    // no_lock, slide) judges the grid's offset less these moves: they are the Mac's own, bounded by maxNs - minNs, so
    // the bound on the grid's moves grows by at most that. Meant with targetFixed (else the target adapts as well).
    // disabled: the lock of before, frame by frame.
    MarginSettings margin;

    int64_t targetStepNs = 250'000;
    double gain = 0.1;               // share of the estimated error corrected in one frame
    // Locked (v3), the loop is slower: fineGain for an error up to fineErrorNs, and gain for the part above it (the step
    // is continuous in the error; at 1.7 ms it is the full 0.1 ms). The median of 31 reports wobbles by a few tenths of
    // a millisecond with a Mac pipeline that has a tail: 0.1 of it each frame moved the grid by as much (simulation:
    // RMS 0.21 ms around its 2 s mean, 0.13 with 0.03). A wake ramp of 2.9 ms/s still needs only about 1 ms of error.
    // Acquiring, the gain is 0.1 throughout, as before.
    double fineGain = 0.03;
    int64_t fineErrorNs = 1'000'000;
    int64_t patienceNs = 500'000'000; // v3f: when a lock breaks, at most fineGain x fineError per frame this long
    int64_t fastAfterTargetNs = 500'000'000; // after the target changed, the full gain for this long: a raise is judged
                                             // by the misses of the next 4 s, which the slow loop would spoil
    int64_t maxStepNs = 100'000;     // per frame
    size_t window = 31;              // reports in the median
    size_t minReports = 8;           // before the first move
    int64_t staleNs = 500'000'000;   // no move when the newest report is older
    int64_t forgetNs = 3'000'000'000; // the reports are dropped after this long without new ones
    double periodTolerance = 0.005;  // relative difference of the display periods that is still accepted
    // Locked, with hysteresis (v3): |median error| below lockedNs enters, above unlockedNs leaves. Between the two the
    // state stays what it was. The median of 31 reports steps by about 0.5 ms when the Mac's pipeline changes its
    // median and by 0.25 ms with the target, and a Mac pipeline with a tail (sd 1 ms) adds a standard error of about
    // 0.2 ms: with a single threshold of 0.5 ms most seconds flipped out of "locked", which reset the 2 s that the
    // no_lock reference, the slide windows and the trust in a lock need. 1 ms is twice the steps; it is fixed, not a
    // multiple of the reports' spread, so that noisy reports cannot widen it (a peer that sends noise would otherwise
    // look locked at a larger error).
    int64_t lockedNs = 500'000;
    int64_t unlockedNs = 1'000'000;
    size_t repeatWindow = 360;       // reports over which misses are counted (4 s at 90 Hz: a raise is judged on as many)
    double raiseRepeatShare = 0.04;  // more repeated refreshes than this, locked: target up by one step
    double lowerRepeatShare = 0.01;  // fewer: target down by one step
    uint32_t freezeRefreshes = 10;   // a longer gap is a freeze or a slow app, not a matter of phase
    int64_t adaptEveryNs = 5'000'000'000;  // between lowerings
    int64_t raiseEveryNs = 2'000'000'000;  // between raises: from 1 to 5 ms in about 30 s
    // A raise must pay: the misses (a period each) must fall by at least the step it adds to every picture's wait, or
    // it is undone and no raise is tried for raiseBlockNs. So a long decoder tail does not buy a few % of repeats with
    // milliseconds of wait, while a picture usable only some time after its stamp (all of them missing) does climb.
    int64_t raiseBlockNs = 60'000'000'000;
    // Locked, a picture waits what the reports say it waited and a repeated refresh costs a period; unlocked, what it
    // needs after its stamp, half a period, and the misses the pipeline's jitter makes (both estimated from the
    // reports). Locked worse than that for worseAfterNs, once raising cannot help (at maxTargetNs, or raises blocked):
    // give up (reason repeats).
    double freeMissShare = 0.03;  // at least (the share is estimated from the reports' jitter, see AdaptTarget)
    double marginQuantile = 0.02; // of the on-time waits in the window: what a picture needs after its stamp
    double lagSkippedShare = 0.5; // more of the reports skipped a wake: raise by two steps at once, without a trial
    int64_t worseAfterNs = 10'000'000'000;
    // Locked must cost less than free running by this much, or it counts as worse: the window's estimates are noisy
    // (review of pl3d: the locked side read 0.6 ms low on average, up to 2.9 ms in a noisy pipeline), and a lock that
    // saves less than this is not worth its moves. Over 5 seeds of 24 pipelines: the excess over the better of locked
    // and free 0.053 -> 0.026 ms, no lock given up that saved more (r4 sweep).
    int64_t keepMarginNs = 250'000;
    // Giving up (see above).
    double noLockPeriods = 0.75;             // moved this many periods since last locked
    double noLockPpm = 200.0;                // + this much of the time locked since (v3f: what DriftNs leaves out),
    double noLockCap = 0.125;                // at most this many periods (v3f)
    int64_t slideWindowNs = 10'000'000'000;  // locked this long, but moved more than slideLimitNs in that time
    int64_t slideLimitNs = 5'000'000;
    int64_t fastSlideWindowNs = 2'000'000'000; // the same over a shorter time
    int64_t fastSlideLimitNs = 3'000'000;
    // A steady slide while locked (v3, review SF1): the offset moved more than slowSlideStepNs in the same direction in
    // each of slowSlideSeconds consecutive locked seconds. 600 ppm, held for 5 s: no clock, and more than a target raise
    // (0.25 ms per 2 s at most) and the drift (200 ppm) together. Simulated real headsets (Mac pipeline tail, median
    // steps, sd up to 1.6 ms, +-150 ppm, 600 s, 90 and 120 Hz) did it for at most 4 seconds in a row. A stuck stamp near
    // the target slides 0.75-3 ms every second with the slower locked loop (D): under the 3 ms in 2 s above, so before
    // this rule only the 10 s window caught it, after 10-12 ms per retry.
    int64_t slowSlideStepNs = 600'000;
    int slowSlideSeconds = 5;
    double budgetPeriods = 1.0;              // |moves since the anchor| <= budgetPeriods x period + budgetPpm x elapsed
    double budgetPpm = 200.0;
    int64_t retryAfterNs = 30'000'000'000;   // first wait after giving up; doubles up to maxRetryAfterNs
    int64_t maxRetryAfterNs = 300'000'000'000;
    int64_t trustAfterNs = 60'000'000'000;   // locked this long: the wait is back to retryAfterNs
    // Start-up hold (see above).
    int64_t holdFlatNs = 2'000'000'000;      // the reports' phase flat this long ends the hold
    int64_t holdMaxNs = 12'000'000'000;      // at the latest this long after the first report
    int64_t holdFlatBandNs = 1'000'000;      // flat: the median phase stays within a band this wide
    // The reports' phase moves at most this in the hold, the grid half a period more: the wake ramp (up to 8 ms), 150 ppm
    // of drift (1.8 ms in 12 s), the Mac pipeline's median wandering (up to 1 ms) and the median's own noise.
    int64_t holdAllowanceNs = 12'000'000;
    // Wake lead (see above).
    double leadDiscountPeriods = 1.0;        // the most the leads explain, around their value at the grid's first anchor
    int64_t leadChangeNs = 1'000'000;        // a change of the median lead by more than this starts a hold
    // Between the end of a hold and a hold for the lead: longer than the slide window + its 2 s (review SF2), so that a
    // peer that flips its lead cannot keep the slide windows from ever filling.
    int64_t leadHoldGapNs = 15'000'000'000;
    int64_t alignSettleNs = 2'000'000'000;   // after a lead change, locked this long: the explained move is settled
    int64_t alignLookbackNs = 1'000'000'000; // the reference for aligning it: the grid this long before the change
    int64_t alignTransientNs = 1'000'000'000; // after a lead change, no_lock and slide judge the smaller of the plain
                                              // and the adjusted move for this long (see Guard)
    // A shift by whole periods is taken also when the grid's own move matches the explained move after it to within
    // this much (v3f, see AlignExplained): the lock's lag behind a step and the median's noise are well under it.
    int64_t alignMatchNs = 1'500'000;
};

struct Report
{
    int64_t presentationTimeNs = 0;  // the Mac's clock: when the frame was submitted (echoed by the headset)
    int64_t decodedBeforeWakeNs = 0; // the headset's clock
    int64_t displayPeriodNs = 0;     // the headset's display period
    uint32_t refreshes = 1;          // refreshes since the previous new picture, this one included: 2 = one repeat
    int64_t wakeLeadNs = 0;          // the headset's clock: predicted display time - wake, of the same refresh; 0 unknown
};

enum class State
{
    NoData,         // never any usable report, or none for forgetNs
    Holding,        // reports, but too few or too old: no move
    Acquiring,      // moving towards the target
    Locked,         // within lockedNs of the target, and not more than unlockedNs off since
    PeriodMismatch, // the newest reports have another display period than the Mac's grid
    GaveUp,         // the reports did not follow the moves: the grid is held until the retry
};

enum class GiveUpReason
{
    None,
    NoLock,
    Slide,
    Budget,
    Repeats, // the misses cost more than the lock saves: worse than unlocked
};

const char* GiveUpReasonName(GiveUpReason reason);

enum class HoldKind
{
    Start, // after the grid was seeded
    Lead,  // the headset's wake lead changed
};

const char* StateName(State state);

// What happened since the last TakeStats().
struct Stats
{
    State state = State::NoData;
    uint32_t reports = 0;          // received
    uint32_t used = 0;             // matched to a frame of the grid
    uint32_t unmatched = 0;        // frame too old or from before a grid reset
    uint32_t periodMismatches = 0;
    uint32_t invalid = 0;          // out of bounds
    uint32_t frames = 0;
    uint32_t lateReports = 0;      // decoded after the wake-up it was aimed at (shown one refresh later)
    uint32_t refreshes = 0;        // refreshes that the used reports cover
    uint32_t repeatedRefreshes = 0; // of these, the ones without a new picture
    uint32_t unsentRepeats = 0;     // of these, the ones for which the Mac sent no frame (see Controller::NoteSent)
    uint32_t skippedWakes = 0;     // reports decoded a whole period or more before their wake: the picture was not
                                   // usable at the first wake after its stamp (it is usable only some time later)
    bool errorKnown = false;
    double errorMs = 0.0;          // last median error: positive = decoded earlier than the target
    double errorMinMs = 0.0, errorMaxMs = 0.0; // over the frames
    double targetMs = 0.0;         // the adapted target (without the extra)
    double targetExtraMs = 0.0;    // Settings::targetExtraNs: the lock aims at targetMs + this (adaptive: the margin now)
    bool marginAdaptive = false;   // Settings::margin.enabled
    double marginWantedMs = 0.0;   // adaptive: where the margin is going (targetExtraMs follows at the slew)
    uint32_t marginUps = 0;        // adaptive, in this interval: raises, steps down and misses counted for them
    uint32_t marginDowns = 0;
    uint32_t marginMisses = 0;
    bool targetFixed = false;      // Settings::targetFixed: targetMs does not adapt
    double usableMs = 0.0;         // what a picture needs after its stamp, as the target's adaptation estimates it
    double lockedCostMs = 0.0;     // the repeats give-up's two sides (see AdaptTarget): wait + repeats x period
    double freeCostMs = 0.0;
    double movedMs = 0.0;          // sum of the moves (positive = frames later)
    double offsetMs = 0.0;         // all moves since the grid was seeded
    uint32_t gaveUp = 0;           // times the lock gave up
    GiveUpReason lastGiveUp = GiveUpReason::None; // the reason of the latest give-up, ever
    int64_t retryAtNs = 0;         // GaveUp: frame time of the next try (the caller's clock)
    bool holding = false;          // in a hold: no_lock and slide not checked
    HoldKind holdKind = HoldKind::Start;
    uint32_t invalidLeads = 0;     // wake leads out of bounds (the reports were used without them)
    uint32_t leadAlignments = 0;   // explained move shifted by whole periods to the grid's move (AlignExplained)
    bool leadKnown = false;
    double leadMs = 0.0;           // median wake lead
    double explainedMs = 0.0;      // the grid's move that the leads explain (positive = frames later)
};

// Wraps x into [-period/2, period/2).
int64_t Wrap(int64_t x, int64_t period);

class Controller
{
public:
    explicit Controller(Settings settings = {});

    // Any thread (the control receive thread). Invalid reports are counted and dropped.
    void Push(const Report& report);

    // Any thread (the encoder's): a frame with this presentationTimeNs went to the headset. Once any is noted, a
    // repeated refresh for which the Mac sent no frame (the app did not submit one, or the encoder dropped it) is no
    // miss of the lock's (see Use). sentNs (the Mac's steady clock when it was sent, 0 unknown) and keyframe are for the
    // adaptive margin (Settings::margin): the Mac's work on the frame and whether a miss of it is the margin's matter.
    void NoteSent(int64_t presentationTimeNs, int64_t sentNs = 0, bool keyframe = false);

    // Pacing thread, once per frame, right after the wait for the deadline: frameNs is the time of this frame (the Mac's
    // steady clock), periodNs the grid's period. Returns the time to add to the next deadline, in [-maxStep, maxStep].
    int64_t OnFrame(int64_t frameNs, int64_t periodNs);

    // Pacing thread: the grid was seeded anew (first frame, another period, a hitch). What is known is about the old grid.
    void ResetGrid();

    // Any thread: a new connection. Its headset wakes at another phase, so the reports so far count no more. The grid,
    // its moves, the budget's anchor and a give-up with its retry wait stay.
    void ForgetReports() { forgetReports_.store(true, std::memory_order_release); }

    // Pacing thread.
    Stats TakeStats();
    State CurrentState() const { return state_; }
    int64_t TargetNs() const { return targetNs_; }
    // What the median decodedBeforeWake is steered to: the adapted target plus Settings::targetExtraNs.
    int64_t AimNs() const { return targetNs_ + extraNs_; }
    // The settings as the controller uses them (clamped). Fixed after construction: any thread.
    const Settings& GetSettings() const { return settings_; }
    // The margin the controller started with (the extra, or with Settings::margin the start of the adaptive one).
    int64_t MarginStartNs() const { return marginStartNs_; }
    // Lab (Settings::margin): the margin the grid aims at now (the fixed extra when not adaptive), and the summary of the
    // adaptive margin: time spent at each margin (buckets of kMarginBucketNs from 0) since the start, and its counters.
    int64_t ExtraNs() const { return extraNs_; }
    static constexpr int64_t kMarginBucketNs = 250'000;
    static constexpr size_t kMarginBuckets = MarginSettings::kMaxMarginNs / kMarginBucketNs + 1;
    struct MarginSummary
    {
        bool enabled = false;
        int64_t appliedNs = 0;
        int64_t wantedNs = 0;
        MarginController::Counters totals;
        std::array<int64_t, kMarginBuckets> timeNs = {}; // time with the applied margin in [i, i + 1) x bucket
        int64_t marginMoveNs = 0; // the grid's moves made by margin changes since it was seeded (negative = earlier)
    };
    MarginSummary GetMarginSummary() const;
    // The guard's references, for tests: the budget's anchor and the no_lock reference (both less the explained move).
    struct GuardReferences
    {
        int64_t anchorNs = 0;
        int64_t anchorOffsetNs = 0;
        bool noLockValid = false;
        int64_t noLockOffsetNs = 0;
    };
    GuardReferences References() const
    {
        return {anchorNs_, anchorOffsetNs_, unlockedSinceValid_, unlockedSinceOffsetNs_};
    }
    int64_t OffsetNs() const { return offsetNs_; }
    int64_t ExplainedNs() const { return explainedNs_; }
    uint32_t GiveUps() const { return giveUps_; }
    bool InHold() const { return holdActive_; }
    // No raise on trial or blocked, no "worse" timer running: true in GaveUp, so that a retry starts clean (tests).
    bool AdaptationIdle() const { return !raiseOnTrial_ && worseSinceNs_ == 0 && raiseBlockedUntilNs_ == 0; }

private:
    struct HistoryEntry
    {
        int64_t frameNs = 0;
        int64_t offsetNs = 0; // sum of the moves before this frame
        int64_t explainedNs = 0;
        int64_t marginMoveNs = 0; // the moves the adaptive margin made before this frame (in the grid, not in offsetNs)
    };
    struct Phase
    {
        int64_t valueNs = 0;  // decodedBeforeWake + offset of its frame: decodedBeforeWake if the grid had never moved
        int64_t arrivedNs = 0;
    };

    bool OffsetAt(int64_t timeNs, int64_t* offsetNs) const;
    double StepFor(int64_t errorNs, bool locked) const; // before the clamp to maxStepNs
    bool AdjustedOffsetAt(int64_t timeNs, int64_t* adjustedNs) const; // offset less what the leads explained then
    const HistoryEntry* HistoryAt(int64_t timeNs) const; // the newest frame that began at or before timeNs
    void ForgetLeads(bool carry);
    void UpdateLead(int64_t periodNs);
    void StartHold(HoldKind kind, int64_t frameNs);
    void AlignExplained(int64_t frameNs, int64_t periodNs);
    void Use(const Report& report, int64_t nowNs, int64_t periodNs);
    // Adaptive margin: what kind of miss a report of presentationTimeNs is (its culprits: the frames sent after the
    // picture shown before, previousShownNs, up to it).
    MissKind ClassifyMarginMiss(int64_t presentationTimeNs, int64_t previousShownNs);
    // Returns true when the lock gave up.
    bool AdaptTarget(int64_t nowNs, int64_t periodNs);
    // Returns true when the step must not be made (and the lock gave up).
    bool Guard(int64_t frameNs, int64_t periodNs, int64_t nextOffsetNs, bool locked);
    int64_t DriftNs(int64_t frameNs, int64_t periodNs) const;
    void GiveUp(GiveUpReason reason, int64_t frameNs);
    void ResetGuard();
    // Start-up hold: follows the reports' median phase, ends the hold when it has been flat (or after holdMax).
    // Returns true when the lock gave up (the phase moved by more than holdAllowance).
    bool TrackHold(int64_t frameNs, int64_t phaseNs, int64_t periodNs);

    Settings settings_;

    std::atomic<bool> forgetReports_{false};
    std::mutex pendingMutex_;
    std::vector<Report> pending_;     // guarded
    uint32_t pendingInvalid_ = 0;     // guarded
    uint32_t pendingInvalidLeads_ = 0; // guarded
    std::vector<Report> draining_;    // pacing thread
    struct Sent
    {
        int64_t stampNs = 0;  // presentationTimeNs
        int64_t sentNs = 0;   // 0: not known
        bool keyframe = false;
        int64_t workNs = -1;  // adaptive margin: sent - the start of its grid frame (-1: not known)
    };
    std::vector<Sent> pendingSent_; // guarded: NoteSent
    std::vector<Sent> drainingSent_; // pacing thread

    // Pacing thread from here on.
    static constexpr size_t kHistory = 2048; // 23 s at 90 Hz, 17 s at 120 Hz: more than the slide window
    std::array<HistoryEntry, kHistory> history_ = {};
    size_t historyCount_ = 0;
    size_t historyNext_ = 0;
    int64_t offsetNs_ = 0;

    std::vector<Phase> phases_; // ring of settings_.window
    size_t phaseNext_ = 0;
    int64_t newestArrivalNs_ = 0;
    std::vector<uint32_t> repeats_; // refreshes of each report, ring of settings_.repeatWindow (0: a freeze, not counted)
    std::vector<uint8_t> skipped_;  // 1: that report skipped a wake (see Stats::skippedWakes)
    std::vector<int64_t> margins_;  // each report's decodedBeforeWake (see AdaptTarget)
    std::vector<int64_t> marginScratch_;
    std::vector<int64_t> lateScratch_;
    // NoteSent: the newest frames sent, oldest first, and the newest used report's presentation time.
    static constexpr size_t kSent = 256; // 2 s at 120 Hz: more than a report's way back
    std::array<Sent, kSent> sent_ = {};
    std::vector<int64_t> workScratch_;  // adaptive margin: the median work
    size_t sentNext_ = 0;
    size_t sentCount_ = 0;
    int64_t lastShownNs_ = 0;           // 0: none since the reports were forgotten
    size_t repeatNext_ = 0;
    size_t repeatCount_ = 0;
    int64_t lastAdaptNs_ = 0;
    int64_t fastUntilNs_ = 0;        // the full gain until then (a new target)
    int64_t worseSinceNs_ = 0;       // 0: not worse than unlocked
    bool raiseOnTrial_ = false;      // the last change was a raise, not judged yet
    double shareBeforeRaise_ = 0.0;
    int64_t raiseBlockedUntilNs_ = 0;
    bool raiseRetried_ = false;      // the one extra trial before a repeats give-up was used (see AdaptTarget)
    int64_t targetNs_ = 0;
    int64_t lastMismatchNs_ = 0;
    State state_ = State::NoData;
    // Guard (pacing thread).
    int64_t anchorNs_ = 0;           // 0: set at the next move
    int64_t anchorOffsetNs_ = 0;
    bool unlockedSinceValid_ = false;
    int64_t unlockedSinceOffsetNs_ = 0; // offset when the lock last held for fastSlideWindowNs
    int64_t unlockedSinceRawNs_ = 0;
    int64_t noLockLockedNs_ = 0;     // time locked since that reference (no_lock allows the drift in it)
    int64_t noLockRefNs_ = 0;        // when it was taken (the reported drift moves it from then on)
    double displayPeriodNs_ = 0.0;   // the headset's display period, smoothed
    int64_t unlockedAtNs_ = 0;       // when the last lock broke (0: none since the start or the retry)
    int64_t lockedSinceNs_ = 0;      // 0: not locked
    int64_t slowCheckNs_ = 0;        // steady slide: start of the current second (0: none)
    int64_t slowCheckOffsetNs_ = 0;  // adjusted offset then
    int64_t slowCheckRawNs_ = 0;
    int slowCount_ = 0;              // consecutive seconds with a move > slowSlideStepNs, signed by direction
    bool locked_ = false;            // the locked state with its hysteresis
    int64_t gaveUpUntilNs_ = 0;      // 0: not given up
    int64_t retryWaitNs_ = 0;
    uint32_t giveUps_ = 0;
    GiveUpReason lastGiveUp_ = GiveUpReason::None;
    // Start-up hold (pacing thread).
    bool holdPending_ = true;        // a seeded grid waits for its first report
    bool holdActive_ = false;
    HoldKind holdKind_ = HoldKind::Start;
    int64_t holdEndedNs_ = 0;
    int64_t holdStartNs_ = 0;
    int64_t holdStartOffsetNs_ = 0;
    int64_t holdLockedOffsetNs_ = 0; // offset at the last frame of the hold that was locked
    int64_t holdLockedAdjustedNs_ = 0; // the same, less the explained move
    bool holdPhaseValid_ = false;
    int64_t holdPhaseNs_ = 0;        // the median phase, unwrapped from frame to frame
    int64_t holdFirstPhaseNs_ = 0;
    int64_t holdFirstExplainedNs_ = 0;
    int64_t holdFlatSinceNs_ = 0;
    int64_t holdFlatMinNs_ = 0, holdFlatMaxNs_ = 0;
    // Wake lead (pacing thread).
    std::vector<int64_t> leads_;     // ring of settings_.window
    size_t leadNext_ = 0;
    bool leadKnown_ = false;
    bool alignPending_ = false;      // AlignExplained: the explained move changed; aligned until settled
    int64_t alignRefAdjustedNs_ = 0;
    int64_t alignRefExplainedNs_ = 0;
    int64_t alignLockedSinceNs_ = 0;
    int64_t alignChangedNs_ = 0;     // when the last lead change was seen (0: none)
    int64_t leadMedianNs_ = 0;
    bool leadOriginValid_ = false;
    int64_t leadPreviousNs_ = 0;     // the median lead at the previous update
    int64_t explainedNs_ = 0;        // the grid's move the leads explain since the seed
    int64_t explainedAnchorNs_ = 0;  // explainedNs_ at the grid's first anchor
    bool leadStableValid_ = false;
    int64_t leadStableNs_ = 0;       // the median lead when the last hold ended
    Stats stats_;
    bool statsErrorSeen_ = false;
    // Adaptive margin (pacing thread; see Settings::margin).
    int64_t extraNs_ = 0;            // the margin the lock aims at now: AimNs() = targetNs_ + extraNs_
    int64_t marginStartNs_ = 0;
    int64_t marginMoveNs_ = 0;       // the grid's moves for margin changes since it was seeded: the grid is at
                                     // offsetNs_ + marginMoveNs_ (offsetNs_ is what the guard judges)
    MarginController margin_{MarginSettings{}, 0};
    MarginController::Counters marginTaken_; // the totals at the last TakeStats
    std::array<int64_t, kMarginBuckets> marginTimeNs_ = {};
    int64_t marginLastFrameNs_ = 0;
};

} // namespace oxrsys::phase_lock
