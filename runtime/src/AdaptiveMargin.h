// SPDX-License-Identifier: MPL-2.0
// Adaptive pick-up margin for the phase lock (lab, phase_margin_adaptive).
//
// The phase lock aims the median decodedBeforeWake at its target plus an extra margin (phase_margin_extra_us). A larger
// margin turns more Mac hiccups into pictures that are still on time, but every picture waits that much longer on the
// headset: the latency grows by the margin, 1 us per us. The pictures that miss their refresh come in episodes (the
// Mac's slow CPU state, another app's GPU work at 30 Hz, a run of stalls), so this controller keeps the margin small
// while things are clean, widens it quickly when an episode starts and narrows it slowly once it is over.
//
// The signal is the headset's own: a picture shown a refresh later than the one it was aimed at (a repeated refresh for
// which the Mac had sent a frame, a picture decoded after its wake, or one that skipped a wake). The phase lock decides
// what is a miss (PhaseLock Use) and gives it here with the Mac-clock stamp of the frame it is about, and what it knows
// of the culprit (the frames sent since the picture shown before, up to this one):
//   keyframe   one of them was a keyframe: its long decode on the headset is no matter of the margin (keyframe interval
//              and size are tuned on their own). Not counted.
//   unfixable  the Mac's own work on it (grid frame start to sent) exceeded the median by more than fixableExcess: a stall
//              that the max margin would not have covered either. In the 120 Hz runs 75-90 % of the misses were Mac
//              stalls more than 4 ms over the median work (vrl4-evidence handover/analysis/report_extra.txt): counting
//              them kept the margin near its max for a few tenths of a percent. Not counted.
//   fixable    within fixableExcess, or not known (no send times): counted.
//
// Rules (times on the Mac's clock: the frame stamps and the pacing thread's frame times):
//   raise   upMisses misses of frames stamped within the last upWindow: the wanted margin goes up by upStep (at most
//           max). The misses counted are of frames taken with the margin of the moment: after a raise, those of
//           frames stamped before the grid reached the new margin are dropped (they were taken with the old one, and
//           their reports come in for a few dozen ms more). A single miss is not an episode: at 120 Hz with a fixed
//           2-3 ms margin the headset saw about one miss per second, half of them Mac stalls longer than any margin, so
//           a raise per miss would keep the margin at its max.
//   lower   no raise for quiet, and at most downMaxMisses misses in the last downEvery: down by downStep every
//           downEvery, to min.
//   floor   after a raise, the margin it came from failed: for floorHold it is not lowered back to it (it stops a step
//           above). Without this a steady cause (another app's 30 Hz GPU work that needs 2.6 ms) gives a saw tooth:
//           raise, lower in steps until it fails again, a few misses, raise. With it, that costs a few misses per
//           floorHold instead of per (up / down) x downEvery.
//   trial   a raise must pay. Raises during a trial make one chain; once the grid has held the last one for trial, a
//           probe: one step back down (not below the chain's start), and the misses there compared with those at the top
//           over as long a time. At least 1 / keepRatio times as many (and upMisses): back to the top, kept, the probed
//           margin a floor. Not within trial: that step is undone, and the next one down is probed against the probed
//           margin the same way (a background miss can extend a chain past what an episode needs, and the lower steps
//           may still be needed), until a step pays (kept there) or the chain's start. There, no floor, and for
//           revertBlock no raise above it (raises up to it stay allowed, so a step down below a need comes back at
//           once; the steps down go on),
//           doubled after each undone chain up to maxRevertBlock and back to revertBlock after one that paid. Misses at
//           twice the raising rate for two windows (4 x upMisses within 2 x upWindow) lift the block: an episode, not
//           background. No step down during a trial. Misses the margin cannot help (random stalls within fixableExcess but longer than the
//           margin) then cost one trial and probe per block instead of a margin held high.
// The margin the grid has reached (applied) is the phase lock's: it slews to the wanted one at slew per frame.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace oxrsys::phase_lock
{

struct MarginSettings
{
    bool enabled = false;               // false: Settings::targetExtraNs is the margin, fixed (the lock of before)
    int64_t minNs = 1'000'000;          // phase_margin_min_us
    int64_t maxNs = 4'000'000;          // phase_margin_max_us
    int64_t upStepNs = 1'000'000;       // phase_margin_up_us
    uint32_t upMisses = 4;              // phase_margin_up_misses: misses in upWindow that raise it
    int64_t upWindowNs = 500'000'000;   // phase_margin_up_window_ms
    int64_t downStepNs = 100'000;       // phase_margin_down_us
    int64_t downEveryNs = 1'000'000'000; // phase_margin_down_every_ms
    uint32_t downMaxMisses = 2;         // phase_margin_down_max_misses: more in the last downEvery, no step down
    int64_t quietNs = 3'000'000'000;    // phase_margin_quiet_ms: after a raise, no step down for this long
    int64_t floorHoldNs = 30'000'000'000; // phase_margin_floor_hold_ms: not back to a margin that failed for this long
    int64_t slewNs = 100'000;           // phase_margin_slew_us: per frame, at most the lock's max step
    int64_t fixableExcessNs = 4'000'000; // phase_margin_fixable_us: culprit's Mac work over the median; 0: all count
    bool countKeyframes = false;        // phase_margin_count_keyframes
    int64_t trialNs = 5'000'000'000;    // phase_margin_trial_ms (0: no trial)
    double keepRatio = 0.5;             // phase_margin_trial_keep_pct / 100
    int64_t revertBlockNs = 60'000'000'000; // phase_margin_revert_block_ms
    int64_t maxRevertBlockNs = 600'000'000'000;

    static constexpr int64_t kMaxMarginNs = 5'000'000; // as phase_margin_extra_us
};

enum class MissKind
{
    Fixable,   // counted
    Unknown,   // no send times for the culprit: counted
    Unfixable, // the culprit's Mac work exceeded the median by more than fixableExcess
    Keyframe,  // a keyframe among the culprits
};

const char* MissKindName(MissKind kind);

// excessKnown: the culprit's Mac work over the median (excessNs) is known.
MissKind ClassifyMiss(const MarginSettings& settings, bool keyframe, bool excessKnown, int64_t excessNs);

// Clamps the settings into their ranges (min <= max, steps > 0, ...).
MarginSettings Sanitized(MarginSettings settings);

class MarginController
{
public:
    // startNs: the margin to start at (clamped to [min, max]).
    MarginController(const MarginSettings& settings, int64_t startNs);

    // A frame stamped frameStampNs (the Mac's clock) missed its refresh. Only Fixable and Unknown misses count.
    void OnMiss(int64_t frameStampNs, MissKind kind = MissKind::Unknown);

    // Once per frame, nowNs the frame time, appliedNs the margin the grid aims at now. Returns the wanted margin.
    int64_t Update(int64_t nowNs, int64_t appliedNs);

    int64_t WantedNs() const { return wantedNs_; }
    const MarginSettings& GetSettings() const { return settings_; }

    struct Counters
    {
        uint32_t ups = 0;        // raises
        uint32_t downs = 0;      // steps down
        uint32_t misses = 0;     // misses given (OnMiss)
        uint32_t counted = 0;    // of these, the ones counted (taken with the margin of the moment)
        uint32_t floorHolds = 0; // steps down not made because of the floor
        uint32_t saturated = 0;  // raises due at max
        uint32_t unfixable = 0;  // misses not counted: MissKind::Unfixable
        uint32_t keyframes = 0;  // misses not counted: MissKind::Keyframe
        uint32_t unknown = 0;    // of the counted ones, MissKind::Unknown
        uint32_t kept = 0;       // trials: chains that paid
        uint32_t reverts = 0;    // trials: chains undone
        uint32_t blocked = 0;    // raises due while blocked after an undone chain
        uint32_t lifted = 0;     // blocks lifted by an episode
        uint32_t chains = 0;     // chains of raises begun
    };
    const Counters& Totals() const { return totals_; }

private:
    void Prune(int64_t nowNs);
    uint32_t CountSince(int64_t sinceNs) const;
    uint32_t CountBetween(int64_t fromNs, int64_t toNs) const; // stamps in [from, to)

    MarginSettings settings_;
    int64_t wantedNs_ = 0;
    // The misses counted, as frame stamps, oldest first (ring).
    static constexpr size_t kMisses = 512;
    std::array<int64_t, kMisses> misses_ = {};
    size_t missFirst_ = 0;
    size_t missCount_ = 0;
    bool armed_ = true;          // false from a raise until the grid has reached it
    int64_t armedFromNs_ = 0;    // misses of frames stamped before this are not counted
    int64_t lastRaiseNs_ = 0;    // 0: none
    bool started_ = false;
    int64_t lastDownNs_ = 0;
    int64_t floorNs_ = -1;       // the margin a raise came from (-1: none)
    int64_t floorUntilNs_ = 0;
    // Trial (see above).
    enum class Trial
    {
        None,
        Testing, // the grid holds the chain's top margin
        Probing, // back at the chain's start margin, to compare
    };
    Trial trial_ = Trial::None;
    int64_t chainStartMarginNs_ = 0;
    int64_t chainTopNs_ = 0;
    uint32_t chainAfter_ = 0;        // and in the trial at its top
    int64_t raiseBlockedUntilNs_ = 0;
    int64_t raiseCapNs_ = 0;         // while blocked, raises go no higher than this
    int64_t lastBlockedNs_ = 0;
    int64_t revertBlockNs_ = 0;
    Counters totals_;
};

} // namespace oxrsys::phase_lock
