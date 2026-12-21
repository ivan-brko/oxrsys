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
// what is a miss (PhaseLock Use) and gives it here with the Mac-clock stamp of the frame it is about.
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

    static constexpr int64_t kMaxMarginNs = 5'000'000; // as phase_margin_extra_us
};

// Clamps the settings into their ranges (min <= max, steps > 0, ...).
MarginSettings Sanitized(MarginSettings settings);

class MarginController
{
public:
    // startNs: the margin to start at (clamped to [min, max]).
    MarginController(const MarginSettings& settings, int64_t startNs);

    // A frame stamped frameStampNs (the Mac's clock) missed its refresh.
    void OnMiss(int64_t frameStampNs);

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
    };
    const Counters& Totals() const { return totals_; }

private:
    void Prune(int64_t nowNs);
    uint32_t CountSince(int64_t sinceNs) const;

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
    Counters totals_;
};

} // namespace oxrsys::phase_lock
