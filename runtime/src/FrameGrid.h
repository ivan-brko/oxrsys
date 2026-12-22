// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <chrono>

// The deadlines Session::WaitFrame gives the frames: one every period, whatever the app does. Kept apart from the
// waiting so that it can be tested with a made-up clock.
//
// A stall: the app comes back more than kStallPeriods after the deadline of the frame after this one (a scene that loads).
// The deadlines missed are left out, so that no burst of catch-up frames follows. The headset's display went on with its
// refreshes meanwhile, so the grid keeps its phase: it goes on at its next deadline after now, as if the app had shown
// nothing for some frames, and the phase lock (PhaseLock.h) keeps what it knows.
//
// Not after more than kKeepPhaseMax. The two clocks drift apart: by 35 ppm in the runs of 22 December, by 200 ppm at most
// as far as the phase lock believes (Settings::budgetPpm). At that worst rate 10 s make 2 ms, a quarter of a period at
// 120 Hz, which is as far off as a grid seeded anywhere is on average: beyond it the old phase is no longer sure to be the
// better one. An app that was away that long may also find a headset that was put down and starts anew, which needs the
// start-up hold that only a seeded grid gets.
namespace oxrsys::frame_grid
{

using TimePoint = std::chrono::steady_clock::time_point;

constexpr int kStallPeriods = 2;
constexpr std::chrono::nanoseconds kKeepPhaseMax = std::chrono::seconds(10);

struct Next
{
    TimePoint deadline;                // of the frame after this one
    std::chrono::nanoseconds late{0};  // how long after its own deadline the app came back for this frame (0: it waited)
    bool seeded = false;               // a new grid from here on: what was known about the old one's phase is void
    bool skipped = false;              // a stall: deadlines were left out, the phase is the same
};

// deadline and gridPeriod: the grid so far (gridPeriod 0: none yet). arrived: when the app asked for this frame; began:
// when the frame begins, after the wait for the deadline if there was one. keepPhase false: a stall seeds a new grid.
inline Next Advance(TimePoint deadline, std::chrono::nanoseconds gridPeriod, TimePoint arrived, TimePoint began,
                    std::chrono::nanoseconds period, bool keepPhase)
{
    const Next seeded = {began + period, std::chrono::nanoseconds(0), true, false};
    if (gridPeriod != period)
    {
        return seeded; // the first frame, or the negotiated refresh changed
    }
    Next next = {deadline + period, std::max<std::chrono::nanoseconds>(arrived - deadline, std::chrono::nanoseconds(0))};
    const std::chrono::nanoseconds behind = began - next.deadline;
    if (behind > kStallPeriods * period)
    {
        if (!keepPhase || behind > kKeepPhaseMax)
        {
            return seeded;
        }
        next.deadline += (behind / period + 1) * period; // the first one after began
        next.late = began - deadline; // also when the app was in time and the Mac woke it that late
        next.skipped = true;
    }
    return next;
}

} // namespace oxrsys::frame_grid
