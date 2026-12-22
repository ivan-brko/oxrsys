// SPDX-License-Identifier: MPL-2.0

#pragma once

#include "Config.h"
#include "PhaseLock.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <utility>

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
    // How long after its own deadline the app came back for this frame; 0 when it waited (the wait's own overshoot is not
    // the app's), and always 0 with keepPhase false.
    std::chrono::nanoseconds late{0};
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
    Next next = {deadline + period};
    if (keepPhase)
    {
        next.late = std::max<std::chrono::nanoseconds>(arrived - deadline, std::chrono::nanoseconds(0));
    }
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

// The grid of a session, and what Session::WaitFrame does with a frame's times: all of it but the waiting itself and the
// log, so that the tests run the steps the session runs. Only the thread that calls xrWaitFrame uses it.
class Pacer
{
public:
    // Whether a frame that arrives now has to wait, until Deadline().
    bool Waits(TimePoint arrived, std::chrono::nanoseconds period) const
    {
        return period_ == period && arrived < deadline_;
    }
    TimePoint Deadline() const { return deadline_; }

    // A frame begins: arrived, began and period as for Advance. Whether a stall leaves the grid its phase, and whether the
    // lock moves the grid, is up to the settings of this moment.
    Next Begin(TimePoint arrived, TimePoint began, std::chrono::nanoseconds period, const ConfigValues& config)
    {
        frame_ = Advance(deadline_, period_, arrived, began, period, config.KeepsGridPhase());
        phaseSync_ = config.phaseSync;
        began_ = began;
        deadline_ = frame_.deadline;
        period_ = period;
        skips_ += frame_.skipped ? 1 : 0;
        return frame_;
    }

    // After Begin, while there is a phase lock: a new grid resets it, and with phase_sync it moves the next deadline by at
    // most 0.1 ms.
    void Steer(phase_lock::Controller& lock)
    {
        if (frame_.seeded)
        {
            lock.ResetGrid();
        }
        if (phaseSync_)
        {
            const std::chrono::nanoseconds now = began_.time_since_epoch();
            deadline_ += std::chrono::nanoseconds(lock.OnFrame(now.count(), period_.count(), frame_.late.count()));
        }
    }

    // Stalls after which the grid kept its phase, since the last call.
    uint32_t TakeSkips() { return std::exchange(skips_, 0); }

private:
    TimePoint deadline_{};               // of the next frame
    std::chrono::nanoseconds period_{0}; // 0: no grid yet
    TimePoint began_{};                  // the frame of the last Begin
    Next frame_;
    bool phaseSync_ = false;             // as set at the last Begin
    uint32_t skips_ = 0;
};

} // namespace oxrsys::frame_grid
