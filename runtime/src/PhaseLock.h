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

#pragma once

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
    int64_t maxTargetNs = 2'500'000;
    int64_t targetStepNs = 250'000;
    double gain = 0.1;               // share of the estimated error corrected in one frame
    int64_t maxStepNs = 100'000;     // per frame
    size_t window = 31;              // reports in the median
    size_t minReports = 8;           // before the first move
    int64_t staleNs = 500'000'000;   // no move when the newest report is older
    int64_t forgetNs = 3'000'000'000; // the reports are dropped after this long without new ones
    double periodTolerance = 0.005;  // relative difference of the display periods that is still accepted
    int64_t lockedNs = 500'000;      // |median error| below this: locked
    size_t repeatWindow = 90;        // reports over which repeated refreshes are counted
    double raiseRepeatShare = 0.04;  // more repeated refreshes than this, locked: target up by one step
    double lowerRepeatShare = 0.01;  // fewer: target down by one step
    uint32_t freezeRefreshes = 10;   // a longer gap is a freeze or a slow app, not a matter of phase
    int64_t adaptEveryNs = 5'000'000'000;
};

struct Report
{
    int64_t presentationTimeNs = 0;  // the Mac's clock: when the frame was submitted (echoed by the headset)
    int64_t decodedBeforeWakeNs = 0; // the headset's clock
    int64_t displayPeriodNs = 0;     // the headset's display period
    uint32_t refreshes = 1;          // refreshes since the previous new picture, this one included: 2 = one repeat
};

enum class State
{
    NoData,         // never any usable report, or none for forgetNs
    Holding,        // reports, but too few or too old: no move
    Acquiring,      // moving towards the target
    Locked,         // within lockedNs of the target
    PeriodMismatch, // the newest reports have another display period than the Mac's grid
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
    bool errorKnown = false;
    double errorMs = 0.0;          // last median error: positive = decoded earlier than the target
    double errorMinMs = 0.0, errorMaxMs = 0.0; // over the frames
    double targetMs = 0.0;
    double movedMs = 0.0;          // sum of the moves (positive = frames later)
    double offsetMs = 0.0;         // all moves since the grid was seeded
};

// Wraps x into [-period/2, period/2).
int64_t Wrap(int64_t x, int64_t period);

class Controller
{
public:
    explicit Controller(Settings settings = {});

    // Any thread (the control receive thread). Invalid reports are counted and dropped.
    void Push(const Report& report);

    // Pacing thread, once per frame, right after the wait for the deadline: frameNs is the time of this frame (the Mac's
    // steady clock), periodNs the grid's period. Returns the time to add to the next deadline, in [-maxStep, maxStep].
    int64_t OnFrame(int64_t frameNs, int64_t periodNs);

    // Pacing thread: the grid was seeded anew (first frame, another period, a hitch). What is known is about the old grid.
    void ResetGrid();

    // Any thread: a new connection. Its headset wakes at another phase, so the reports so far count no more. The grid
    // and its moves stay.
    void ForgetReports() { forgetReports_.store(true, std::memory_order_release); }

    // Pacing thread.
    Stats TakeStats();
    State CurrentState() const { return state_; }
    int64_t TargetNs() const { return targetNs_; }

private:
    struct HistoryEntry
    {
        int64_t frameNs = 0;
        int64_t offsetNs = 0; // sum of the moves before this frame
    };
    struct Phase
    {
        int64_t valueNs = 0;  // decodedBeforeWake + offset of its frame: decodedBeforeWake if the grid had never moved
        int64_t arrivedNs = 0;
    };

    bool OffsetAt(int64_t timeNs, int64_t* offsetNs) const;
    void Use(const Report& report, int64_t nowNs, int64_t periodNs);
    void AdaptTarget(int64_t nowNs);

    Settings settings_;

    std::atomic<bool> forgetReports_{false};
    std::mutex pendingMutex_;
    std::vector<Report> pending_;     // guarded
    uint32_t pendingInvalid_ = 0;     // guarded
    std::vector<Report> draining_;    // pacing thread

    // Pacing thread from here on.
    static constexpr size_t kHistory = 1024; // 11 s at 90 Hz
    std::array<HistoryEntry, kHistory> history_ = {};
    size_t historyCount_ = 0;
    size_t historyNext_ = 0;
    int64_t offsetNs_ = 0;

    std::vector<Phase> phases_; // ring of settings_.window
    size_t phaseNext_ = 0;
    int64_t newestArrivalNs_ = 0;
    std::vector<uint32_t> repeats_; // refreshes of each report, ring of settings_.repeatWindow (0: a freeze, not counted)
    size_t repeatNext_ = 0;
    size_t repeatCount_ = 0;
    int64_t lastAdaptNs_ = 0;
    int64_t targetNs_ = 0;
    int64_t lastMismatchNs_ = 0;
    State state_ = State::NoData;
    Stats stats_;
    bool statsErrorSeen_ = false;
};

} // namespace oxrsys::phase_lock
