// SPDX-License-Identifier: MPL-2.0
// One lab run: from the order file to the closed record files. Without an accepted order nothing here has any effect and
// the app behaves like a normal OXRSys app. Design: VRL-4, sections 2 and 5.3; order.md of the lab contracts.

#pragma once

#include "LabOrder.h"
#include "LabRecorder.h"

#include <lab/lab_motion.h>
#include <atomic>
#include <cstdint>

namespace lab
{

PoseF Record(const Pose& pose);

// OpenXR's view state flags: position and orientation valid, and also tracked.
inline constexpr uint32_t kValid = 3;
inline constexpr uint32_t kFullyTracked = 15;

struct Change
{
    double metres = 0.0;
    double degrees = 0.0;
    // A pose that is not a number counts as more.
    bool IsMoreThan(double metresLimit, double degreesLimit) const
    {
        return !(metres <= metresLimit && degrees <= degreesLimit);
    }
};
Change ChangeOf(const Pose& from, const Pose& to);

// More than 5 cm or 10 degrees.
bool HasMoved(const Pose& from, const Pose& to);

// Finds PathStart and MeasureStart as order.md says. Times are predicted display times.
class StartClock
{
public:
    void SetWarmup(int64_t warmupS) { warmupS_ = warmupS; }
    // With the path on the headset lies still. Without it someone may wear the headset and move.
    void SetMustLieStill(bool mustLieStill) { mustLieStill_ = mustLieStill; }
    // Once per refresh, with the real headset and OpenXR's view state flags. Steady means for 10 s in every refresh:
    // valid, or fully tracked and not moved if the headset must lie still.
    void OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead);
    void OnPictureShown() { pictureShown_ = true; }
    // Before PathStart: the 10 s start again, and the next connection has to show a picture of its own.
    void OnConnectionLost();

    // True from the first time that tracking was steady for 10 s, with or without a connection.
    bool WasSteady() const { return wasSteady_; }
    // How often movement, not lost tracking, has started the 10 s again, and how large the last one was.
    int Movements() const { return movements_; }
    const Change& LastMovement() const { return lastMovement_; }
    int64_t PathStartNs() const { return pathStartNs_; }       // 0: not yet
    int64_t MeasureStartNs() const { return measureStartNs_; } // 0: not yet

private:
    int64_t warmupS_ = 0;
    bool mustLieStill_ = false;
    bool pictureShown_ = false;
    bool steady_ = false;
    int64_t steadySinceNs_ = 0;
    Pose steadyHead_;              // at the beginning of the present 10 s, then at the end of the first 10 s
    int movements_ = 0;
    Change lastMovement_;
    bool wasSteady_ = false;
    bool connectionLost_ = false;  // since the last refresh
    int64_t connectedSinceNs_ = 0; // the refresh after the last lost connection
    int64_t pathStartNs_ = 0;
    int64_t measureStartNs_ = 0;
};

class Run
{
public:
    // At process start, before anything is drawn. filesFolder is ANativeActivity.externalDataPath.
    void TakeOrder(const char* filesFolder);
    bool IsActive() const { return active_; }
    // The decoder fault that the accepted order asks for. None without an order.
    DecoderFault DecoderFaultWanted() const { return decoderFault_; }
    // When the room space is known and before the network starts: writes the file headers.
    void Begin(RoomSpace roomSpace);

    // Main loop, in every pass. True when the app must end. The end time counts sleep too.
    bool MustEnd();
    // The first reason counts. Any thread.
    void RequestEnd(ExitReason reason);
    // As soon as the main loop has ended, before the network stops: its time is the end of the run.
    void RecordExit(ExitReason reasonIfNone);
    // After the network has stopped: writes what is left and closes the files.
    void Finish() { recorder_.Finish(); }

    // Render thread, after xrLocateViews. Flags 0 if it failed. With the path on, also the safety stops.
    void OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead);
    // Render thread, in a refresh that OpenXR does not want drawn. Nothing is located there, so it is not steady.
    void OnRefreshNotDrawn(int64_t displayNs) { AdvanceStartClock(displayNs, 0, {}); }
    // Render thread, when a new picture was given to the compositor.
    void OnPictureShown();
    // Render thread, before the app connects again.
    void OnConnectionLost(int64_t timeNs);
    // Any thread. The event's value is the time when the connection before was lost, 0 for the first one.
    void OnConnected(int64_t timeNs);
    int64_t MeasureStartNs() const { return startClock_.MeasureStartNs(); } // 0: not yet

#if OXRSYS_LAB_MOTION
    // True from the accepted order to the end of the process: the poses are the path's. It stands still at first.
    bool PathOn() const { return pathOn_; }
    bool PathMoves() const { return pathOn_ && startClock_.PathStartNs() != 0; }
    // Negative before PathStart.
    int64_t PathTimeNs(int64_t displayNs) const
    {
        return startClock_.PathStartNs() == 0 ? -1 : displayNs - startClock_.PathStartNs();
    }
#endif

    Recorder& Records() { return recorder_; }

private:
    void AdvanceStartClock(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead);

    bool active_ = false;
    DecoderFault decoderFault_ = DecoderFault::None;
    QuestFileHeader header_;
    int64_t endDeadlineNs_ = 0; // CLOCK_BOOTTIME
    std::atomic<ExitReason> endReason_{ExitReason::Unknown};
    StartClock startClock_;
    std::atomic<int64_t> connectionLostNs_{0}; // until the next connection
#if OXRSYS_LAB_MOTION
    // Safety stops that count time, with the same clock as the end time.
    void CheckPathTimes(int64_t bootNowNs);
    // Safety stops for a headset that someone lifts. Before the stop is armed small tracking corrections are allowed.
    void CheckMovementBeforeArmed(int movementsBefore, bool tracked, const Pose& realHead);
    void EndAsMoved(const char* rule, const Change& change);

    bool pathOn_ = false;
    bool firstHeadKnown_ = false;
    Pose firstHead_;                 // the real headset when it was fully tracked for the first time after the order
    bool stopOnMovement_ = false;
    Pose startHead_;                 // the real headset when it had been steady for the first time
    int64_t notTrackedSinceNs_ = 0;  // display time, while the path moves. 0: fully tracked
    int64_t pathStartLimitNs_ = 0;   // CLOCK_BOOTTIME
    int64_t lastPictureBootNs_ = 0;  // CLOCK_BOOTTIME, of PathStart or of a newer picture
#endif
    Recorder recorder_;
};

// The run of this process.
Run& TheRun();
inline Recorder& Records() { return TheRun().Records(); }

} // namespace lab
