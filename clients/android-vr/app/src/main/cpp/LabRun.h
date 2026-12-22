// SPDX-License-Identifier: MPL-2.0
// One lab run: from the order file to the closed record files. Without an accepted order nothing here has any effect and
// the app behaves like a normal OXRSys app, with one tracking sample timed (UseEverydayOptions, LabPerf.h). Design: VRL-4,
// sections 2 and 5.3; order.md of the lab contracts.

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
// Lab word allow3dof: orientation valid and tracked is enough, as a Quest has it after a sleep (3DOF).
inline constexpr uint32_t kOrientationTracked = 5;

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
// The same, with the position only if it counts (both poses had their position tracked); else only 10 degrees.
bool HasMoved(const Pose& from, const Pose& to, bool usePosition);

// Tells a correction of the tracking from a person, in the refreshes after the movement stop was armed. A correction:
// the headset lay still, then within at most 2 refreshes it moved by more than 2 cm per refresh while it turned by
// less than 2 degrees, and then it lay still again. A person who lifts a headset turns it and does not stop within
// 20 ms; a step like this would take far more than 10 g. Seen on a headset on its stand on 19 Dec: 7.7 cm in two
// refreshes, 0.15 degrees, all flags 15.
class JumpDetector
{
public:
    // Once per fully tracked refresh. True when this refresh shows that a correction has ended; from and to are then
    // the poses before it and now.
    bool OnTracked(int64_t displayNs, const Pose& head, Pose* from, Pose* to);
    // A refresh without full tracking: the next pose has no neighbour to compare with.
    void Break() { known_ = false; }
    int LastFrames() const { return lastFrames_; } // refreshes of the last correction

private:
    bool known_ = false;
    int64_t lastNs_ = 0;
    Pose last_;
    int stillFrames_ = 0;       // in a row, up to the last refresh
    int burstFrames_ = 0;       // refreshes that were not still since the last still one; 0: none
    int stillBeforeBurst_ = 0;
    Pose burstFrom_;
    int lastFrames_ = 0;
};

// Finds PathStart and MeasureStart as order.md says. Times are predicted display times.
class StartClock
{
public:
    void SetWarmup(int64_t warmupS) { warmupS_ = warmupS; }
    // With the path on the headset lies still. Without it someone may wear the headset and move.
    void SetMustLieStill(bool mustLieStill) { mustLieStill_ = mustLieStill; }
    // Lab word allow3dof: until the first refresh with a tracked position, steady needs orientation valid and tracked
    // only, and only turns count. That refresh starts the 10 s again; from then on as without the word.
    void SetAllow3dof(bool allow3dof) { threeDofRun_ = allow3dof; }
    // Once per refresh, with the real headset and OpenXR's view state flags. Steady means for 10 s in every refresh:
    // valid, or fully tracked and not moved if the headset must lie still.
    void OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead);
    void OnPictureShown() { pictureShown_ = true; }
    // Before PathStart: the 10 s start again, and the next connection has to show a picture of its own.
    void OnConnectionLost();
    // The reference space has changed: toNew carries a pose of the old space into the new one. Null if the runtime
    // did not say how; the next refresh that counts takes its pose as the reference.
    void Rebase(const Pose* toNew);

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
    bool threeDofRun_ = false;  // allow3dof, and no position tracked yet
    bool threeDofSeen_ = false; // and a refresh counted as tracked without it
    bool pictureShown_ = false;
    bool steady_ = false;
    int64_t steadySinceNs_ = 0;
    Pose steadyHead_;              // at the beginning of the present 10 s, then at the end of the first 10 s
    bool retakeSteadyHead_ = false; // after a change of the reference space without its pose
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
    // Lab word allow3dof (LabPerf.h), at process start after the order.
    void SetAllow3dof(bool allow3dof)
    {
        allow3dof_ = allow3dof;
#if OXRSYS_LAB_MOTION
        threeDofRun_ = allow3dof;
#endif
        startClock_.SetAllow3dof(allow3dof);
    }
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
    // Render thread, from XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING of the space that the head is located in.
    // newOrigin is the new space's origin in the old one, if poseValid. From the first refresh whose display time is
    // at or after changeNs the poses are in the new space, and so the reference poses of the safety stops are carried
    // over then.
    void OnReferenceSpaceChange(int64_t changeNs, bool poseValid, const Pose& newOrigin);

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
    bool allow3dof_ = false;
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
    // After the stop was armed: re-bases startHead_ after a correction of the tracking, and ends the run if there are
    // too many of them.
    void FollowCorrections(int64_t displayNs, bool tracked, const Pose& realHead);
    // allow3dof: the first tracked position in a run that was 3DOF from its start. Before arming the run goes on as
    // without the word. After arming it ends as HeadsetMoved if the position is more than 5 cm from the armed pose's
    // (in 3DOF the runtime holds the last position), else the movement stop is armed again (Rearm).
    void EndThreeDof(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead);
    // allow3dof, armed in 3DOF, from the first refresh with 6DOF until the stop is armed again: the rules of the time
    // before arming, with the turn from the armed pose still a stop. order.md, "6DOF after arming in 3DOF".
    void Rearm(int64_t displayNs, const Pose& realHead);
    // allow3dof: "LAB tracking 3DOF|6DOF: view_state_flags n, changes k", at most once a second.
    void LogTrackingMode(int64_t displayNs, uint32_t viewStateFlags);
    // allow3dof, armed in 3DOF: the turn from the armed pose every 10 s, to measure the drift of the IMU.
    void LogThreeDofDrift(int64_t displayNs, const Pose& realHead);
    // Over 5 cm or 10 degrees from startHead_: ends the run once that has lasted kMovedForNs.
    void CheckLastingMovement(int64_t displayNs, const Pose& realHead);
    void ApplySpaceChange(int64_t displayNs);

    bool pathOn_ = false;
    bool firstHeadKnown_ = false;
    Pose firstHead_;                 // the real headset when it was fully tracked for the first time after the order
    bool stopOnMovement_ = false;
    Pose startHead_;                 // the real headset when it had been steady for the first time
    int64_t notTrackedSinceNs_ = 0;  // display time, while the path moves. 0: fully tracked
    int64_t pathStartLimitNs_ = 0;   // CLOCK_BOOTTIME
    int64_t lastPictureBootNs_ = 0;  // CLOCK_BOOTTIME, of PathStart or of a newer picture
    JumpDetector jumps_;
    int corrections_ = 0;            // since the stop was armed
    double correctionMetres_ = 0.0;  // all of them together
    int64_t movedSinceNs_ = 0;       // display time of the first refresh of the present change over the limit. 0: none
    Change movedFirst_;              // in that refresh
    bool retakeStartHead_ = false;   // after a change of the reference space without its pose
    bool positionTracked_ = false;   // in the present refresh: position valid and tracked
    bool threeDofRun_ = false;       // allow3dof, and no position tracked yet in this run
    bool threeDofSeen_ = false;      // and a refresh counted as tracked without it
    int lastMode_ = 0;               // 3 or 6 for the logs, 0 before the first
    int loggedMode_ = 0;
    int modeChanges_ = 0;
    int64_t modeLoggedNs_ = 0;
    int64_t driftLoggedNs_ = 0;
    bool rearming_ = false;          // allow3dof: 6DOF came after arming in 3DOF, and the stop is not armed again yet
    int64_t rearmSinceNs_ = 0;       // display time of the first refresh with 6DOF, the RearmStart event
    int64_t rearmSteadySinceNs_ = 0; // display time at the beginning of the present steady 6DOF. 0: not steady
    Pose rearmSteadyHead_;           // the real headset then
    Pose rearmFirstHead_;            // the real headset in the first refresh with 6DOF, or the first tracked after a
                                     // change of the reference space without its pose
    bool rearmFirstKnown_ = false;
    int rearmMovements_ = 0;         // how often movement has started the 10 s again
    bool spaceChangePending_ = false;
    int64_t spaceChangeNs_ = 0;
    bool spaceChangePoseValid_ = false;
    Pose spaceChangeOrigin_;
#endif
    Recorder recorder_;
};

// The run of this process.
Run& TheRun();
inline Recorder& Records() { return TheRun().Records(); }

} // namespace lab
