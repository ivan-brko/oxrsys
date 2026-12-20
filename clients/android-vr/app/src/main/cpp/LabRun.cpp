// SPDX-License-Identifier: MPL-2.0

#include "LabRun.h"
#include "LabCommit.h" // written by the build
#if OXRSYS_LAB_MOTION
#include "LabMotion.h"
#endif
#include "LabOrder.h"

#include <android/log.h>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <string>

#define LOG_TAG "OXRSys-Lab"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace lab
{

namespace
{

constexpr int64_t kSteadyNs = 10000000000;
#if OXRSYS_LAB_MOTION
constexpr int64_t kPathStartLimitNs = 90000000000; // after the order
constexpr int64_t kNoPictureNs = 10000000000;      // while the path moves
constexpr int64_t kTrackingLostNs = 500000000;     // while the path moves
// Before the movement stop is armed: more than this is a person, not a correction of the tracking.
constexpr int kMovementsLimit = 3;
constexpr double kFarMetres = 0.20;
constexpr double kFarDegrees = 30.0;
// After the stop was armed: a change over the limit ends the run only once it has lasted this long, in display time.
// A correction of the tracking is known about 3 refreshes after it began, and is taken out then. A person who lifts the
// headset or puts it on stays over the limit.
constexpr int64_t kMovedForNs = 300000000;
// More corrections than this, or more centimetres in all, are no longer trusted: the run ends as TrackingJump.
constexpr int kCorrectionsLimit = 3;
constexpr double kCorrectionsMetres = 0.20;
#endif
constexpr double kMovedMetres = 0.05;
constexpr double kMovedDegrees = 10.0;
// JumpDetector. Still: under 3 mm and 0.5 degrees from one refresh to the next. A headset on its stand moves by under
// 0.2 mm and 0.1 degrees (19 Dec, 13000 refreshes at 120 Hz).
constexpr double kStillMetres = 0.003;
constexpr double kStillDegrees = 0.5;
constexpr int kStillBefore = 3;      // refreshes in a row
constexpr int kStillAfter = 2;
constexpr int kJumpFramesLimit = 2;
constexpr double kJumpMetresPerFrame = 0.02;
constexpr double kJumpDegreesLimit = 2.0;
constexpr int64_t kNeighbourNs = 20000000; // longer from one refresh to the next is a gap
#if OXRSYS_LAB_MOTION
constexpr int64_t kModeLogNs = 1000000000;   // allow3dof: at most one line a second about 3DOF and 6DOF
constexpr int64_t kDriftLogNs = 10000000000; // and one about the drift every 10 s
// allow3dof, 6DOF after arming in 3DOF: the stop must be armed again within this time, else the run ends as TrackingLost.
// Two movements that start the 10 s again, each just before they are over, and then 10 s, with room to spare.
constexpr int64_t kRearmLimitNs = 45000000000;
#endif

int64_t ClockNs(clockid_t clock)
{
    timespec time = {};
    clock_gettime(clock, &time);
    return static_cast<int64_t>(time.tv_sec) * 1000000000 + time.tv_nsec;
}

template <size_t Size>
void CopyText(char (&to)[Size], const std::string& from)
{
    std::strncpy(to, from.c_str(), Size - 1);
}

} // namespace

PoseF Record(const Pose& pose)
{
    PoseF record;
    ToFloats(pose, record.position, record.orientation);
    return record;
}

Change ChangeOf(const Pose& from, const Pose& to)
{
    const Vec3 way = Add(to.p, Scale(from.p, -1.0));
    const Quat turn = Multiply({-from.q.x, -from.q.y, -from.q.z, from.q.w}, to.q);
    const double angle =
        2.0 * std::atan2(std::sqrt(turn.x * turn.x + turn.y * turn.y + turn.z * turn.z), std::fabs(turn.w));
    return {std::sqrt(way.x * way.x + way.y * way.y + way.z * way.z), angle * 180.0 / 3.14159265358979323846};
}

bool HasMoved(const Pose& from, const Pose& to)
{
    return ChangeOf(from, to).IsMoreThan(kMovedMetres, kMovedDegrees);
}

bool HasMoved(const Pose& from, const Pose& to, bool usePosition)
{
    return usePosition ? HasMoved(from, to) : !(ChangeOf(from, to).degrees <= kMovedDegrees);
}

// --- JumpDetector ---------------------------------------------------------------------------------------------------

bool JumpDetector::OnTracked(int64_t displayNs, const Pose& head, Pose* from, Pose* to)
{
    const Pose before = last_;
    const bool neighbour = known_ && displayNs > lastNs_ && displayNs - lastNs_ <= kNeighbourNs;
    known_ = true;
    last_ = head;
    lastNs_ = displayNs;
    if (!neighbour)
    {
        stillFrames_ = 0;
        burstFrames_ = 0;
        return false;
    }
    const Change step = ChangeOf(before, head);
    if (step.IsMoreThan(kStillMetres, kStillDegrees))
    {
        if (burstFrames_ == 0 || stillFrames_ > 0)
        {
            stillBeforeBurst_ = stillFrames_;
            burstFrom_ = before;
            burstFrames_ = 0;
        }
        ++burstFrames_;
        stillFrames_ = 0;
        return false;
    }
    ++stillFrames_;
    if (burstFrames_ == 0 || stillFrames_ < kStillAfter)
    {
        return false;
    }
    const int frames = burstFrames_;
    burstFrames_ = 0;
    const Change jump = ChangeOf(burstFrom_, head);
    if (stillBeforeBurst_ < kStillBefore || frames > kJumpFramesLimit ||
        !(jump.metres > kJumpMetresPerFrame * frames) || !(jump.degrees < kJumpDegreesLimit))
    {
        return false;
    }
    lastFrames_ = frames;
    *from = burstFrom_;
    *to = head;
    return true;
}

// --- StartClock -----------------------------------------------------------------------------------------------------

void StartClock::OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead)
{
    const bool positionTracked = (viewStateFlags & kFullyTracked) == kFullyTracked;
    if (threeDofRun_ && positionTracked)
    {
        // allow3dof: the first tracked position ends the orientation-only part for good. The 10 s start again from
        // here, with the position, as without the word.
        threeDofRun_ = false;
        if (threeDofSeen_)
        {
            steady_ = false;
            steadyHead_ = realHead;
        }
    }
    const uint32_t needed = threeDofRun_ ? kOrientationTracked : mustLieStill_ ? kFullyTracked : kValid;
    threeDofSeen_ = threeDofSeen_ || (threeDofRun_ && (viewStateFlags & needed) == needed);
    if (retakeSteadyHead_ && (viewStateFlags & needed) == needed)
    {
        retakeSteadyHead_ = false;
        steadyHead_ = realHead;
    }
    if ((viewStateFlags & needed) != needed)
    {
        steady_ = false;
    }
    else if (!steady_ || (mustLieStill_ && HasMoved(steadyHead_, realHead, positionTracked)))
    {
        if (steady_)
        {
            ++movements_;
            lastMovement_ = ChangeOf(steadyHead_, realHead);
            lastMovement_.metres = positionTracked ? lastMovement_.metres : 0.0; // 3DOF: turns only
        }
        steady_ = true;
        steadySinceNs_ = displayNs;
        if (!wasSteady_)
        {
            steadyHead_ = realHead;
        }
    }
    if (connectionLost_)
    {
        connectionLost_ = false;
        connectedSinceNs_ = displayNs;
    }
    const bool steadyNow = steady_ && displayNs - steadySinceNs_ >= kSteadyNs;
    if (steadyNow && !wasSteady_)
    {
        wasSteady_ = true;
        steadyHead_ = realHead; // from now on movement counts from here
    }
    if (pathStartNs_ == 0 && pictureShown_ && steadyNow && displayNs - connectedSinceNs_ >= kSteadyNs)
    {
        pathStartNs_ = displayNs;
    }
    if (pathStartNs_ != 0 && measureStartNs_ == 0 &&
        displayNs - pathStartNs_ >= standard_v1::MeasureStartPathTimeNs(warmupS_))
    {
        measureStartNs_ = displayNs;
    }
}

void StartClock::Rebase(const Pose* toNew)
{
    if (toNew != nullptr)
    {
        steadyHead_ = Compose(*toNew, steadyHead_);
    }
    else
    {
        retakeSteadyHead_ = true;
    }
}

void StartClock::OnConnectionLost()
{
    if (pathStartNs_ == 0)
    {
        pictureShown_ = false;
        connectionLost_ = true;
    }
}

// --- Run ------------------------------------------------------------------------------------------------------------

void Run::TakeOrder(const char* filesFolder)
{
    if (filesFolder == nullptr)
    {
        return;
    }
    const std::string folder = filesFolder;
#if OXRSYS_LAB_MOTION
    const BuiltInPath builtIn = PlayablePath();
#else
    const BuiltInPath builtIn = {};
#endif
    Order order;
    std::string reason;
    const int64_t wallNowS = ClockNs(CLOCK_REALTIME) / 1000000000;
    const int64_t bootNowNs = ClockNs(static_cast<clockid_t>(kEndClockId));
    OrderResult result = lab::TakeOrder((folder + "/lab-order.txt").c_str(), wallNowS, builtIn, &order, &reason);
    if (result == OrderResult::None)
    {
        return;
    }
#if OXRSYS_LAB_MOTION
    pathOn_ = result == OrderResult::Accepted && order.path != "none";
    if (pathOn_ && !PathIsExact())
    {
        result = OrderResult::Refused;
        reason = "this device computes the path differently";
    }
#endif
    if (result == OrderResult::Accepted && !recorder_.Create(folder + "/lab/" + order.runId, &reason))
    {
        result = OrderResult::Refused;
    }
    if (result == OrderResult::Refused)
    {
        LOGE("LAB order refused: %s", reason.c_str());
#if OXRSYS_LAB_MOTION
        pathOn_ = false;
#endif
        return;
    }

    CopyText(header_.common.run_id, order.runId);
    CopyText(header_.common.commit, OXRSYS_LAB_COMMIT);
    CopyText(header_.common.app_id, OXRSYS_ANDROID_APP_ID);
    CopyText(header_.path, order.path);
    CopyText(header_.path_sha256, order.pathSha256);
    endDeadlineNs_ = EndDeadlineNs(bootNowNs, wallNowS, order.endS);
    startClock_.SetWarmup(order.warmupS);
    startClock_.SetMustLieStill(order.path != "none");
#if OXRSYS_LAB_MOTION
    pathStartLimitNs_ = bootNowNs + kPathStartLimitNs;
#endif
    decoderFault_ = order.decoderFault;
    active_ = true;
    LOGI("LAB order accepted: %s", order.runId.c_str());
    if (decoderFault_ != DecoderFault::None)
    {
        LOGI("LAB decoder fault ordered: %s", decoderFault_ == DecoderFault::RefuseFirstInput
                                                   ? "refuse_first_input"
                                                   : "first_keyframe_without_parameters");
    }
}

void Run::Begin(RoomSpace roomSpace)
{
    if (active_)
    {
        header_.room_space = roomSpace;
        recorder_.Start(header_);
    }
}

bool Run::MustEnd()
{
    if (active_)
    {
        const int64_t bootNowNs = ClockNs(static_cast<clockid_t>(kEndClockId));
        if (bootNowNs >= endDeadlineNs_)
        {
            RequestEnd(ExitReason::EndTime);
        }
#if OXRSYS_LAB_MOTION
        CheckPathTimes(bootNowNs);
#endif
    }
    return endReason_.load() != ExitReason::Unknown;
}

#if OXRSYS_LAB_MOTION
void Run::CheckPathTimes(int64_t bootNowNs)
{
    if (!pathOn_ || endReason_.load() != ExitReason::Unknown)
    {
        return;
    }
    if (!PathMoves() && bootNowNs >= pathStartLimitNs_)
    {
        LOGE("LAB path has not started 90 s after the order: no picture on a connection that lasts, or no steady "
             "tracking");
        RequestEnd(ExitReason::Other);
    }
    else if (PathMoves() && bootNowNs - lastPictureBootNs_ >= kNoPictureNs)
    {
        LOGE("LAB no new picture for 10 s while the path moves");
        RequestEnd(ExitReason::StreamLost);
    }
}
#endif

void Run::OnPictureShown()
{
    startClock_.OnPictureShown();
#if OXRSYS_LAB_MOTION
    if (PathMoves())
    {
        lastPictureBootNs_ = ClockNs(static_cast<clockid_t>(kEndClockId));
    }
#endif
}

void Run::OnConnectionLost(int64_t timeNs)
{
    if (active_)
    {
        connectionLostNs_.store(timeNs);
        startClock_.OnConnectionLost();
        LOGI("LAB connection lost");
    }
}

void Run::OnConnected(int64_t timeNs) { recorder_.Event(EventType::Connected, timeNs, connectionLostNs_.exchange(0)); }

void Run::RequestEnd(ExitReason reason)
{
    ExitReason none = ExitReason::Unknown;
    if (active_ && endReason_.compare_exchange_strong(none, reason))
    {
        LOGI("LAB run ends: reason %lld", static_cast<long long>(reason));
    }
}

void Run::RecordExit(ExitReason reasonIfNone)
{
    RequestEnd(reasonIfNone);
    recorder_.Event(EventType::Exit, ClockNs(CLOCK_MONOTONIC), static_cast<int64_t>(endReason_.load()));
}

void Run::OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead)
{
#if OXRSYS_LAB_MOTION
    ApplySpaceChange(displayNs);
    positionTracked_ = (viewStateFlags & kFullyTracked) == kFullyTracked;
    if (threeDofRun_ && positionTracked_)
    {
        EndThreeDof(displayNs, viewStateFlags, realHead);
    }
    // allow3dof, in a run that has been 3DOF from its start: a tracked orientation is enough, and only turns count.
    const bool tracked =
        positionTracked_ || (threeDofRun_ && (viewStateFlags & kOrientationTracked) == kOrientationTracked);
    threeDofSeen_ = threeDofSeen_ || (tracked && !positionTracked_);
    LogTrackingMode(displayNs, viewStateFlags);
    const bool moving = startClock_.PathStartNs() != 0;
    const int movementsBefore = startClock_.Movements();
#endif
    AdvanceStartClock(displayNs, viewStateFlags, realHead);
#if OXRSYS_LAB_MOTION
    if (pathOn_ && !moving && startClock_.PathStartNs() != 0)
    {
        lastPictureBootNs_ = ClockNs(static_cast<clockid_t>(kEndClockId));
        recorder_.Event(EventType::PathStart, displayNs);
        LOGI("LAB path starts");
    }
    if (pathOn_ && stopOnMovement_)
    {
        FollowCorrections(displayNs, tracked, realHead);
    }
    if (pathOn_ && rearming_)
    {
        Rearm(displayNs, realHead);
    }
    if (pathOn_ && !stopOnMovement_)
    {
        // Not before the headset was steady: its tracking may correct itself after the app has started.
        CheckMovementBeforeArmed(movementsBefore, tracked, realHead);
        stopOnMovement_ = startClock_.WasSteady();
        startHead_ = realHead;
    }
    else if (pathOn_ && tracked && HasMoved(startHead_, realHead, positionTracked_ && !rearming_))
    {
        // Also before the path moves: a person who lifts the headset must not be wearing it when it starts.
        CheckLastingMovement(displayNs, realHead);
    }
    else if (tracked)
    {
        movedSinceNs_ = 0;
    }
    if (tracked || !moving)
    {
        notTrackedSinceNs_ = 0;
    }
    else if (notTrackedSinceNs_ == 0)
    {
        notTrackedSinceNs_ = displayNs;
    }
    else if (pathOn_ && displayNs - notTrackedSinceNs_ >= kTrackingLostNs)
    {
        RequestEnd(ExitReason::TrackingLost);
    }
#endif
}

#if OXRSYS_LAB_MOTION
void Run::CheckMovementBeforeArmed(int movementsBefore, bool tracked, const Pose& realHead)
{
    if (!tracked)
    {
        return;
    }
    if (!firstHeadKnown_)
    {
        firstHeadKnown_ = true;
        firstHead_ = realHead;
    }
    Change sinceFirst = ChangeOf(firstHead_, realHead);
    sinceFirst.metres = positionTracked_ ? sinceFirst.metres : 0.0; // 3DOF: turns only
    const Change& last = startClock_.LastMovement();
    if (startClock_.Movements() != movementsBefore)
    {
        LOGI("LAB movement %d before the stop is armed: %.1f cm, %.1f degrees; since the first tracked pose %.1f cm, "
             "%.1f degrees", startClock_.Movements(), last.metres * 100.0, last.degrees, sinceFirst.metres * 100.0,
             sinceFirst.degrees);
    }
    if (sinceFirst.IsMoreThan(kFarMetres, kFarDegrees))
    {
        EndAsMoved("change since the first tracked pose", sinceFirst);
    }
    else if (startClock_.Movements() >= kMovementsLimit)
    {
        EndAsMoved("third movement before the stop was armed", last);
    }
    else if (startClock_.WasSteady())
    {
        LOGI("LAB movement stop armed: since the first tracked pose %.1f cm, %.1f degrees", sinceFirst.metres * 100.0,
             sinceFirst.degrees);
    }
}

void Run::FollowCorrections(int64_t displayNs, bool tracked, const Pose& realHead)
{
    if (!tracked)
    {
        jumps_.Break();
        return;
    }
    if (retakeStartHead_)
    {
        retakeStartHead_ = false;
        startHead_ = realHead;
        movedSinceNs_ = 0;
        LOGI("LAB movement stop armed again at the first fully tracked pose in the new reference space");
    }
    LogThreeDofDrift(displayNs, realHead);
    if (!positionTracked_)
    {
        jumps_.Break(); // corrections are of the position
        return;
    }
    Pose from, to;
    if (!jumps_.OnTracked(displayNs, realHead, &from, &to))
    {
        return;
    }
    const Change jump = ChangeOf(from, to);
    startHead_ = Rebase(to, from, startHead_);
    const Pose shift = Compose(to, Inverse(from));
    startClock_.Rebase(&shift); // the 10 s before PathStart, too
    ++corrections_;
    correctionMetres_ += jump.metres;
    LOGI("LAB pose correction %d: %.1f cm, %.2f degrees within %d refreshes of a headset that lay still; %.1f cm in "
         "all", corrections_, jump.metres * 100.0, jump.degrees, jumps_.LastFrames(), correctionMetres_ * 100.0);
    if (corrections_ > kCorrectionsLimit || correctionMetres_ > kCorrectionsMetres)
    {
        if (endReason_.load() == ExitReason::Unknown)
        {
            LOGE("LAB tracking jumps: %d corrections, %.1f cm in all", corrections_, correctionMetres_ * 100.0);
        }
        RequestEnd(ExitReason::TrackingJump);
    }
}

void Run::EndThreeDof(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead)
{
    threeDofRun_ = false;
    if (!threeDofSeen_)
    {
        return; // 6DOF from the start: as without the word
    }
    if (pathOn_ && stopOnMovement_)
    {
        // Armed with turns only. In 3DOF the runtime held the last position (20 Dec: within 0.1 mm for 278 s), and the
        // first 6DOF position came within 0.4 and 1.6 cm of it. A step of over 5 cm here ends the run at once, but that
        // is only an extra check: no recording shows a known lift followed by 6DOF, and the tracker may go on from the
        // held pose, so a lift in 3DOF need not show as a step. The guard is the window (Rearm): the turn from the armed
        // pose (10 degrees for 300 ms), 20 cm or 30 degrees from the first 6DOF pose, the third movement, and 45 s.
        // order.md, "6DOF after arming in 3DOF".
        const Change change = ChangeOf(startHead_, realHead);
        const bool far = !(change.metres <= kMovedMetres);
        if (endReason_.load() == ExitReason::Unknown)
        {
            LOGI("LAB tracking changed 3DOF->6DOF after arming: view_state_flags %u, %.1f cm and %.1f degrees from the "
                 "armed pose, %s", static_cast<unsigned>(viewStateFlags), change.metres * 100.0, change.degrees,
                 far ? "the run ends" : "the movement stop is armed again after 10 s of steady 6DOF");
        }
        if (far)
        {
            EndAsMoved("position when 6DOF came back after arming in 3DOF", change);
            return;
        }
        rearming_ = true;
        rearmSinceNs_ = displayNs;
        rearmSteadySinceNs_ = 0;
        rearmFirstKnown_ = true;
        rearmFirstHead_ = realHead;
        rearmMovements_ = 0;
        movedSinceNs_ = 0;
        recorder_.Event(EventType::RearmStart, displayNs, std::llround(change.metres * 1e6));
    }
    else
    {
        // Before arming: from here as without the word. StartClock starts its 10 s again itself.
        firstHeadKnown_ = false;
        LOGI("LAB tracking changed 3DOF->6DOF before arming: view_state_flags %u, the 10 s start again",
             static_cast<unsigned>(viewStateFlags));
    }
}

void Run::Rearm(int64_t displayNs, const Pose& realHead)
{
    if (endReason_.load() != ExitReason::Unknown)
    {
        return;
    }
    if (displayNs - rearmSinceNs_ >= kRearmLimitNs)
    {
        LOGE("LAB movement stop not armed again within %lld s of 6DOF after arming in 3DOF: %d movements",
             static_cast<long long>(kRearmLimitNs / 1000000000), rearmMovements_);
        RequestEnd(ExitReason::TrackingLost);
        return;
    }
    if (!positionTracked_)
    {
        rearmSteadySinceNs_ = 0; // a lost position starts the 10 s again; after PathStart 0.5 s of it end the run
        return;
    }
    if (!rearmFirstKnown_)
    {
        rearmFirstKnown_ = true; // after a change of the reference space without its pose
        rearmFirstHead_ = realHead;
    }
    const Change sinceFirst = ChangeOf(rearmFirstHead_, realHead);
    if (sinceFirst.IsMoreThan(kFarMetres, kFarDegrees))
    {
        EndAsMoved("change since the first 6DOF pose after arming in 3DOF", sinceFirst);
        return;
    }
    if (rearmSteadySinceNs_ == 0)
    {
        rearmSteadySinceNs_ = displayNs;
        rearmSteadyHead_ = realHead;
        return;
    }
    if (HasMoved(rearmSteadyHead_, realHead))
    {
        const Change moved = ChangeOf(rearmSteadyHead_, realHead);
        ++rearmMovements_;
        LOGI("LAB movement %d while the stop is armed again: %.1f cm, %.1f degrees; since the first 6DOF pose %.1f cm, "
             "%.1f degrees", rearmMovements_, moved.metres * 100.0, moved.degrees, sinceFirst.metres * 100.0,
             sinceFirst.degrees);
        if (rearmMovements_ >= kMovementsLimit)
        {
            EndAsMoved("third movement while the stop is armed again", moved);
            return;
        }
        rearmSteadySinceNs_ = displayNs;
        rearmSteadyHead_ = realHead;
        return;
    }
    if (displayNs - rearmSteadySinceNs_ < kSteadyNs)
    {
        return;
    }
    rearming_ = false;
    startHead_ = realHead;
    movedSinceNs_ = 0;
    recorder_.Event(EventType::RearmEnd, displayNs, rearmMovements_);
    LOGI("LAB movement stop armed again after 10 s of steady 6DOF, %.1f s after 6DOF came back: %d movements; since "
         "the first 6DOF pose %.1f cm, %.1f degrees", static_cast<double>(displayNs - rearmSinceNs_) / 1e9,
         rearmMovements_, sinceFirst.metres * 100.0, sinceFirst.degrees);
}

void Run::LogTrackingMode(int64_t displayNs, uint32_t viewStateFlags)
{
    if (!allow3dof_ || (viewStateFlags & kOrientationTracked) != kOrientationTracked)
    {
        return;
    }
    const int mode = positionTracked_ ? 6 : 3;
    if (mode != lastMode_)
    {
        ++modeChanges_;
        lastMode_ = mode;
    }
    if (mode != loggedMode_ && (modeLoggedNs_ == 0 || displayNs - modeLoggedNs_ >= kModeLogNs))
    {
        LOGI("LAB tracking %dDOF: view_state_flags %u, changes %d", mode, static_cast<unsigned>(viewStateFlags),
             modeChanges_);
        loggedMode_ = mode;
        modeLoggedNs_ = displayNs;
        modeChanges_ = 0;
    }
}

void Run::LogThreeDofDrift(int64_t displayNs, const Pose& realHead)
{
    if (!threeDofRun_ || positionTracked_)
    {
        return;
    }
    if (driftLoggedNs_ != 0 && displayNs - driftLoggedNs_ < kDriftLogNs)
    {
        return;
    }
    driftLoggedNs_ = displayNs;
    const Quat q = Multiply({-startHead_.q.x, -startHead_.q.y, -startHead_.q.z, startHead_.q.w}, realHead.q);
    const double toDegrees = 180.0 / 3.14159265358979323846;
    const double yaw = std::atan2(2 * (q.w * q.y + q.x * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)) * toDegrees;
    const double pitch = std::asin(std::fmax(-1.0, std::fmin(1.0, 2 * (q.w * q.x - q.y * q.z)))) * toDegrees;
    const double roll = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.x * q.x + q.z * q.z)) * toDegrees;
    LOGI("LAB 3DOF drift: yaw %.2f pitch %.2f roll %.2f deg, %.2f deg in all since the stop was armed", yaw, pitch,
         roll, ChangeOf(startHead_, realHead).degrees);
}

void Run::CheckLastingMovement(int64_t displayNs, const Pose& realHead)
{
    Change change = ChangeOf(startHead_, realHead);
    change.metres = positionTracked_ && !rearming_ ? change.metres : 0.0; // 3DOF, and until armed again: turns only
    if (movedSinceNs_ == 0)
    {
        movedSinceNs_ = displayNs;
        movedFirst_ = change;
    }
    const int64_t forNs = displayNs - movedSinceNs_;
    if (forNs >= kMovedForNs)
    {
        if (endReason_.load() == ExitReason::Unknown)
        {
            LOGE("LAB headset moved, change since the stop was armed: %.1f cm, %.1f degrees, over the limit for %lld "
                 "ms, at the end %.1f cm, %.1f degrees", movedFirst_.metres * 100.0, movedFirst_.degrees,
                 static_cast<long long>(forNs / 1000000), change.metres * 100.0, change.degrees);
        }
        RequestEnd(ExitReason::HeadsetMoved);
    }
}

void Run::ApplySpaceChange(int64_t displayNs)
{
    if (!spaceChangePending_ || displayNs < spaceChangeNs_)
    {
        return;
    }
    spaceChangePending_ = false;
    jumps_.Break();
    movedSinceNs_ = 0;
    rearmSteadySinceNs_ = 0; // re-arming: the 10 s start again, not counted as a movement
    if (spaceChangePoseValid_)
    {
        const Pose toNew = Inverse(spaceChangeOrigin_);
        startHead_ = Compose(toNew, startHead_);
        firstHead_ = Compose(toNew, firstHead_);
        rearmFirstHead_ = Compose(toNew, rearmFirstHead_);
        startClock_.Rebase(&toNew);
        LOGI("LAB reference space changed: reference poses carried over");
    }
    else
    {
        // Taken again from the next fully tracked pose: until then nothing to compare with.
        firstHeadKnown_ = false;
        rearmFirstKnown_ = false;
        retakeStartHead_ = stopOnMovement_;
        startClock_.Rebase(nullptr);
        LOGI("LAB reference space changed: without its pose, reference poses taken again from the next tracked pose");
    }
}

void Run::EndAsMoved(const char* rule, const Change& change)
{
    if (endReason_.load() == ExitReason::Unknown)
    {
        LOGE("LAB headset moved, %s: %.1f cm, %.1f degrees", rule, change.metres * 100.0, change.degrees);
    }
    RequestEnd(ExitReason::HeadsetMoved);
}
#endif

void Run::OnReferenceSpaceChange(int64_t changeNs, bool poseValid, const Pose& newOrigin)
{
    if (!active_)
    {
        return;
    }
    const Change shift = ChangeOf({}, newOrigin);
    LOGI("LAB reference space change pending at %lld: %s %.1f cm, %.1f degrees", static_cast<long long>(changeNs),
         poseValid ? "new origin" : "no pose;", poseValid ? shift.metres * 100.0 : 0.0,
         poseValid ? shift.degrees : 0.0);
#if OXRSYS_LAB_MOTION
    spaceChangePending_ = true;
    spaceChangeNs_ = changeNs;
    spaceChangePoseValid_ = poseValid;
    spaceChangeOrigin_ = newOrigin;
#endif
}

void Run::AdvanceStartClock(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead)
{
    if (!active_)
    {
        return;
    }
    const bool measuring = startClock_.MeasureStartNs() != 0;
    startClock_.OnRefresh(displayNs, viewStateFlags, realHead);
    if (!measuring && startClock_.MeasureStartNs() != 0)
    {
        recorder_.Event(EventType::MeasureStart, displayNs);
        LOGI("LAB measuring starts");
    }
}

Run& TheRun()
{
    static Run run;
    return run;
}

} // namespace lab
