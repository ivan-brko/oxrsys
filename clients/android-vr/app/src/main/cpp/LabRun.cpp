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
#endif
constexpr double kMovedMetres = 0.05;
constexpr double kMovedRadians = 10.0 * 3.14159265358979323846 / 180.0;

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

bool HasMoved(const Pose& from, const Pose& to)
{
    const Vec3 way = Add(to.p, Scale(from.p, -1.0));
    const Quat turn = Multiply({-from.q.x, -from.q.y, -from.q.z, from.q.w}, to.q);
    const double angle =
        2.0 * std::atan2(std::sqrt(turn.x * turn.x + turn.y * turn.y + turn.z * turn.z), std::fabs(turn.w));
    // Written so that a pose that is not a number counts as moved.
    return !(std::sqrt(way.x * way.x + way.y * way.y + way.z * way.z) <= kMovedMetres && angle <= kMovedRadians);
}

// --- StartClock -----------------------------------------------------------------------------------------------------

void StartClock::OnRefresh(int64_t displayNs, uint32_t viewStateFlags, const Pose& realHead)
{
    const uint32_t needed = mustLieStill_ ? kFullyTracked : kValid;
    if ((viewStateFlags & needed) != needed)
    {
        steady_ = false;
    }
    else if (!steady_ || (mustLieStill_ && HasMoved(steadyHead_, realHead)))
    {
        steady_ = true;
        steadySinceNs_ = displayNs;
        steadyHead_ = realHead;
    }
    if (connectionLost_)
    {
        connectionLost_ = false;
        connectedSinceNs_ = displayNs;
    }
    const bool steadyNow = steady_ && displayNs - steadySinceNs_ >= kSteadyNs;
    wasSteady_ = wasSteady_ || steadyNow;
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
    active_ = true;
    LOGI("LAB order accepted: %s", order.runId.c_str());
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
    const bool tracked = (viewStateFlags & kFullyTracked) == kFullyTracked;
    const bool moving = startClock_.PathStartNs() != 0;
#endif
    AdvanceStartClock(displayNs, viewStateFlags, realHead);
#if OXRSYS_LAB_MOTION
    if (pathOn_ && !moving && startClock_.PathStartNs() != 0)
    {
        lastPictureBootNs_ = ClockNs(static_cast<clockid_t>(kEndClockId));
        recorder_.Event(EventType::PathStart, displayNs);
        LOGI("LAB path starts");
    }
    if (pathOn_ && !stopOnMovement_)
    {
        // Not before the headset was steady: its tracking may correct itself after the app has started.
        stopOnMovement_ = startClock_.WasSteady();
        startHead_ = realHead;
    }
    else if (pathOn_ && tracked && HasMoved(startHead_, realHead))
    {
        // Also before the path moves: a person who lifts the headset must not be wearing it when it starts.
        RequestEnd(ExitReason::HeadsetMoved);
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
