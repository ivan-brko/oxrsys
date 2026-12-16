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

void StartClock::OnRefresh(int64_t displayNs, bool tracked, const Pose& realHead)
{
    if (!tracked)
    {
        steady_ = false;
    }
    else if (!steady_ || HasMoved(steadyHead_, realHead))
    {
        steady_ = true;
        steadySinceNs_ = displayNs;
        steadyHead_ = realHead;
    }
    if (pathStartNs_ == 0 && pictureShown_ && steady_ && displayNs - steadySinceNs_ >= kSteadyNs)
    {
        pathStartNs_ = displayNs;
    }
    if (pathStartNs_ != 0 && measureStartNs_ == 0 &&
        displayNs - pathStartNs_ >= standard_v1::MeasureStartPathTimeNs(warmupS_))
    {
        measureStartNs_ = displayNs;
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
    if (active_ && ClockNs(static_cast<clockid_t>(kEndClockId)) >= endDeadlineNs_)
    {
        RequestEnd(ExitReason::EndTime);
    }
    return endReason_.load() != ExitReason::Unknown;
}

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

void Run::OnRefresh(int64_t displayNs, bool tracked, const Pose& realHead)
{
#if OXRSYS_LAB_MOTION
    const bool moving = startClock_.PathStartNs() != 0;
#endif
    AdvanceStartClock(displayNs, tracked, realHead);
#if OXRSYS_LAB_MOTION
    if (pathOn_ && !moving && startClock_.PathStartNs() != 0)
    {
        startHead_ = realHead;
        recorder_.Event(EventType::PathStart, displayNs);
        LOGI("LAB path starts");
    }
    else if (pathOn_ && moving && !tracked)
    {
        RequestEnd(ExitReason::TrackingLost);
    }
    else if (pathOn_ && moving && HasMoved(startHead_, realHead))
    {
        RequestEnd(ExitReason::HeadsetMoved);
    }
#endif
}

void Run::AdvanceStartClock(int64_t displayNs, bool tracked, const Pose& realHead)
{
    if (!active_)
    {
        return;
    }
    const bool measuring = startClock_.MeasureStartNs() != 0;
    startClock_.OnRefresh(displayNs, tracked, realHead);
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
