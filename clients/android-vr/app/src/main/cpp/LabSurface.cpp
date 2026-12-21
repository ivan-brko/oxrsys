// SPDX-License-Identifier: MPL-2.0

#include "LabSurface.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace lab
{

namespace
{

constexpr size_t kMaxPictures = 64;
constexpr size_t kMaxPoses = 128;
constexpr size_t kMaxSubmissions = 64;
constexpr int64_t kSlowCallNs = 2'000'000;
constexpr int64_t kMaxDelayNs = 500'000'000;

// One composition, as BufferQueue's acquire with a presentation time does it: the queue is first in, first out; the
// front picture is retired while the next one is due, and then taken if it is due itself. A front picture that is not
// due holds the ones behind it. Returns the index taken in queue, or -1.
int Latch(const std::vector<SurfaceLatch::Waiting>& queue, int64_t displayNs, int64_t latchLeadNs, int64_t* retiredUpTo)
{
    const int64_t latchNs = displayNs - latchLeadNs;
    const auto due = [&](const SurfaceLatch::Waiting& w) { return w.timestamp_ns <= displayNs; };
    size_t front = 0;
    size_t size = 0;
    while (size < queue.size() && queue[size].release_ns <= latchNs)
    {
        ++size; // released in order: what came after the latch is not in the queue yet
    }
    while (front + 1 < size && due(queue[front + 1]))
    {
        ++front;
    }
    *retiredUpTo = static_cast<int64_t>(front) - 1;
    if (front < size && due(queue[front]))
    {
        *retiredUpTo = static_cast<int64_t>(front);
        return static_cast<int>(front);
    }
    return -1;
}

} // namespace

void SurfaceLatch::Start(int64_t xrMinusSteadyNs, bool clockKnown, int64_t latchLeadNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    on_ = true;
    latchLeadNs_ = latchLeadNs;
    clockKnown_ = clockKnown;
    xrMinusSteadyNs_ = xrMinusSteadyNs;
    pictures_.clear();
    poses_.clear();
    submissions_.clear();
    currentSeq_ = 0;
    currentPtsUs_ = 0;
    delayKnown_ = false;
    delayNs_ = deviationNs_ = 0;
    producerSinceNs_ = 0;
}

void SurfaceLatch::Stop()
{
    std::lock_guard<std::mutex> lock(mutex_);
    on_ = false;
    window_ = nullptr;
    windowWidth_ = windowHeight_ = 0;
    wantedWidth_ = wantedHeight_ = 0;
    windowChanged_.notify_all();
}

ANativeWindow* SurfaceLatch::AwaitWindow(int32_t width, int32_t height, int64_t timeoutNs)
{
    std::unique_lock<std::mutex> lock(mutex_);
    if (!on_ || width <= 0 || height <= 0)
    {
        return nullptr;
    }
    wantedWidth_ = width;
    wantedHeight_ = height;
    const auto ready = [&] { return !on_ || (window_ != nullptr && windowWidth_ == width && windowHeight_ == height); };
    windowChanged_.wait_for(lock, std::chrono::nanoseconds(timeoutNs), ready);
    return on_ && window_ != nullptr && windowWidth_ == width && windowHeight_ == height ? window_ : nullptr;
}

bool SurfaceLatch::WindowWanted(int32_t* width, int32_t* height) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    *width = wantedWidth_;
    *height = wantedHeight_;
    return on_ && wantedWidth_ > 0 && (window_ == nullptr || wantedWidth_ != windowWidth_ || wantedHeight_ != windowHeight_);
}

bool SurfaceLatch::MayTakeWindow() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return producers_ == 0;
}

void SurfaceLatch::OfferWindow(ANativeWindow* window, int32_t width, int32_t height)
{
    std::lock_guard<std::mutex> lock(mutex_);
    window_ = window;
    windowWidth_ = window != nullptr ? width : 0;
    windowHeight_ = window != nullptr ? height : 0;
    // A new surface has a new queue.
    pictures_.clear();
    submissions_.clear();
    currentSeq_ = 0;
    currentPtsUs_ = 0;
    windowChanged_.notify_all();
}

void SurfaceLatch::ProducerConnected(int64_t nowNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    ++producers_;
    producerSinceNs_ = nowNs;
}

bool SurfaceLatch::HoldWindow(ANativeWindow* window)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!on_ || window == nullptr || window != window_)
    {
        return false;
    }
    ++producers_;
    return true;
}

void SurfaceLatch::ProducerDisconnected()
{
    std::lock_guard<std::mutex> lock(mutex_);
    producers_ = std::max(producers_ - 1, 0);
}

void SurfaceLatch::Rendered(int64_t ptsUs, int64_t renderedNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Queued& queued : pictures_)
    {
        if (queued.picture.pts_us != ptsUs)
        {
            continue;
        }
        CountLocked(&SurfaceCounts::rendered);
        if (queued.shown)
        {
            CountLocked(&SurfaceCounts::model_shown);
        }
        const int64_t after = renderedNs - queued.picture.release_ns;
        period_.rendered_after_release_ns = std::max(period_.rendered_after_release_ns, after);
        total_.rendered_after_release_ns = std::max(total_.rendered_after_release_ns, after);
        return;
    }
}

bool SurfaceLatch::IsOn() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return on_;
}

void SurfaceLatch::PoseArrived(int64_t ptsUs, int64_t sampleId, int64_t receivedNs, const float position[3],
                               const float orientation[4])
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!on_)
    {
        return;
    }
    Pose pose;
    pose.pts_us = ptsUs;
    pose.sample_id = sampleId;
    pose.received_ns = receivedNs;
    std::memcpy(pose.position, position, sizeof(pose.position));
    std::memcpy(pose.orientation, orientation, sizeof(pose.orientation));
    for (Pose& existing : poses_)
    {
        if (existing.pts_us == ptsUs)
        {
            existing = pose;
            return;
        }
    }
    poses_.push_back(pose);
    while (poses_.size() > kMaxPoses)
    {
        poses_.pop_front();
    }
}

const SurfaceLatch::Pose* SurfaceLatch::PoseLocked(int64_t ptsUs) const
{
    for (const Pose& pose : poses_)
    {
        if (pose.pts_us == ptsUs)
        {
            return &pose;
        }
    }
    return nullptr;
}

// A little before the display time the picture was drawn for, where its id says it; else the time it goes into the
// queue.
int64_t SurfaceLatch::TimestampLocked(const Pose* pose, int64_t releaseNs) const
{
    if (pose == nullptr || pose->sample_id == 0 || !clockKnown_)
    {
        return releaseNs;
    }
    return std::min(pose->sample_id - xrMinusSteadyNs_ - kSurfaceEarlyNs, releaseNs + kSurfaceMaxAheadNs);
}

void SurfaceLatch::CountLocked(uint32_t SurfaceCounts::*field)
{
    ++(period_.*field);
    ++(total_.*field);
}


std::vector<SurfaceLatch::Waiting> SurfaceLatch::WaitingLocked() const
{
    std::vector<Waiting> queue;
    for (size_t i = 0; i < pictures_.size(); ++i)
    {
        const Queued& queued = pictures_[i];
        if (!queued.taken && !queued.gone)
        {
            queue.push_back({queued.picture.timestamp_ns, queued.picture.release_ns, queued.picture.pts_us, i});
        }
    }
    return queue;
}

// The compositions whose time has come, in order. Then whether the pose submitted for each refresh was the pose of the
// picture shown.
void SurfaceLatch::AdvanceLocked(int64_t nowNs)
{
    while (!submissions_.empty() && submissions_.front().display_ns - latchLeadNs_ <= nowNs)
    {
        const Submission submission = submissions_.front();
        submissions_.pop_front();
        const std::vector<Waiting> queue = WaitingLocked();
        int64_t retiredUpTo = -1;
        const int taken = Latch(queue, submission.display_ns, latchLeadNs_, &retiredUpTo);
        for (int64_t i = 0; i <= retiredUpTo; ++i)
        {
            pictures_[queue[static_cast<size_t>(i)].index].taken = true;
        }
        if (taken >= 0)
        {
            Queued& shown = pictures_[queue[static_cast<size_t>(taken)].index];
            shown.shown = true;
            currentSeq_ = shown.seq;
            currentPtsUs_ = shown.picture.pts_us;
        }
        if (currentSeq_ == 0)
        {
            CountLocked(&SurfaceCounts::none);
        }
        else
        {
            CountLocked(submission.pts_us == currentPtsUs_ ? &SurfaceCounts::match : &SurfaceCounts::mismatch);
        }
    }
    while (pictures_.size() > kMaxPictures && (pictures_.front().taken || pictures_.front().gone))
    {
        pictures_.pop_front();
    }
}

bool SurfaceLatch::PlanRelease(int64_t ptsUs, int64_t nowNs, int64_t* timestampNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    AdvanceLocked(nowNs);
    const size_t waiting = static_cast<size_t>(
        std::count_if(pictures_.begin(), pictures_.end(), [](const Queued& q) { return !q.taken && !q.gone; }));
    if (waiting >= kSurfaceMaxQueued)
    {
        return false;
    }
    *timestampNs = TimestampLocked(PoseLocked(ptsUs), nowNs);
    return true;
}

void SurfaceLatch::Released(const SurfacePicture& picture, int64_t callNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Queued queued;
    queued.picture = picture;
    queued.seq = nextSeq_++;
    pictures_.push_back(queued);
    CountLocked(&SurfaceCounts::released);
    if (callNs > kSlowCallNs)
    {
        CountLocked(&SurfaceCounts::slow);
    }
    period_.longest_call_ns = std::max(period_.longest_call_ns, callNs);
    total_.longest_call_ns = std::max(total_.longest_call_ns, callNs);
    const Pose* pose = PoseLocked(picture.pts_us);
    if (pose != nullptr && pose->received_ns > 0)
    {
        // From the pose, or from the codec's start for a pose that came before: such a picture waited for the codec,
        // not for the stream.
        const int64_t delay = picture.release_ns - std::max(pose->received_ns, producerSinceNs_);
        if (delay >= 0 && delay < kMaxDelayNs)
        {
            if (!delayKnown_)
            {
                delayKnown_ = true;
                delayNs_ = delay;
            }
            deviationNs_ += (std::abs(delay - delayNs_) - deviationNs_) / 8;
            delayNs_ += (delay - delayNs_) / 8;
        }
    }
}

void SurfaceLatch::Dropped()
{
    std::lock_guard<std::mutex> lock(mutex_);
    CountLocked(&SurfaceCounts::dropped);
}

void SurfaceLatch::ProducerGone()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (Queued& queued : pictures_)
    {
        queued.gone = queued.gone || !queued.taken;
    }
}

SurfaceChoice SurfaceLatch::Expect(int64_t displayNs, int64_t nowNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    AdvanceLocked(nowNs);
    // The queue as the composition of this refresh will find it: what is in it now, and the pictures announced by
    // their render poses, expected after the usual delay (on the late side).
    std::vector<Waiting> queue = WaitingLocked();
    const size_t released = queue.size();
    int64_t newestPtsUs = 0;
    for (const Queued& queued : pictures_)
    {
        newestPtsUs = std::max(newestPtsUs, queued.picture.pts_us);
    }
    if (delayKnown_)
    {
        const int64_t delay = delayNs_ + 2 * deviationNs_;
        for (size_t i = 0; i < poses_.size(); ++i)
        {
            const Pose& pose = poses_[i];
            const int64_t expectedNs = pose.received_ns + delay;
            if (pose.pts_us > newestPtsUs && nowNs <= expectedNs + kSurfaceLateNs &&
                (queue.size() == released || pose.pts_us > queue.back().pts_us))
            {
                queue.push_back({TimestampLocked(&pose, expectedNs), std::max(expectedNs, nowNs), pose.pts_us, i});
            }
        }
    }
    int64_t retiredUpTo = -1;
    const int taken = Latch(queue, displayNs, latchLeadNs_, &retiredUpTo);
    SurfaceChoice choice;
    if (taken >= 0)
    {
        choice.found = true;
        choice.released = static_cast<size_t>(taken) < released;
        if (choice.released)
        {
            choice.picture = pictures_[queue[static_cast<size_t>(taken)].index].picture;
        }
        else
        {
            choice.picture.pts_us = queue[static_cast<size_t>(taken)].pts_us;
            CountLocked(&SurfaceCounts::ahead);
        }
    }
    else
    {
        for (const Queued& queued : pictures_)
        {
            if (queued.seq == currentSeq_)
            {
                choice.found = true;
                choice.released = true;
                choice.picture = queued.picture;
            }
        }
    }
    if (!choice.found)
    {
        return choice;
    }
    if (const Pose* pose = PoseLocked(choice.picture.pts_us))
    {
        choice.has_pose = true;
        std::memcpy(choice.position, pose->position, sizeof(choice.position));
        std::memcpy(choice.orientation, pose->orientation, sizeof(choice.orientation));
    }
    return choice;
}

void SurfaceLatch::Submitted(int64_t displayNs, int64_t ptsUs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    submissions_.push_back({displayNs, ptsUs});
    while (submissions_.size() > kMaxSubmissions)
    {
        submissions_.pop_front();
    }
}

void SurfaceLatch::Check(int64_t nowNs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    AdvanceLocked(nowNs);
}

bool SurfaceLatch::Find(int64_t ptsUs, SurfacePicture* picture) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (const Queued& queued : pictures_)
    {
        if (queued.picture.pts_us == ptsUs)
        {
            *picture = queued.picture;
            return true;
        }
    }
    return false;
}

int64_t SurfaceLatch::NewestReleaseNs() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return pictures_.empty() ? 0 : pictures_.back().picture.release_ns;
}

void SurfaceLatch::Forget()
{
    std::lock_guard<std::mutex> lock(mutex_);
    pictures_.clear();
    poses_.clear();
    submissions_.clear();
    currentSeq_ = 0;
    currentPtsUs_ = 0;
}

std::string Describe(const SurfaceCounts& counts)
{
    char text[384];
    std::snprintf(text, sizeof(text),
                  "surface_released=%u surface_dropped=%u surface_match=%u surface_mismatch=%u surface_none=%u "
                  "surface_ahead=%u surface_slow=%u surface_call_max_us=%lld surface_rendered=%u "
                  "surface_rendered_model_shown=%u surface_rendered_after_release_max_us=%lld",
                  counts.released, counts.dropped, counts.match, counts.mismatch, counts.none, counts.ahead,
                  counts.slow, static_cast<long long>(counts.longest_call_ns / 1000), counts.rendered,
                  counts.model_shown, static_cast<long long>(counts.rendered_after_release_ns / 1000));
    return text;
}

int64_t SurfaceLatch::LatchLeadNs() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return latchLeadNs_;
}

std::string SurfaceLatch::Report()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string text = Describe(period_);
    period_ = {};
    return text;
}

SurfaceCounts SurfaceLatch::Totals() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return total_;
}

SurfaceLatch& Surface()
{
    static SurfaceLatch latch;
    return latch;
}

} // namespace lab
