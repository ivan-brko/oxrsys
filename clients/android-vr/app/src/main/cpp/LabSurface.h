// SPDX-License-Identifier: MPL-2.0
// Lab option "surface" (LabPerf.h). The decoder writes its pictures straight into an OpenXR swapchain made with
// XR_KHR_android_surface_swapchain and XR_FB_android_surface_swapchain_create (SYNCHRONOUS | USE_TIMESTAMPS): no image
// reader, nothing drawn by the app. When the compositor composes a refresh it takes the newest picture in the surface's
// queue whose timestamp is not later than that refresh's display time. The app submitted the layer of that refresh
// earlier, with the pose of the picture it expected there.
//
// Each picture goes into the surface at the display time of the tracking sample it was drawn with (its lab id), the way
// ALVR releases its decoder's output (alvr/client_core/src/video_decoder/android.rs, MIT licence): a picture that came
// early waits for its refresh, a late one is taken by the next composition.
//
// SurfaceLatch keeps the pictures given to the surface and the render poses that came for them:
//   PlanRelease  when a picture goes into the surface, and whether it goes: never while kSurfaceMaxQueued pictures are
//                in the queue that no composition took, so that the synchronous queue cannot make the decoder's output
//                thread wait for a free buffer
//   Expect       which picture the compositor will take for a refresh: the newest one that will be in the queue by then
//                and is due (released, or announced by its render pose and expected after the usual delay)
//   Check        afterwards, which picture it took by the same model; counts whether the submitted pose was its pose
// The model: the compositor takes a picture kSurfaceLatchLeadNs before the display time (an estimate: the Quest's
// timewarp takes 2.7 ms, persist.oculus.timewarpRenderTime), only for refreshes whose layers the app submitted, and
// retires every older picture that was due then.
// No Android here: lab/tests/lab_test.cpp. All times are steady_clock (CLOCK_MONOTONIC) nanoseconds, display times too:
// the caller converts them from XrTime.

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace lab
{

constexpr int64_t kSurfaceLatchLeadNs = 4'000'000;
constexpr size_t kSurfaceMaxQueued = 2;
// A picture is due this much before the display time it was drawn for: the compositor's idea of a refresh's display
// time may differ a little from the app's predicted one, and a timestamp a few nanoseconds late would miss the refresh.
// Less than half a refresh at 120 Hz, so that it is never due a refresh early.
constexpr int64_t kSurfaceEarlyNs = 4'000'000;
// A picture's timestamp is never more than this after its release: a wrong id must not hold the queue.
constexpr int64_t kSurfaceMaxAheadNs = 100'000'000;
// An announced picture that has not come this long after it was expected is not expected any more.
constexpr int64_t kSurfaceLateNs = 10'000'000;

struct SurfacePicture
{
    int64_t pts_us = 0;
    int64_t timestamp_ns = 0;      // shown at the earliest for a refresh with this display time
    int64_t release_ns = 0;        // releaseOutputBufferAtTime had returned: in the surface's queue
    int64_t decoder_output_ns = 0; // when the decoder gave it
};

struct SurfaceChoice
{
    bool found = false;
    bool released = false; // false: announced by its render pose, not yet in the queue
    SurfacePicture picture; // pts_us always, the rest once released
    bool has_pose = false;
    float position[3] = {};
    float orientation[4] = {0, 0, 0, 1};
};

struct SurfaceCounts
{
    uint32_t released = 0; // pictures queued to the surface
    uint32_t dropped = 0;  // not queued: kSurfaceMaxQueued pictures were waiting
    uint32_t match = 0;    // refreshes whose submitted pose was that of the picture taken (model)
    uint32_t mismatch = 0; // ... of another picture
    uint32_t none = 0;     // no picture taken yet
    uint32_t ahead = 0;    // refreshes submitted with the pose of a picture not yet released
    uint32_t slow = 0;     // releaseOutputBufferAtTime took longer than 2 ms
    int64_t longest_call_ns = 0;
};

class SurfaceLatch
{
public:
    // A new surface. xrMinusSteadyNs converts lab ids (XrTime) to steady_clock; without clockKnown no id is used.
    void Start(int64_t xrMinusSteadyNs, bool clockKnown);
    void Stop();
    bool IsOn() const;

    // Network thread: the render pose of a picture and its lab id (0: unknown).
    void PoseArrived(int64_t ptsUs, int64_t sampleId, int64_t receivedNs, const float position[3],
                     const float orientation[4]);

    // Decoder output thread. True: release the picture at *timestampNs; false: drop it.
    bool PlanRelease(int64_t ptsUs, int64_t nowNs, int64_t* timestampNs);
    void Released(const SurfacePicture& picture, int64_t callNs);
    void Dropped();
    // The codec that wrote into the surface is taken out: what it queued and no composition took goes with it.
    void ProducerGone();

    // Frame thread.
    SurfaceChoice Expect(int64_t displayNs, int64_t nowNs);
    void Submitted(int64_t displayNs, int64_t ptsUs);
    void Check(int64_t nowNs);
    bool Find(int64_t ptsUs, SurfacePicture* picture) const;
    int64_t NewestReleaseNs() const;
    // The connection is gone: none of its pictures is shown any more.
    void Forget();

    // "surface_released=N surface_dropped=N surface_match=N surface_mismatch=N surface_none=N surface_ahead=N
    // surface_slow=N surface_call_max_us=N" since the last report.
    std::string Report();
    SurfaceCounts Totals() const;

    // A picture in the surface's queue, for the composition model.
    struct Waiting
    {
        int64_t timestamp_ns = 0;
        int64_t release_ns = 0;
        int64_t pts_us = 0;
        size_t index = 0; // in pictures_, or in poses_ for an announced one
    };

private:
    struct Queued
    {
        SurfacePicture picture;
        uint64_t seq = 0;
        bool taken = false; // latched or retired by a composition
        bool gone = false;  // its producer is gone
    };
    struct Pose
    {
        int64_t pts_us = 0;
        int64_t sample_id = 0;
        int64_t received_ns = 0;
        float position[3] = {};
        float orientation[4] = {0, 0, 0, 1};
    };
    struct Submission
    {
        int64_t display_ns = 0;
        int64_t pts_us = 0;
    };

    std::vector<Waiting> WaitingLocked() const;
    void AdvanceLocked(int64_t nowNs);
    const Pose* PoseLocked(int64_t ptsUs) const;
    int64_t TimestampLocked(const Pose* pose, int64_t releaseNs) const;
    void CountLocked(uint32_t SurfaceCounts::*field);

    mutable std::mutex mutex_;
    bool on_ = false;
    bool clockKnown_ = false;
    int64_t xrMinusSteadyNs_ = 0;
    std::deque<Queued> pictures_;
    std::deque<Pose> poses_;
    std::deque<Submission> submissions_;
    uint64_t nextSeq_ = 1;
    uint64_t currentSeq_ = 0; // the picture the compositor shows (model); 0: none
    int64_t currentPtsUs_ = 0;
    bool delayKnown_ = false;
    int64_t delayNs_ = 0;     // render pose received -> picture released, smoothed
    int64_t deviationNs_ = 0; // its smoothed deviation
    SurfaceCounts period_;
    SurfaceCounts total_;
};

SurfaceLatch& Surface();
std::string Describe(const SurfaceCounts& counts);

} // namespace lab
