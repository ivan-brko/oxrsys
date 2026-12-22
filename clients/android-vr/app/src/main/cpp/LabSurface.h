// SPDX-License-Identifier: MPL-2.0
// Lab option "surface" (LabPerf.h). The decoder writes its pictures straight into an OpenXR swapchain made with
// XR_KHR_android_surface_swapchain and XR_FB_android_surface_swapchain_create (SYNCHRONOUS | USE_TIMESTAMPS): no image
// reader, nothing drawn by the app. When the compositor composes a refresh it takes the newest picture in the surface's
// queue whose timestamp is not later than that refresh's display time. The app submitted the layer of that refresh
// earlier, with the pose of the picture it expected there.
//
// Each picture goes into the surface timestamped a little before the display time of the tracking sample it was drawn
// with (its lab id), the way ALVR releases its decoder's output (alvr/client_core/src/video_decoder/android.rs, MIT
// licence). With the real Mac that time has passed when the picture comes (the stream takes longer than the client's
// lead), so USE_TIMESTAMPS changes nothing there: the compositor takes the newest picture queued before it composes.
// Only a picture drawn for a later display time would wait.
//
// The surface swapchain is declared at the size of the decoder's pictures, so that a view's imageRect means the same in
// the declared size and in the buffer's. The frame thread makes it (OfferWindow) when a decoder asks for that size
// (AwaitWindow), and never takes away a surface a codec still writes into.
//
// SurfaceLatch keeps the pictures given to the surface and the render poses that came for them:
//   PlanRelease  when a picture goes into the surface, and whether it goes: never while kSurfaceMaxQueued pictures are
//                in the queue that no composition took, so that the synchronous queue cannot make the decoder's output
//                thread wait for a free buffer
//   Expect       which picture the compositor will take for a refresh: the newest one that will be in the queue by then
//                and is due (released, or announced by its render pose and expected after the usual delay)
//   Check        afterwards, which picture it took by the same model; counts whether the submitted pose was its pose
// The model: the compositor takes a picture the latch lead before the display time (kSurfaceLatchLeadNs, or the lab
// option lead=<ms>; an estimate: the Quest's timewarp takes 2.7 ms, persist.oculus.timewarpRenderTime), only for refreshes whose layers the app submitted, and
// retires every older picture that was due then. The counts of Check are this model's, not the compositor's: a real
// latch at another time is not seen in them. What the compositor really did comes from MediaCodec's frame-rendered
// callback where the system has it (Android 13): Rendered, surface_rendered in the report.
// No Android here: lab/tests/lab_test.cpp. All times are steady_clock (CLOCK_MONOTONIC) nanoseconds, display times too:
// the caller converts them from XrTime.

#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

struct ANativeWindow;

namespace lab
{

constexpr int64_t kSurfaceLatchLeadNs = 4'000'000; // the latch lead without the lab option lead=<ms>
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
    int64_t receive_ns = 0;        // its last piece came from the network (0: not known)
    int64_t submit_ns = 0;         // its last piece went into the decoder (0: not known)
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
    uint32_t rendered = 0;     // MediaCodec says the consumer took the picture (frame-rendered callback)
    uint32_t model_shown = 0;  // ... and the model had it shown by a composition
    int64_t rendered_after_release_ns = 0; // longest
};

class SurfaceLatch
{
public:
    // A new surface. xrMinusSteadyNs converts lab ids (XrTime) to steady_clock; without clockKnown no id is used.
    // latchLeadNs: the model's latch, this long before the display time.
    void Start(int64_t xrMinusSteadyNs, bool clockKnown, int64_t latchLeadNs = kSurfaceLatchLeadNs);
    int64_t LatchLeadNs() const;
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
    // MediaCodec's frame-rendered callback (any thread): the consumer took the picture at renderedNs.
    void Rendered(int64_t ptsUs, int64_t renderedNs);

    // The surface's window. A decoder thread asks for one of its pictures' size and waits for it; nullptr when none came
    // in time or the option is off. The frame thread offers one for the size asked for, and may take it away only while
    // no codec writes into it. Every successful Prepare with the window is a producer until its codec is deleted.
    ANativeWindow* AwaitWindow(int32_t width, int32_t height, int64_t timeoutNs);
    // Frame thread: the size asked for, when it is not the window's (true), and whether the window may go now.
    bool WindowWanted(int32_t* width, int32_t* height) const;
    bool MayTakeWindow() const;
    void OfferWindow(ANativeWindow* window, int32_t width, int32_t height);
    // A codec that started writing into the window at nowNs. For a render pose received before that, the delay to its
    // picture's release is learned from nowNs: the picture waited for the codec, not for the stream.
    void ProducerConnected(int64_t nowNs);
    void ProducerDisconnected();
    // A rebuild keeps this window from going while it has no codec in it (false: the option ended or the window is
    // another); ProducerDisconnected ends the hold.
    bool HoldWindow(ANativeWindow* window);

    // "surface_released=N surface_dropped=N surface_match=N surface_mismatch=N surface_none=N surface_ahead=N
    // surface_slow=N surface_call_max_us=N surface_rendered=N surface_rendered_model_shown=N
    // surface_rendered_after_release_max_us=N" since the last report.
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
        bool shown = false; // latched (model)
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
    int64_t latchLeadNs_ = kSurfaceLatchLeadNs;
    std::condition_variable windowChanged_;
    ANativeWindow* window_ = nullptr;
    int32_t windowWidth_ = 0, windowHeight_ = 0;
    int32_t wantedWidth_ = 0, wantedHeight_ = 0;
    int producers_ = 0;
    int64_t producerSinceNs_ = 0; // of the newest codec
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
