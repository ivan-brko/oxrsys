// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>

// frame_threads_time_constraint (lab): the Mach time-constraint policy of the runtime's own threads on the per-frame
// path. Kept apart from the Mach calls so the sizing and the decision can be tested on any platform.
//
// The runtime's threads on that path (StreamingServer):
//   encode      EncodeThread: takes the newest submitted frame from the queue, records the Metal composition (eye
//               copy, overlays, foveation, alpha pack) and commits it; the command buffer's completion hands the
//               slot to VideoToolbox. The compositor and the encoder feed.
//   video_send  VideoSendThread: writes each encoded frame (render pose, NAL units) to the USB ADB TCP socket or
//               the UDP video socket. The send path.
// Not set here: the app's xrWaitFrame and xrEndFrame threads (Session, through the pacing_thread policy), and the
// threads of Metal's completion queue and VideoToolbox's output callback, which belong to those frameworks.
namespace oxrsys::frame_threads
{

struct Timing
{
    std::chrono::nanoseconds period{0};
    std::chrono::nanoseconds computation{0};
    std::chrono::nanoseconds constraint{0};
};

// period = the display period; computation = a quarter of it, room for a keyframe's composition or send (a frame
// needs well under 1 ms of CPU on either thread); constraint = half of it, so that a frame's work is done halfway to
// the next frame. Preemptible: a thread that runs past its computation is demoted by the scheduler, not stalled.
constexpr Timing ForRefresh(uint32_t refreshHz)
{
    const int64_t hz = std::max<uint32_t>(refreshHz, 1u);
    const std::chrono::nanoseconds period{1'000'000'000LL / hz};
    return Timing{period, period / 4, period / 2};
}

// Which refresh rate a thread's policy was last set for (0: not yet).
struct ThreadState
{
    uint32_t appliedHz = 0;
};

// Set the policy (again) when the option is on and the thread has none for this refresh rate yet: on the thread's
// first frame, and when the client's negotiated rate differs from the configured one. Once set for a rate, a
// refused set is not retried until the rate changes.
constexpr bool NeedsApply(const ThreadState& state, bool enabled, uint32_t refreshHz)
{
    return enabled && refreshHz != 0 && state.appliedHz != refreshHz;
}

// The runtime threads this option covers, for the log.
inline constexpr int kRuntimeThreadCount = 2;
inline constexpr const char* kRuntimeThreadNames = "encode,video_send";

} // namespace oxrsys::frame_threads
