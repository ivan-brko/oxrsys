// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>

// Coalesces client keyframe requests. A client that loses packets asks for an IDR on every
// damaged frame (up to 10 times a second), and every forced IDR is a large frame that can
// cause more loss. One IDR answers all requests that arrive while it is pending and shortly
// after it is sent; a request after that window forces a new one, so real recovery is never
// starved. A client whose decoder could not take the keyframe says so (KEYFRAME_REASON_KEYFRAME_FAILED):
// the keyframe just sent is then no answer, and only a pending one still is.
// Not thread-safe: StreamingServer guards it with a mutex.
namespace oxrsys
{

// Requests within this long after an IDR was sent are answered by that IDR.
constexpr int64_t kKeyframeCoalesceWindowNs =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(200)).count();
// A forced IDR that has not been sent after this long (the encoder dropped the frame, or the
// app stopped submitting) no longer holds requests back.
constexpr int64_t kKeyframePendingTimeoutNs =
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(300)).count();

class KeyframeRequestCoalescer
{
public:
    // A client asked for a keyframe. Returns true when an IDR should be forced. keyframeFailed: the
    // client could not use the last keyframe it received.
    bool OnRequest(int64_t nowNs, bool keyframeFailed = false)
    {
        if (pending_ && nowNs - pendingSinceNs_ < kKeyframePendingTimeoutNs)
        {
            return false;
        }
        if (!keyframeFailed && !pending_ && lastSentNs_ != 0 &&
            nowNs - lastSentNs_ < kKeyframeCoalesceWindowNs)
        {
            return false;
        }
        pending_ = true;
        pendingSinceNs_ = nowNs;
        return true;
    }

    // The server forced an IDR on its own (an encoded P-frame was dropped before it was sent).
    // Requests the same damage provokes coalesce into that IDR.
    void OnForced(int64_t nowNs)
    {
        pending_ = true;
        pendingSinceNs_ = nowNs;
    }

    // Any keyframe was sent, whether forced or periodic.
    void OnKeyframeSent(int64_t nowNs)
    {
        pending_ = false;
        lastSentNs_ = nowNs;
    }

    void Reset() { *this = KeyframeRequestCoalescer(); }

private:
    bool pending_ = false;
    int64_t pendingSinceNs_ = 0;
    int64_t lastSentNs_ = 0;
};

// The first pictures of a stream are all keyframes: the headset's decoder may not be ready for the very first.
constexpr uint32_t kKeyframesAtStart = 5;

// keyframe_interval_sec for this connection. 0 = none by the clock, only when one is needed. That is right only where
// no picture gets lost on the way (USB ADB is TCP); the settings refuse it elsewhere already, and this is for a file
// that changes while a client is connected in another way.
constexpr uint32_t KeyframeIntervalFor(uint32_t configuredSec, bool losslessLink)
{
    return configuredSec == 0 && !losslessLink ? 2 : configuredSec;
}

// Decides for every picture whether the encoder must make it a keyframe, and remembers one that is owed until it has
// really been sent.
// Without keyframes by the clock a forced one that gets lost on the Mac (the encoder drops the picture, or it is not
// sent) would never be made up for: over TCP the headset does not look for gaps, so where the Mac itself left a
// picture out, the headset decodes on with a wrong reference and asks for nothing. Before, the clock healed that
// after 2 s. Not thread-safe: StreamingServer guards it with the coalescer's mutex.
class KeyframePlanner
{
public:
    enum class Why
    {
        No,
        Start,
        Clock,
        Asked, // by the headset, or by the server after it left an encoded picture out
        Owed   // the last forced one was not sent, or a picture was not sent
    };

    // For the next picture that goes to the encoder. intervalSec: KeyframeIntervalFor.
    Why Next(uint32_t frameIndex, int64_t nowNs, bool asked, uint32_t intervalSec, uint32_t refreshHz)
    {
        const Why why = frameIndex < kKeyframesAtStart ? Why::Start
                        : asked                        ? Why::Asked
                        : intervalSec != 0
                            ? (frameIndex % std::max(intervalSec * refreshHz, 1u) == 0 ? Why::Clock : Why::No)
                        : owed_ && nowNs - forcedNs_ >= kKeyframePendingTimeoutNs ? Why::Owed
                                                                                  : Why::No;
        if (why != Why::No)
        {
            owed_ = true;
            frameIndex_ = frameIndex;
            forcedNs_ = nowNs;
        }
        return why;
    }

    void OnKeyframeSent(uint32_t frameIndex)
    {
        // One from before the picture that was forced last does not count: what made that one necessary came after it.
        if (owed_ && static_cast<int32_t>(frameIndex - frameIndex_) >= 0)
        {
            owed_ = false;
        }
    }

    // An encoded picture did not go out, and the encoder does not know: the next picture must be a keyframe. While
    // one is owed already its own time decides, so that a video connection that is not there yet does not get a
    // keyframe for every picture.
    void OnNotSent(uint32_t frameIndex)
    {
        if (!owed_)
        {
            owed_ = true;
            frameIndex_ = frameIndex;
            forcedNs_ = 0; // long ago
        }
    }

    void Reset() { *this = KeyframePlanner(); }

private:
    bool owed_ = false;
    uint32_t frameIndex_ = 0; // of the picture that was forced last
    int64_t forcedNs_ = 0;
};

} // namespace oxrsys
