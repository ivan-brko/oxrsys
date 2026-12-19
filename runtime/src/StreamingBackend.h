// SPDX-License-Identifier: MPL-2.0

#pragma once

#include "GraphicsTypes.h"
#include <Protocol.h>
#include <chrono>
#include <string>

class TrackingReceiver;

namespace oxrsys::phase_lock
{
class Controller;
}

namespace lab
{
struct MacFrame;
}

// One backend owns the headset for the lifetime of a running XR session.
class StreamingBackend
{
public:
    virtual ~StreamingBackend() = default;
    virtual void SetGraphicsContext(const GraphicsContext& graphicsContext) = 0;
    virtual bool Start(uint32_t renderWidth, uint32_t renderHeight, uint32_t refreshRateHz) = 0;
    virtual bool Stop(std::chrono::nanoseconds timeout = std::chrono::milliseconds(500)) = 0;
    virtual bool IsClientConnected() const = 0;
    virtual uint32_t GetTargetRefreshRateHz() const = 0;
    virtual std::string GetClientName() const = 0;
    virtual TrackingReceiver* GetTrackingReceiver() = 0;
    virtual bool SendHaptics(const oxr::protocol::HapticsCommand& command) = 0;
    // The phase lock of the frame grid to the headset's refresh (phase_sync), or null if this backend has none. Lives
    // as long as the backend.
    virtual oxrsys::phase_lock::Controller* GetPhaseLock() { return nullptr; }
    // The application read its pose for displayTime (xrLocateViews, after the input update): sample_phase reports it
    // to a client that asks. Must not block; a backend without sample_phase ignores it.
    virtual void NotePoseRead(int64_t displayTime) { (void)displayTime; }
    // labFrame: what the session knows about this frame for the lab records. Null when nothing is
    // recorded.
    virtual void SendFrame(FrameSource frameSource, const float* renderHeadOrientation = nullptr,
                           const float* renderHeadPosition = nullptr,
                           const lab::MacFrame* labFrame = nullptr) = 0;
};
