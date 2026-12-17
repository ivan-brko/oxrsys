// SPDX-License-Identifier: MPL-2.0

#pragma once

#include "DecoderHealth.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <media/NdkMediaCodec.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>
#include <mutex>
#include <Protocol.h>
#include <thread>
#include <vector>

struct ANativeWindow;
struct AHardwareBuffer;

namespace oxr
{

/**
 * Hardware video decoder using Android MediaCodec.
 *
 * Receives NAL units from the network, feeds them to the hardware decoder,
 * and outputs decoded frames via AImageReader → AHardwareBuffer for zero-copy
 * GPU rendering via EGLImage + GL_TEXTURE_EXTERNAL_OES.
 *
 * CPU-based YUV plane access doesn't work on Quest (Qualcomm UBWC format),
 * so we use the GPU path which handles all proprietary YUV layouts natively.
 */
class VideoDecoder
{
public:
    VideoDecoder() = default;
    ~VideoDecoder();

    // Non-copyable
    VideoDecoder(const VideoDecoder&) = delete;
    VideoDecoder& operator=(const VideoDecoder&) = delete;

    // The decoder keeps decoding a stream whose size changes within maxWidth x maxHeight.
    bool Initialize(uint32_t width, uint32_t height, uint32_t maxWidth, uint32_t maxHeight,
                    protocol::VideoCodec codec);
    void Shutdown();
    // A new codec with the size and codec of the current one, for a decoder that has stopped working. False if none
    // runs or the new one cannot start; the old one is then still there.
    bool Rebuild();
    // What the decoder has done lately, for decoder_health::Evaluate. Any thread.
    decoder_health::State Health() const;

    // Feed an encoded video NAL unit to the decoder. Pieces that are no picture (parameter sets, SEI) are held and go
    // in with the next slice of the same presentation time, in one input buffer; for them it returns true.
    bool SubmitNalUnit(const uint8_t* data, size_t size, int64_t presentationTimeUs,
                       int64_t receiveTimeNs, bool alphaBlend);

    // Decoded frame providing an AHardwareBuffer for GPU rendering
    struct DecodedFrame
    {
        AHardwareBuffer* hardwareBuffer = nullptr;
        int64_t presentationTimeUs = 0;
        uint32_t bufferWidth = 0;
        uint32_t bufferHeight = 0;
        uint32_t bufferStride = 0;
        int32_t cropLeft = 0;
        int32_t cropTop = 0;
        int32_t cropRight = 0;
        int32_t cropBottom = 0;
        int64_t localReceiveTimeNs = 0;
        int64_t localSubmitTimeNs = 0;
        int64_t localAcquireTimeNs = 0;
        uint32_t skippedFramesBeforeAcquire = 0;
        bool alphaBlend = false;
    };

    // Get the next decoded frame (returns false if no frame ready).
    // The AHardwareBuffer remains owned until a successful acquire or ReleaseFrame().
    // beforeReleasePrevious must complete GPU reads of the previous frame.
    bool AcquireFrame(DecodedFrame* outFrame, void (*beforeReleasePrevious)());
    void ReleaseFrame();

    bool IsInitialized() const { return codec_ != nullptr; }
    protocol::VideoCodec GetCodec() const { return activeCodec_; }

    uint32_t GetMaxWidth() const { return maxWidth_; }
    uint32_t GetMaxHeight() const { return maxHeight_; }
    uint32_t GetSkippedFramesBeforeAcquire() const { return skippedFramesBeforeAcquire_.load(); }

private:
    struct PendingFrameMetadata
    {
        int64_t presentationTimeUs = 0;
        int64_t receiveTimeNs = 0;
        int64_t submitTimeNs = 0;
        bool alphaBlend = false;
    };

    // Dequeue all available output buffers and render them to the surface
    uint32_t FlushOutputToSurface(int64_t timeoutUs);
    void OutputThreadMain();
    void RememberSubmittedFrame(int64_t presentationTimeUs, int64_t receiveTimeNs, int64_t submitTimeNs,
                                bool alphaBlend);
    bool ConsumeSubmittedFrameMetadata(int64_t presentationTimeUs, PendingFrameMetadata* outMetadata);
    // An input buffer was refused (code AMEDIACODEC_INFO_TRY_AGAIN_LATER), taken, or a call returned an error.
    void NoteInputRefused(ssize_t code, int64_t nowNs);
    void NoteInputTaken(int64_t nowNs);
    void NoteError(const char* call, ssize_t code);
    void ResetHealth();

    AMediaCodec* codec_ = nullptr;
    protocol::VideoCodec activeCodec_ = protocol::VideoCodec::H265;
    AImageReader* imageReader_ = nullptr;
    ANativeWindow* outputWindow_ = nullptr;     // Owned by AImageReader, do not release
    AImage* currentImage_ = nullptr;
    std::thread outputThread_;
    std::atomic<bool> outputThreadRunning_{false};
    std::atomic<uint32_t> outputFramesReleasedSinceAcquire_{0};

    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t maxWidth_ = 0;
    uint32_t maxHeight_ = 0;
    std::mutex metadataMutex_;
    std::deque<PendingFrameMetadata> pendingFrames_;
    std::atomic<uint32_t> skippedFramesBeforeAcquire_{0};
#if OXRSYS_LAB
    std::atomic<bool> labBufferLogged_{false};
#endif
    // Health of the current codec (decoder_health::State), and what the log has said about it
    std::atomic<bool> failed_{false};
    std::atomic<int64_t> keyframeWithoutOutputNs_{0};
    std::atomic<int64_t> inputRefusedFirstNs_{0};
    std::atomic<int64_t> inputRefusedLastNs_{0};
    std::atomic<uint32_t> inputRefusals_{0};      // since the last input taken
    std::atomic<uint32_t> errorsLogged_{0};
    bool inputTakenOnce_ = false;                 // by this codec; before that the first buffer is waited for
    // Parameter sets and SEI waiting for the slice of their frame (SubmitNalUnit)
    std::vector<uint8_t> heldNals_;
    int64_t heldPresentationTimeUs_ = 0;
};

} // namespace oxr
