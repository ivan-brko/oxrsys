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
#include <string>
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

    // A new codec with the size and codec of the current one, for a decoder that has stopped working. In steps, so that
    // the slow ones run without the lock the caller holds around the decoder (XrApp::RebuildDecoderOnWorker):
    //   with the lock     PlanRebuild   the size and codec of the current one; false if none runs
    //   without it        Prepare       a new codec beside the old one, configured and started; false if it cannot
    //   with the lock     Install       the new one takes the place of the old one, unless the decoder was shut down
    //                                   or built again meanwhile (then false). parts then holds what is left over
    //   without it        Release       stops and deletes what parts holds: the old codec, or the unused new one
    // If Prepare fails because the old codec holds what the new one needs:
    //   with the lock     DetachForRebuild  takes the old codec out into parts, unless the decoder changed meanwhile;
    //                                   until Install or AbandonRebuild, IsWaitingForRebuild says so
    //   without it        Release, then Prepare again
    //   with the lock     Install, or AbandonRebuild if Prepare failed again
    struct Plan
    {
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t maxWidth = 0;
        uint32_t maxHeight = 0;
        protocol::VideoCodec codec = protocol::VideoCodec::H265;
        uint64_t generation = 0;
#if OXRSYS_LAB
        ANativeWindow* surface = nullptr; // lab option "surface": the codec writes here, without an image reader
#endif
    };
    struct Parts
    {
        Plan plan;
        AImageReader* imageReader = nullptr;
        ANativeWindow* outputWindow = nullptr; // owned by imageReader
        AMediaCodec* codec = nullptr;
    };
    bool PlanRebuild(Plan* plan) const;
    static bool Prepare(const Plan& plan, Parts* parts);
    bool Install(Parts* parts);
    static void Release(Parts* parts);
    bool DetachForRebuild(Plan* plan, Parts* old);
    void AbandonRebuild(const Plan& plan);
    // No codec, because a new one is being built for the one taken out: nobody else should make one meanwhile.
    bool IsWaitingForRebuild() const { return waitingForRebuild_; }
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
        int64_t localDecoderOutputTimeNs = 0; // when the output thread got the picture from the decoder; 0 unknown
        uint32_t skippedFramesBeforeAcquire = 0;
        bool alphaBlend = false;
        uint64_t readerGeneration = 0; // new with every image reader: its buffers are not those of the one before
    };

    // Get the next decoded frame (returns false if no frame ready).
    // The AHardwareBuffer remains owned until a successful acquire or ReleaseFrame().
    // releasePrevious(context) runs before the previous frame goes back to the decoder. It returns -1 once the GPU has
    // finished reading that frame, or a sync fence fd that signals it; the fd then goes with the frame
    // (AImage_deleteAsync), which closes it.
    bool AcquireFrame(DecodedFrame* outFrame, int (*releasePrevious)(void*), void* context);
    void ReleaseFrame();

#if OXRSYS_LAB
    // Lab option "surface" (LabSurface.h), before the first Initialize: every codec of this decoder writes into the
    // surface of a surface swapchain of its pictures' size, which the caller has waited for without the decoder's lock
    // (lab::Surface().AwaitWindow); Initialize fails without it. A surface has one producer at a time, so a new codec
    // is never configured beside the old one: Initialize takes the old one out first, and a rebuild goes the way of
    // DetachForRebuild. Pictures go into the surface at their time (lab::Surface().PlanRelease); AcquireFrame has
    // none. Off again: the next Initialize makes an image reader.
    void UseSurface(bool on) { surfaceMode_ = on; }
    bool UsesSurface() const { return surfaceMode_; }
    // Lab option "surface": what the last codec's frame-rendered callback said, as in its log line ("" before one).
    static std::string SurfaceRenderedState()
    {
        std::lock_guard<std::mutex> lock(labRenderedStateMutex_);
        return labRenderedState_;
    }
#endif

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
        int64_t outputTimeNs = 0;
        bool alphaBlend = false;
    };

    // Dequeue all available output buffers and render them to the surface
    uint32_t FlushOutputToSurface(int64_t timeoutUs);
    void OutputThreadMain();
    void RememberSubmittedFrame(int64_t presentationTimeUs, int64_t receiveTimeNs, int64_t submitTimeNs,
                                bool alphaBlend);
    bool ConsumeSubmittedFrameMetadata(int64_t presentationTimeUs, PendingFrameMetadata* outMetadata);
    void NoteDecoderOutput(int64_t presentationTimeUs, int64_t outputTimeNs);
    // An input buffer was refused (code AMEDIACODEC_INFO_TRY_AGAIN_LATER), taken, or a call returned an error.
    void NoteInputRefused(ssize_t code, int64_t nowNs);
    void NoteInputTaken(int64_t nowNs);
    void NoteError(const char* call, ssize_t code);
    void ResetHealth();
    // Takes the codec and image reader out (into *old) and stops the output thread; nothing runs afterwards.
    void Detach(Parts* old);
    // The codec in *parts takes the place of the current one, which is left in *parts.
    void Swap(Parts* parts);

    AMediaCodec* codec_ = nullptr;
    protocol::VideoCodec activeCodec_ = protocol::VideoCodec::H265;
    AImageReader* imageReader_ = nullptr;
    ANativeWindow* outputWindow_ = nullptr;     // Owned by AImageReader, do not release
    AImage* currentImage_ = nullptr;
    uint64_t readerGeneration_ = 0;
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
    bool surfaceMode_ = false;
    static inline std::mutex labRenderedStateMutex_; // Prepare is static; one codec writes into the surface at a time
    static inline std::string labRenderedState_;
    ANativeWindow* surface_ = nullptr; // of codec_
    void ReleaseIntoSurface(ssize_t bufferIndex, int64_t ptsUs, int64_t outputNs);
    static void OnSurfaceRendered(AMediaCodec* codec, void* context, int64_t mediaTimeUs, int64_t systemNano);
#endif
    // Health of the current codec (decoder_health::State), and what the log has said about it
    std::atomic<bool> failed_{false};
    std::atomic<int64_t> keyframeWithoutOutputNs_{0};
    std::atomic<int64_t> inputRefusedFirstNs_{0};
    std::atomic<int64_t> inputRefusedLastNs_{0};
    std::atomic<uint32_t> inputRefusals_{0};      // since the last input taken
    std::atomic<uint32_t> errorsLogged_{0};
    bool inputWaitDone_ = false;                  // the first input buffer of this codec was waited for, or not
    bool needsWholeKeyframe_ = true;              // nothing went in yet but a keyframe with its parameter sets
    uint64_t generation_ = 0;                     // one more for every codec taken out (Detach)
    bool waitingForRebuild_ = false;              // DetachForRebuild, until Install, AbandonRebuild or Detach
    // Parameter sets and SEI waiting for the slice of their frame (SubmitNalUnit)
    std::vector<uint8_t> heldNals_;
    int64_t heldPresentationTimeUs_ = 0;
};

} // namespace oxr
