// SPDX-License-Identifier: MPL-2.0

#include "VideoDecoder.h"

#include <android/hardware_buffer.h>
#include <android/log.h>
#include <android/native_window.h>
#include <android/api-level.h>
#include <cstdio>
#include <dlfcn.h>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>
#include <media/NdkMediaFormat.h>
#include <Protocol.h>
#if OXRSYS_LAB
#include "LabRun.h"
#include "LabSurface.h"
#endif

#define LOG_TAG "OXRSys-Decoder"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace oxr
{

namespace
{

const char* CodecMimeType(protocol::VideoCodec codec)
{
    switch (codec)
    {
        case protocol::VideoCodec::H264:
            return "video/avc";
        case protocol::VideoCodec::H265:
            return "video/hevc";
        case protocol::VideoCodec::AV1:
        default:
            return nullptr;
    }
}

const char* CodecDisplayName(protocol::VideoCodec codec)
{
    switch (codec)
    {
        case protocol::VideoCodec::H264:
            return "H.264";
        case protocol::VideoCodec::AV1:
            return "AV1";
        case protocol::VideoCodec::H265:
        default:
            return "H.265";
    }
}

// A freshly started codec offers its input buffers a little later (Codec2 hands them over asynchronously). In the
// failed starts of 17 Dec 2026 the first dequeue, without waiting, found none. The first time a codec is asked for an
// input buffer, the client waits this long for one; never again for that codec, also when none came, so that a codec
// that never gives one costs the caller (who holds the decoder's lock) these 10 ms once and not on every keyframe.
constexpr int64_t kFirstInputWaitUs = 10000;
// After an error the output thread waits this long before it asks again, instead of spinning on a dead codec.
constexpr auto kOutputErrorPause = std::chrono::milliseconds(2);

int64_t SteadyClockNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

#if OXRSYS_LAB
constexpr int32_t kLabOperatingRate = 32767;

// Experiment Q1: the headset's separate low-latency component. Quest 3 lists c2.qti.<codec>.decoder.low_latency next to
// c2.qti.<codec>.decoder, and only the first declares the feature "low-latency"; createDecoderByType picks the second.
// A headset without it, or a component that refuses the format, falls back to createDecoderByType.
const char* LowLatencyComponent(protocol::VideoCodec codec)
{
    switch (codec)
    {
        case protocol::VideoCodec::H264:
            return "c2.qti.avc.decoder.low_latency";
        case protocol::VideoCodec::H265:
            return "c2.qti.hevc.decoder.low_latency";
        default:
            return nullptr;
    }
}

// In a lab run the client says once per decoder which component, keys and buffers are really used, so that one headset
// run with the app's log tells it. Output only, nothing changes. Without an order a lab build logs as the normal app.
bool LabLogs() { return lab::TheRun().IsActive(); }

// The decoder fault of the order (LabOrder.h) happens once per process, not once per codec: a rebuilt decoder works.
std::atomic<bool> labFaultDone{false};

bool LabFault(lab::DecoderFault fault)
{
    return LabLogs() && lab::TheRun().DecoderFaultWanted() == fault && !labFaultDone.exchange(true);
}

// Drops the first NAL unit of Annex B data: the VPS of an H.265 keyframe, the SPS of an H.264 one.
void DropFirstNal(std::vector<uint8_t>* data)
{
    for (size_t i = 3; i + 3 <= data->size(); ++i)
    {
        if ((*data)[i] == 0 && (*data)[i + 1] == 0 && (*data)[i + 2] == 1)
        {
            const size_t next = i > 0 && (*data)[i - 1] == 0 ? i - 1 : i;
            data->erase(data->begin(), data->begin() + static_cast<std::ptrdiff_t>(next));
            return;
        }
    }
    data->clear();
}

void LabLogFormat(const char* what, AMediaFormat* format)
{
    if (!LabLogs())
    {
        return;
    }
    const char* text = format != nullptr ? AMediaFormat_toString(format) : nullptr;
    LOGI("LAB decoder %s: %s", what, text != nullptr ? text : "(none)");
}

void LabLogComponent(AMediaCodec* codec, const char* how)
{
    if (!LabLogs())
    {
        return;
    }
    char* name = nullptr;
    if (AMediaCodec_getName(codec, &name) == AMEDIA_OK && name != nullptr)
    {
        LOGI("LAB decoder component: %s (%s)", name, how);
        AMediaCodec_releaseName(codec, name);
    }
    else
    {
        LOGI("LAB decoder component: unknown (%s)", how);
    }
}
#endif

// A slice of a picture (VCL NAL unit). Parameter sets, SEI and the like are not. Without a start code: a picture,
// so that such data goes to the decoder at once, as before.
bool IsPictureNal(const uint8_t* data, size_t size, protocol::VideoCodec codec)
{
    size_t start = 0;
    while (start < size && start < 3 && data[start] == 0)
    {
        ++start;
    }
    if (start < 2 || start + 1 >= size || data[start] != 1)
    {
        return true;
    }
    const uint8_t header = data[start + 1];
    if (codec == protocol::VideoCodec::H264)
    {
        const int type = header & 0x1F;
        return type >= 1 && type <= 5;
    }
    return ((header >> 1) & 0x3F) < 32;
}

// Whether Annex B data holds the parameter set that a keyframe starts with: the VPS for H.265, the SPS for H.264.
bool HasFirstParameterSet(const std::vector<uint8_t>& data, protocol::VideoCodec codec)
{
    for (size_t i = 0; i + 3 < data.size(); ++i)
    {
        if (data[i] != 0 || data[i + 1] != 0 || data[i + 2] != 1)
        {
            continue;
        }
        const uint8_t header = data[i + 3];
        if (codec == protocol::VideoCodec::H264 ? (header & 0x1F) == 7 : ((header >> 1) & 0x3F) == 32)
        {
            return true;
        }
    }
    return false;
}

} // namespace

VideoDecoder::~VideoDecoder()
{
    Shutdown();
}

bool VideoDecoder::Initialize(uint32_t width, uint32_t height, uint32_t maxWidth, uint32_t maxHeight,
                              protocol::VideoCodec codec)
{
    Plan plan;
    plan.width = width;
    plan.height = height;
    plan.maxWidth = maxWidth;
    plan.maxHeight = maxHeight;
    plan.codec = codec;
#if OXRSYS_LAB
    if (surfaceMode_)
    {
        // The surface takes the new codec only once the old one has let it go.
        if (codec_ != nullptr)
        {
            Parts old;
            Detach(&old);
            Release(&old);
        }
        // The caller waited for it without the decoder's lock (XrApp::LabAwaitSurface): the frame thread that makes it
        // takes that lock. Asked for here too, so that the next try finds it.
        plan.surface = lab::Surface().AwaitWindow(static_cast<int32_t>(width), static_cast<int32_t>(height), 0);
        if (plan.surface == nullptr)
        {
            LOGE("LAB surface: no surface of %ux%u came in time; no decoder", width, height);
            return false;
        }
    }
#endif
    Parts parts;
    if (!Prepare(plan, &parts))
    {
        return false;
    }
    // Only tear down any active decoder after the replacement is configured and started.
    Swap(&parts);
    Release(&parts);
    return true;
}

bool VideoDecoder::Prepare(const Plan& plan, Parts* parts)
{
    const uint32_t width = plan.width;
    const uint32_t height = plan.height;
    const uint32_t maxWidth = plan.maxWidth;
    const uint32_t maxHeight = plan.maxHeight;
    const protocol::VideoCodec videoCodec = plan.codec;
    const char* mimeType = CodecMimeType(videoCodec);
    if (mimeType == nullptr)
    {
        LOGE("Unsupported video codec: %u", static_cast<uint32_t>(videoCodec));
        return false;
    }

    if (width == 0 || height == 0)
    {
        LOGE("Invalid video decoder dimensions: %ux%u", width, height);
        return false;
    }

    const uint32_t newMaxWidth = std::max(width, maxWidth);
    const uint32_t newMaxHeight = std::max(height, maxHeight);

    AImageReader* newImageReader = nullptr;
    ANativeWindow* newOutputWindow = nullptr;
    AMediaCodec* newCodec = nullptr;
#if OXRSYS_LAB
    const bool toSurface = plan.surface != nullptr;
#endif

    auto cleanupLocal = [&]() {
        if (newCodec != nullptr)
        {
            AMediaCodec_delete(newCodec);
            newCodec = nullptr;
        }
        // newOutputWindow is owned by newImageReader, do not release separately.
        newOutputWindow = nullptr;
        if (newImageReader != nullptr)
        {
            AImageReader_delete(newImageReader);
            newImageReader = nullptr;
        }
    };

#if OXRSYS_LAB
    if (toSurface)
    {
        newOutputWindow = plan.surface; // the caller's, not released here
        LOGI("LAB surface: the decoder writes into the surface swapchain, max %ux%u", newMaxWidth, newMaxHeight);
    }
    else
    {
#endif
    // Create AImageReader as the output surface for MediaCodec.
    // We use AHardwareBuffer from the decoded AImage for zero-copy GPU rendering
    // via EGLImage + GL_TEXTURE_EXTERNAL_OES. This avoids CPU YUV access which
    // doesn't work on Quest (Qualcomm UBWC format hides UV plane data).
    media_status_t imgStatus = AImageReader_new(
        newMaxWidth, newMaxHeight,
        AIMAGE_FORMAT_YUV_420_888,
        3,  // maxImages — allows a decoder output thread plus one held render image
        &newImageReader);

    if (imgStatus != AMEDIA_OK || newImageReader == nullptr)
    {
        LOGE("Failed to create AImageReader: %d", imgStatus);
        cleanupLocal();
        return false;
    }

    // Get the ANativeWindow from the image reader (used as MediaCodec output surface)
    imgStatus = AImageReader_getWindow(newImageReader, &newOutputWindow);
    if (imgStatus != AMEDIA_OK || newOutputWindow == nullptr)
    {
        LOGE("Failed to get ANativeWindow from AImageReader: %d", imgStatus);
        cleanupLocal();
        return false;
    }

    LOGI("AImageReader created: %ux%u, format=YUV_420_888", newMaxWidth, newMaxHeight);
#if OXRSYS_LAB
    if (LabLogs())
    {
        LOGI("LAB decoder image reader: %ux%u format=0x%x maxImages=3 usage=default", newMaxWidth, newMaxHeight,
             static_cast<unsigned>(AIMAGE_FORMAT_YUV_420_888));
    }
    }
#endif

    // Create decoder for the selected stream codec in local handles before committing.
#if OXRSYS_LAB
    const char* lowLatencyName = LowLatencyComponent(videoCodec);
    newCodec = lowLatencyName != nullptr ? AMediaCodec_createCodecByName(lowLatencyName) : nullptr;
    const bool byName = newCodec != nullptr;
    if (byName)
    {
        LabLogComponent(newCodec, "createCodecByName");
    }
    else
    {
        LOGI("Low-latency decoder %s is not available, using createDecoderByType",
             lowLatencyName != nullptr ? lowLatencyName : "with low latency");
        newCodec = AMediaCodec_createDecoderByType(mimeType);
    }
#else
    newCodec = AMediaCodec_createDecoderByType(mimeType);
#endif
    if (newCodec == nullptr)
    {
        LOGE("Failed to create %s decoder (%s)", CodecDisplayName(videoCodec), mimeType);
        cleanupLocal();
        return false;
    }
#if OXRSYS_LAB
    if (!byName)
    {
        LabLogComponent(newCodec, "createDecoderByType");
    }
#endif

    // Configure decoder
    AMediaFormat* format = AMediaFormat_new();
    if (format == nullptr)
    {
        LOGE("Failed to allocate AMediaFormat");
        cleanupLocal();
        return false;
    }
    AMediaFormat_setString(format, AMEDIAFORMAT_KEY_MIME, mimeType);
    AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_WIDTH, width);
    AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_HEIGHT, height);
    // Adaptive playback: output buffers sized for the largest stream, so a size change needs no new decoder.
    AMediaFormat_setInt32(format, "max-width", static_cast<int32_t>(newMaxWidth));
    AMediaFormat_setInt32(format, "max-height", static_cast<int32_t>(newMaxHeight));
    const uint64_t pixelCount =
        static_cast<uint64_t>(newMaxWidth) * static_cast<uint64_t>(newMaxHeight);
    const uint64_t maxInputSize = std::clamp<uint64_t>(
        pixelCount * 4u,
        2u * 1024u * 1024u,
        protocol::TCP_MAX_RECORD_PAYLOAD);
    AMediaFormat_setInt32(format, AMEDIAFORMAT_KEY_MAX_INPUT_SIZE,
                          static_cast<int32_t>(maxInputSize));

    // Low latency mode (Android 11+)
    AMediaFormat_setInt32(format, "low-latency", 1);
#if OXRSYS_LAB
    // Experiment Q1: the Qualcomm keys for HEVC too. The Mac's encoders do not reorder frames for either codec.
    if (videoCodec == protocol::VideoCodec::H264 || videoCodec == protocol::VideoCodec::H265)
#else
    if (videoCodec == protocol::VideoCodec::H264)
#endif
    {
        // Qualcomm (Quest XR2) decoders ignore "low-latency" for H.264 streams whose VUI lacks
        // bitstream_restriction and hold a full DPB (~16 frames, ~220 ms at 72 Hz) before
        // output. These are the vendor keys ALVR sets: emit pictures in decode order and use
        // the Qualcomm low-latency path. Decoders that do not know a key ignore it.
        // Decode order equals display order only because the host encoders disable frame
        // reordering (kVTCompressionPropertyKey_AllowFrameReordering = false).
        AMediaFormat_setInt32(format, "vendor.qti-ext-dec-picture-order.enable", 1);
        AMediaFormat_setInt32(format, "vendor.qti-ext-dec-low-latency.enable", 1);
    }
    AMediaFormat_setInt32(format, "priority", 0); // realtime
#if OXRSYS_LAB
    // Experiment Q2: decode as fast as the component can, not at the clock it would choose for the stream's frame rate.
    // 32767 (Short.MAX_VALUE) is the value Android documents for "as fast as possible"; ALVR asks for i32::MAX.
    AMediaFormat_setInt32(format, "operating-rate", kLabOperatingRate);
#endif

    // Configure with the AImageReader's surface as output
    media_status_t status = AMediaCodec_configure(
        newCodec, format, newOutputWindow, nullptr, 0);
#if OXRSYS_LAB
    if (status != AMEDIA_OK && byName)
    {
        LOGI("Low-latency decoder %s refused the format (%d), using createDecoderByType", lowLatencyName, status);
        AMediaCodec_delete(newCodec);
        newCodec = AMediaCodec_createDecoderByType(mimeType);
        if (newCodec == nullptr)
        {
            LOGE("Failed to create %s decoder (%s)", CodecDisplayName(videoCodec), mimeType);
            AMediaFormat_delete(format);
            cleanupLocal();
            return false;
        }
        LabLogComponent(newCodec, "createDecoderByType");
        status = AMediaCodec_configure(newCodec, format, newOutputWindow, nullptr, 0);
    }
    LabLogFormat("format asked", format);
#endif
    AMediaFormat_delete(format);

    if (status != AMEDIA_OK)
    {
        LOGE("Failed to configure decoder with surface: %d", status);
        cleanupLocal();
        return false;
    }

    status = AMediaCodec_start(newCodec);
    if (status != AMEDIA_OK)
    {
        LOGE("Failed to start decoder: %d", status);
        cleanupLocal();
        return false;
    }
#if OXRSYS_LAB
    if (toSurface)
    {
        // A producer of the surface until Release deletes the codec. What the consumer really took, where the system
        // says it (Android 13): MediaCodec's frame-rendered callback. Looked up, as the app supports older systems.
        lab::Surface().ProducerConnected(SteadyClockNowNs());
        // The first headset run said -10002 here, which was this code's own word for "not found": RTLD_DEFAULT need
        // not see libmediandk's symbols from the app's namespace. So libmediandk itself is asked too, and the log says
        // where it was found and on which API level.
        using SetRendered = media_status_t (*)(AMediaCodec*, void (*)(AMediaCodec*, void*, int64_t, int64_t), void*);
        static const char* const kSetRendered = "AMediaCodec_setOnFrameRenderedCallback";
        static void* const fromDefault = dlsym(RTLD_DEFAULT, kSetRendered);
        static void* const mediaNdk = fromDefault != nullptr ? nullptr : dlopen("libmediandk.so", RTLD_NOW);
        static void* const fromLibrary = mediaNdk != nullptr ? dlsym(mediaNdk, kSetRendered) : nullptr;
        const auto setRendered = reinterpret_cast<SetRendered>(fromDefault != nullptr ? fromDefault : fromLibrary);
        // The line again with every stats line (XrApp): logcat may have dropped this one by the end of a run.
        char state[128];
        if (setRendered == nullptr)
        {
            snprintf(state, sizeof(state), "not found (API level %d, libmediandk %s)", android_get_device_api_level(),
                     mediaNdk != nullptr ? "opened" : "not opened");
        }
        else
        {
            const media_status_t rendered = setRendered(newCodec, OnSurfaceRendered, nullptr);
            snprintf(state, sizeof(state), "%s (%d, found %s, API level %d)", rendered == AMEDIA_OK ? "set" : "refused",
                     static_cast<int>(rendered), fromDefault != nullptr ? "by default" : "in libmediandk",
                     android_get_device_api_level());
        }
        LOGI("LAB surface: frame-rendered callback %s", state);
        std::lock_guard<std::mutex> stateLock(labRenderedStateMutex_);
        labRenderedState_ = state;
    }
    // What the component took from the format: keys it does not know are usually left out here.
    AMediaFormat* labInput = AMediaCodec_getInputFormat(newCodec);
    LabLogFormat("input format", labInput);
    if (labInput != nullptr)
    {
        AMediaFormat_delete(labInput);
    }
    AMediaFormat* labOutput = AMediaCodec_getOutputFormat(newCodec);
    LabLogFormat("output format at start", labOutput);
    if (labOutput != nullptr)
    {
        AMediaFormat_delete(labOutput);
    }
#endif

    *parts = {};
    parts->plan = plan;
    parts->plan.maxWidth = newMaxWidth;
    parts->plan.maxHeight = newMaxHeight;
    parts->imageReader = newImageReader;
    parts->outputWindow = newOutputWindow;
    parts->codec = newCodec;
#if OXRSYS_LAB
    if (toSurface)
    {
        newOutputWindow = nullptr; // the codec's output is not this decoder's to release
    }
#endif
    LOGI("%s decoder started with AImageReader surface: %ux%u mime=%s maxInput=%llu",
         CodecDisplayName(videoCodec), width, height, mimeType,
         (unsigned long long)maxInputSize);
    return true;
}

void VideoDecoder::Swap(Parts* parts)
{
    Parts old;
    Detach(&old);
    width_ = parts->plan.width;
    height_ = parts->plan.height;
    maxWidth_ = parts->plan.maxWidth;
    maxHeight_ = parts->plan.maxHeight;
    activeCodec_ = parts->plan.codec;
    ResetHealth();
    imageReader_ = parts->imageReader;
    static std::atomic<uint64_t> readerGenerations{0};
    readerGeneration_ = ++readerGenerations;
    outputWindow_ = parts->outputWindow;
    codec_ = parts->codec;
#if OXRSYS_LAB
    surface_ = parts->plan.surface;
    labBufferLogged_.store(false);
#endif

    outputThreadRunning_.store(true);
    outputThread_ = std::thread(&VideoDecoder::OutputThreadMain, this);
    LOGI("%s decoder initialized: %ux%u", CodecDisplayName(activeCodec_), width_, height_);
    *parts = old;
}

void VideoDecoder::Shutdown()
{
    Parts old;
    Detach(&old);
    Release(&old);
}

void VideoDecoder::Detach(Parts* old)
{
    waitingForRebuild_ = false;
    outputThreadRunning_.store(false);
    if (outputThread_.joinable())
    {
        outputThread_.join();
    }
#if OXRSYS_LAB
    if (surface_ != nullptr && codec_ != nullptr)
    {
        lab::Surface().ProducerGone();
    }
#endif

    if (currentImage_ != nullptr)
    {
        AImage_delete(currentImage_);
        currentImage_ = nullptr;
    }

    *old = {};
#if OXRSYS_LAB
    old->plan.surface = surface_;
    surface_ = nullptr;
#endif
    old->imageReader = imageReader_;
    old->outputWindow = outputWindow_;
    old->codec = codec_;
    codec_ = nullptr;
    // outputWindow_ is owned by imageReader_, do not release separately
    outputWindow_ = nullptr;
    imageReader_ = nullptr;
    maxWidth_ = 0;
    maxHeight_ = 0;
    {
        std::lock_guard<std::mutex> lock(metadataMutex_);
        pendingFrames_.clear();
    }
    outputFramesReleasedSinceAcquire_.store(0);
    heldNals_.clear();
    ++generation_;
}

void VideoDecoder::Release(Parts* parts)
{
    if (parts->codec != nullptr)
    {
        AMediaCodec_stop(parts->codec);
        AMediaCodec_delete(parts->codec);
        parts->codec = nullptr;
#if OXRSYS_LAB
        if (parts->plan.surface != nullptr)
        {
            lab::Surface().ProducerDisconnected(); // the frame thread may take the surface away now
        }
#endif
    }
    parts->outputWindow = nullptr;
    if (parts->imageReader != nullptr)
    {
        AImageReader_delete(parts->imageReader);
        parts->imageReader = nullptr;
    }
}

bool VideoDecoder::PlanRebuild(Plan* plan) const
{
    if (codec_ == nullptr)
    {
        return false;
    }
    plan->width = width_;
    plan->height = height_;
    plan->maxWidth = maxWidth_;
    plan->maxHeight = maxHeight_;
    plan->codec = activeCodec_;
    plan->generation = generation_;
#if OXRSYS_LAB
    plan->surface = surface_;
#endif
    return true;
}

bool VideoDecoder::Install(Parts* parts)
{
    // Every Initialize, Shutdown and Install counts one up: then this decoder is no longer the one planned for.
    if (generation_ != parts->plan.generation)
    {
        return false;
    }
    Swap(parts);
    return true;
}

bool VideoDecoder::DetachForRebuild(Plan* plan, Parts* old)
{
    if (codec_ == nullptr || generation_ != plan->generation)
    {
        return false;
    }
    Detach(old);
    waitingForRebuild_ = true;
    plan->generation = generation_;
    return true;
}

void VideoDecoder::AbandonRebuild(const Plan& plan)
{
    if (generation_ == plan.generation)
    {
        waitingForRebuild_ = false;
    }
}

decoder_health::State VideoDecoder::Health() const
{
    decoder_health::State state;
    state.failed = failed_.load();
    state.keyframeWithoutOutputNs = keyframeWithoutOutputNs_.load();
    state.inputRefusedFirstNs = inputRefusedFirstNs_.load();
    state.inputRefusedLastNs = inputRefusedLastNs_.load();
    return state;
}

void VideoDecoder::ResetHealth()
{
    failed_.store(false);
    keyframeWithoutOutputNs_.store(0);
    inputRefusedFirstNs_.store(0);
    inputRefusedLastNs_.store(0);
    inputRefusals_.store(0);
    errorsLogged_.store(0);
    inputWaitDone_ = false;
    needsWholeKeyframe_ = true;
}

void VideoDecoder::NoteInputRefused(ssize_t code, int64_t nowNs)
{
    if (code != AMEDIACODEC_INFO_TRY_AGAIN_LATER)
    {
        NoteError("dequeueInputBuffer", code);
    }
    int64_t none = 0;
    inputRefusedFirstNs_.compare_exchange_strong(none, nowNs);
    inputRefusedLastNs_.store(nowNs);
    inputRefusals_.fetch_add(1);
}

void VideoDecoder::NoteInputTaken(int64_t nowNs)
{
    const uint32_t refusals = inputRefusals_.exchange(0);
    const int64_t firstNs = inputRefusedFirstNs_.exchange(0);
    inputRefusedLastNs_.store(0);
#if OXRSYS_LAB
    if (refusals > 0 && LabLogs())
    {
        LOGI("LAB decoder input: %u buffers refused over %.1f ms before this one was taken", refusals,
             (nowNs - firstNs) / 1.0e6);
    }
#else
    (void)refusals;
    (void)firstNs;
    (void)nowNs;
#endif
}

void VideoDecoder::NoteError(const char* call, ssize_t code)
{
    failed_.store(true);
    // The raw code, so that a log tells an error state (media_status_t, for example -10000) from a full decoder (-1).
    if (errorsLogged_.fetch_add(1) < 4)
    {
        LOGE("Decoder error: %s returned %zd", call, code);
    }
}

bool VideoDecoder::SubmitNalUnit(const uint8_t* data, size_t size, int64_t presentationTimeUs,
                                 int64_t receiveTimeNs, bool alphaBlend)
{
    if (codec_ == nullptr)
    {
#if OXRSYS_LAB
        lab::Records().PieceFailed(lab::SubmitFailure::NoDecoder);
#endif
        return false;
    }

    // A keyframe arrives as VPS, SPS, PPS, SEI and slice, one NAL unit each. Each in an input buffer of its own took
    // five buffers at once, and the slice often found none left. Pieces that are no picture wait here and go in with
    // the slice of the same frame, in one buffer, as one access unit. Those of a frame whose slice never came are
    // dropped: every keyframe brings its own parameter sets.
    if (!heldNals_.empty() && heldPresentationTimeUs_ != presentationTimeUs)
    {
        heldNals_.clear();
    }
    if (!IsPictureNal(data, size, activeCodec_))
    {
        heldNals_.insert(heldNals_.end(), data, data + size);
        heldPresentationTimeUs_ = presentationTimeUs;
        return true;
    }
    // A keyframe whose slice goes in with its parameter sets. A P frame may have held pieces too (SEI).
    const bool wholeKeyframe = HasFirstParameterSet(heldNals_, activeCodec_);
    // A new codec knows no parameter sets: nothing but a whole keyframe may go in first. A decoder built again in the
    // middle of a keyframe would otherwise get its slice with SPS and PPS but without the VPS, the input after which
    // the decoder took nothing more in the failed starts of 17 Dec 2026.
    if (needsWholeKeyframe_ && !wholeKeyframe)
    {
        heldNals_.clear();
#if OXRSYS_LAB
        lab::Records().PieceFailed(lab::SubmitFailure::AwaitingKeyframe);
#endif
        return false;
    }
#if OXRSYS_LAB
    // After the check above, which the fault is meant to get through: it stands for a decoder that dies on a keyframe.
    if (!heldNals_.empty() && LabFault(lab::DecoderFault::FirstKeyframeWithoutParameters))
    {
        DropFirstNal(&heldNals_);
        LOGI("LAB decoder fault: the first keyframe goes in without its first parameter set");
    }
#endif
    const size_t heldSize = heldNals_.size();
    const size_t totalSize = heldSize + size;

    // Get an input buffer: without waiting, apart from the first time a codec is asked.
    const int64_t waitUs = inputWaitDone_ ? 0 : kFirstInputWaitUs;
    inputWaitDone_ = true;
    ssize_t bufferIndex = AMediaCodec_dequeueInputBuffer(codec_, waitUs);
#if OXRSYS_LAB
    if (bufferIndex >= 0 && LabFault(lab::DecoderFault::RefuseFirstInput))
    {
        // The buffer is given back empty, as the decoder had none. queueInputBuffer is the only way to return it.
        AMediaCodec_queueInputBuffer(codec_, static_cast<size_t>(bufferIndex), 0, 0, presentationTimeUs, 0);
        LOGI("LAB decoder fault: the first input buffer is refused");
        bufferIndex = AMEDIACODEC_INFO_TRY_AGAIN_LATER;
    }
#endif
    if (bufferIndex < 0)
    {
        heldNals_.clear();
        NoteInputRefused(bufferIndex, SteadyClockNowNs());
#if OXRSYS_LAB
        lab::Records().PieceFailed(lab::SubmitFailure::NoInputBuffer);
#endif
        return false;  // No buffer available (or an error), try again with the next keyframe
    }

    size_t bufferSize = 0;
    uint8_t* buffer = AMediaCodec_getInputBuffer(codec_, bufferIndex, &bufferSize);
    if (buffer == nullptr || bufferSize < totalSize)
    {
        LOGE("Input buffer too small: %zu < %zu", bufferSize, totalSize);
        heldNals_.clear();
        AMediaCodec_queueInputBuffer(codec_, bufferIndex, 0, 0, presentationTimeUs, 0);
#if OXRSYS_LAB
        lab::Records().PieceFailed(lab::SubmitFailure::BufferTooSmall);
#endif
        return false;
    }

    if (heldSize > 0)
    {
        memcpy(buffer, heldNals_.data(), heldSize);
        heldNals_.clear();
    }
    memcpy(buffer + heldSize, data, size);
    int64_t submitTimeNs = SteadyClockNowNs();
    if (wholeKeyframe)
    {
        // The oldest whole keyframe without an output since counts. Set before the keyframe is queued, so that its
        // own output cannot come first and leave the time behind.
        int64_t none = 0;
        keyframeWithoutOutputNs_.compare_exchange_strong(none, submitTimeNs);
    }
    media_status_t status = AMediaCodec_queueInputBuffer(
        codec_, bufferIndex, 0, totalSize, presentationTimeUs, 0);
    if (status != AMEDIA_OK)
    {
        LOGE("Failed to queue decoder input: %d", status);
        NoteError("queueInputBuffer", status);
#if OXRSYS_LAB
        lab::Records().PieceFailed(lab::SubmitFailure::QueueRefused);
#endif
        return false;
    }
    RememberSubmittedFrame(presentationTimeUs, receiveTimeNs, submitTimeNs, alphaBlend);
    NoteInputTaken(submitTimeNs);
    if (wholeKeyframe)
    {
        needsWholeKeyframe_ = false;
    }
#if OXRSYS_LAB
    lab::Records().PieceSubmitted(submitTimeNs);
#endif
    return true;
}

uint32_t VideoDecoder::FlushOutputToSurface(int64_t timeoutUs)
{
    // Dequeue all available output buffers and render them to the AImageReader surface.
    // With surface output, we must release buffers with render=true for AImageReader to receive them.
    AMediaCodecBufferInfo info;
    uint32_t releasedCount = 0;
    for (;;)
    {
        ssize_t bufferIndex = AMediaCodec_dequeueOutputBuffer(codec_, &info, timeoutUs);
        timeoutUs = 0;

        if (bufferIndex == AMEDIACODEC_INFO_OUTPUT_FORMAT_CHANGED)
        {
            AMediaFormat* fmt = AMediaCodec_getOutputFormat(codec_);
            if (fmt)
            {
                const char* fmtStr = AMediaFormat_toString(fmt);
                LOGI("Output format changed: %s", fmtStr ? fmtStr : "(null)");
#if OXRSYS_LAB
                if (LabLogs())
                {
                    LOGI("LAB decoder output format: %s", fmtStr ? fmtStr : "(null)");
                }
#endif
                AMediaFormat_delete(fmt);
            }
            continue;
        }

        if (bufferIndex == AMEDIACODEC_INFO_OUTPUT_BUFFERS_CHANGED)
        {
            continue;
        }

        if (bufferIndex == AMEDIACODEC_INFO_TRY_AGAIN_LATER)
        {
            break;  // No more output buffers available
        }
        if (bufferIndex < 0)
        {
            // An error: the codec returns at once, so without the pause this thread would spin on a dead codec.
            NoteError("dequeueOutputBuffer", bufferIndex);
            std::this_thread::sleep_for(kOutputErrorPause);
            break;
        }
        keyframeWithoutOutputNs_.store(0);

        const int64_t outputTimeNs = SteadyClockNowNs();
        NoteDecoderOutput(info.presentationTimeUs, outputTimeNs);
#if OXRSYS_LAB
        if (surface_ != nullptr)
        {
            ReleaseIntoSurface(bufferIndex, info.presentationTimeUs, outputTimeNs);
            releasedCount++;
            continue;
        }
#endif
#if OXRSYS_LAB
        lab::Records().DecoderOutput(info.presentationTimeUs, outputTimeNs);
#endif
        // Release to surface (render = true) so AImageReader receives the frame
        AMediaCodec_releaseOutputBuffer(codec_, bufferIndex, true);
        releasedCount++;
        outputFramesReleasedSinceAcquire_.fetch_add(1);
    }

    return releasedCount;
}

#if OXRSYS_LAB
void VideoDecoder::OnSurfaceRendered(AMediaCodec*, void*, int64_t mediaTimeUs, int64_t systemNano)
{
    lab::Surface().Rendered(mediaTimeUs, systemNano);
}

// Into the surface swapchain at the picture's time, as ALVR releases its decoder's output
// (alvr/client_core/src/video_decoder/android.rs, MIT licence). Only the output thread releases: the frame loop never
// waits for it. Never more than lab::kSurfaceMaxQueued untaken pictures, so that the synchronous queue always has a free
// buffer; one more is dropped instead.
void VideoDecoder::ReleaseIntoSurface(ssize_t bufferIndex, int64_t ptsUs, int64_t outputNs)
{
    lab::Records().DecoderOutput(ptsUs, outputNs);
    int64_t timestampNs = 0;
    if (!lab::Surface().PlanRelease(ptsUs, outputNs, &timestampNs))
    {
        AMediaCodec_releaseOutputBuffer(codec_, static_cast<size_t>(bufferIndex), false);
        lab::Surface().Dropped();
        return;
    }
    const int64_t callNs = SteadyClockNowNs();
    const media_status_t released =
        AMediaCodec_releaseOutputBufferAtTime(codec_, static_cast<size_t>(bufferIndex), timestampNs);
    const int64_t queuedNs = SteadyClockNowNs();
    if (released != AMEDIA_OK)
    {
        NoteError("releaseOutputBufferAtTime", released);
        return;
    }
    // Its network receive and decoder submit, for the latency report to the Mac (XrApp): as AcquireFrame does.
    PendingFrameMetadata metadata = {};
    ConsumeSubmittedFrameMetadata(ptsUs, &metadata);
    lab::Surface().Released({ptsUs, timestampNs, queuedNs, outputNs, metadata.receiveTimeNs, metadata.submitTimeNs},
                            queuedNs - callNs);
}
#endif

void VideoDecoder::OutputThreadMain()
{
    LOGI("Decoder output thread started");
    while (outputThreadRunning_.load())
    {
        if (codec_ == nullptr)
        {
            break;
        }
        FlushOutputToSurface(1000);
    }
    LOGI("Decoder output thread ended");
}

bool VideoDecoder::AcquireFrame(DecodedFrame* outFrame, int (*releasePrevious)(void*), void* context)
{
    if (codec_ == nullptr || imageReader_ == nullptr || outFrame == nullptr)
    {
        return false;
    }

    // Acquire the latest decoded image (drops older images automatically)
    AImage* nextImage = nullptr;
    media_status_t status = AImageReader_acquireLatestImage(imageReader_, &nextImage);
    if (status != AMEDIA_OK || nextImage == nullptr)
    {
        return false;  // No image available yet
    }

    // Get AHardwareBuffer for zero-copy GPU rendering
    AHardwareBuffer* hwBuffer = nullptr;
    status = AImage_getHardwareBuffer(nextImage, &hwBuffer);
    if (status != AMEDIA_OK || hwBuffer == nullptr)
    {
        LOGE("Failed to get AHardwareBuffer from AImage: %d", status);
        AImage_delete(nextImage);
        return false;
    }

    if (currentImage_ != nullptr)
    {
        const int releaseFence = releasePrevious != nullptr ? releasePrevious(context) : -1;
        if (releaseFence >= 0)
        {
            AImage_deleteAsync(currentImage_, releaseFence);
        }
        else
        {
            AImage_delete(currentImage_);
        }
    }
    currentImage_ = nextImage;
    const uint32_t outputFramesReleased = outputFramesReleasedSinceAcquire_.exchange(0);

    // Get timestamp
    int64_t timestampNs = 0;
    AImage_getTimestamp(currentImage_, &timestampNs);

    int32_t imageWidth = 0;
    int32_t imageHeight = 0;
    if (AImage_getWidth(currentImage_, &imageWidth) != AMEDIA_OK || imageWidth <= 0)
    {
        imageWidth = static_cast<int32_t>(maxWidth_);
    }
    if (AImage_getHeight(currentImage_, &imageHeight) != AMEDIA_OK || imageHeight <= 0)
    {
        imageHeight = static_cast<int32_t>(maxHeight_);
    }

    AImageCropRect cropRect = {};
    if (AImage_getCropRect(currentImage_, &cropRect) != AMEDIA_OK ||
        cropRect.right <= cropRect.left || cropRect.bottom <= cropRect.top)
    {
        cropRect.left = 0;
        cropRect.top = 0;
        cropRect.right = imageWidth;
        cropRect.bottom = imageHeight;
    }

    // Log first few frames for diagnostics
    static uint32_t frameCount = 0;
    frameCount++;
    AHardwareBuffer_Desc desc;
    AHardwareBuffer_describe(hwBuffer, &desc);
    if (frameCount <= 5 || frameCount % 300 == 0)
    {
        LOGI("AHardwareBuffer frame #%u: %ux%u format=0x%x stride=%u layers=%u "
             "usage=0x%llx crop=[%d,%d - %d,%d] ts=%lld",
             frameCount, desc.width, desc.height, desc.format, desc.stride,
             desc.layers, (unsigned long long)desc.usage,
             cropRect.left, cropRect.top, cropRect.right, cropRect.bottom,
             (long long)(timestampNs / 1000));
    }

#if OXRSYS_LAB
    if (LabLogs() && !labBufferLogged_.exchange(true))
    {
        LOGI("LAB decoder first buffer: %ux%u format=0x%x stride=%u layers=%u usage=0x%llx crop=[%d,%d - %d,%d]",
             desc.width, desc.height, desc.format, desc.stride, desc.layers, (unsigned long long)desc.usage,
             cropRect.left, cropRect.top, cropRect.right, cropRect.bottom);
    }
#endif
    outFrame->hardwareBuffer = hwBuffer;
    outFrame->presentationTimeUs = timestampNs / 1000;  // ns → us
    outFrame->bufferWidth = desc.width;
    outFrame->bufferHeight = desc.height;
    outFrame->bufferStride = desc.stride;
    outFrame->cropLeft = cropRect.left;
    outFrame->cropTop = cropRect.top;
    outFrame->cropRight = cropRect.right;
    outFrame->cropBottom = cropRect.bottom;
    outFrame->localAcquireTimeNs = SteadyClockNowNs();
    outFrame->readerGeneration = readerGeneration_;
    outFrame->skippedFramesBeforeAcquire = outputFramesReleased > 0 ? (outputFramesReleased - 1) : 0;
    skippedFramesBeforeAcquire_.fetch_add(outFrame->skippedFramesBeforeAcquire);

    PendingFrameMetadata metadata = {};
    if (ConsumeSubmittedFrameMetadata(outFrame->presentationTimeUs, &metadata))
    {
        outFrame->localReceiveTimeNs = metadata.receiveTimeNs;
        outFrame->localSubmitTimeNs = metadata.submitTimeNs;
        outFrame->localDecoderOutputTimeNs = metadata.outputTimeNs;
        outFrame->alphaBlend = metadata.alphaBlend;
    }

    return true;
}

void VideoDecoder::ReleaseFrame()
{
    if (currentImage_ != nullptr)
    {
        AImage_delete(currentImage_);
        currentImage_ = nullptr;
    }
}

void VideoDecoder::RememberSubmittedFrame(int64_t presentationTimeUs, int64_t receiveTimeNs,
                                          int64_t submitTimeNs, bool alphaBlend)
{
    std::lock_guard<std::mutex> lock(metadataMutex_);

    for (PendingFrameMetadata& metadata : pendingFrames_)
    {
        if (metadata.presentationTimeUs == presentationTimeUs)
        {
            metadata.receiveTimeNs = metadata.receiveTimeNs == 0
                ? receiveTimeNs
                : std::min(metadata.receiveTimeNs, receiveTimeNs);
            metadata.submitTimeNs = std::max(metadata.submitTimeNs, submitTimeNs);
            metadata.alphaBlend = metadata.alphaBlend || alphaBlend;
            return;
        }
    }

    pendingFrames_.push_back({presentationTimeUs, receiveTimeNs, submitTimeNs, 0, alphaBlend});
    while (pendingFrames_.size() > 64)
    {
        pendingFrames_.pop_front();
    }
}

// Decoder output thread. For the phase lock (FrameTiming): when the picture left the decoder.
void VideoDecoder::NoteDecoderOutput(int64_t presentationTimeUs, int64_t outputTimeNs)
{
    std::lock_guard<std::mutex> lock(metadataMutex_);
    for (PendingFrameMetadata& metadata : pendingFrames_)
    {
        if (metadata.presentationTimeUs == presentationTimeUs)
        {
            metadata.outputTimeNs = metadata.outputTimeNs == 0 ? outputTimeNs : metadata.outputTimeNs;
            return;
        }
    }
}

bool VideoDecoder::ConsumeSubmittedFrameMetadata(int64_t presentationTimeUs,
                                                 PendingFrameMetadata* outMetadata)
{
    std::lock_guard<std::mutex> lock(metadataMutex_);
    while (!pendingFrames_.empty())
    {
        PendingFrameMetadata metadata = pendingFrames_.front();
        pendingFrames_.pop_front();

        if (metadata.presentationTimeUs == presentationTimeUs)
        {
            if (outMetadata != nullptr)
            {
                *outMetadata = metadata;
            }
            return true;
        }
    }

    return false;
}

} // namespace oxr
