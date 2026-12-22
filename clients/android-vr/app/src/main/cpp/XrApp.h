// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <openxr/openxr.h>
#if OXRSYS_LAB
#include <ctime>
#include <jni.h>
#include <openxr/openxr_platform.h>

#include "LabPerf.h"
#include <SamplePhase.h>
#include "LabRun.h"
#include "LabSurface.h"
#include "LabYuvFit.h"
#if OXRSYS_LAB_MOTION
#include "LabMotion.h"
#endif
#endif

#include "NetworkReceiver.h"
#include "QuestAudioPlayer.h"
#include "QuestPassthroughAlphaPolicy.h"
#include "QuestShellInteraction.h"
#include "QuestStreamLink.h"
#include "TrackingSender.h"
#include "VideoDecoder.h"

struct android_app;

// Tracking samples per display refresh (ALVR polls at three times the refresh as well; ALVR is MIT licensed, the idea
// only is taken). 1: the frame loop sends its one sample as before. More: a thread of its own sends the frame loop's
// sample at once and then locates and sends the others, evenly spaced over the refresh, so that the Mac finds a fresh
// sample whenever its own frame starts.
#ifndef OXRSYS_TRACKING_SAMPLES_PER_REFRESH
#define OXRSYS_TRACKING_SAMPLES_PER_REFRESH 3
#endif
static_assert(OXRSYS_TRACKING_SAMPLES_PER_REFRESH >= 1 && OXRSYS_TRACKING_SAMPLES_PER_REFRESH <= 8,
              "tracking samples per refresh: 1 to 8");

namespace oxr
{

/**
 * Main OpenXR application for the streaming client.
 *
 * Manages the OpenXR session lifecycle on the headset:
 * - Creates XrInstance with EGL/OpenGL ES, XrSession, XrSwapchains
 * - Discovers the macOS server via UDP broadcast
 * - Receives H.264/H.265 video frames, decodes, and blits to swapchains
 * - Sends head/controller tracking data back to the server
 */
class XrApp
{
public:
    XrApp() = default;
    ~XrApp() = default;

    // Non-copyable
    XrApp(const XrApp&) = delete;
    XrApp& operator=(const XrApp&) = delete;

    bool Initialize(struct android_app* app);
    void RunFrame();
    void Shutdown();

    bool IsRunning() const { return running_; }
    bool IsSessionActive() const { return sessionRunning_; }
#if OXRSYS_LAB
    // The end of a lab run: last clock comparison, Exit event, then no more network.
    void StopForLab();
#endif

private:
    enum class TransportMode
    {
        WifiUdp,
        UsbAdbTcp,
        UsbNetworkUdp, // WiFi UDP path over the USB network (CDC-NCM) link
    };

    enum class ConnectionState
    {
        Disconnected,
        Discovering,
        Connecting,
        Connected,
    };

    bool CreateInstance(struct android_app* app);
    bool InitEgl();
    bool EnsureEglContextCurrent();
    bool CreateSession();
    bool CreateSwapchains();
    void DestroySwapchains();
    bool InitializeHandTracking();
    bool InitializePassthrough();
    bool InitializeFoveation();
    bool InitializeDisplayRefreshRate(float preferredRefreshRateHz);
    bool RefreshCurrentDisplayRate(const char* context, bool logIfUnavailable = false);
    void LogRefreshReached();
    void ApplyClientFoveationPreset(protocol::ClientFoveationPreset preset);
    void ShutdownFoveation();
    void ShutdownPassthrough();
    void ShutdownHandTracking();
    void HandleSessionStateChange(XrSessionState newState);

    void StartNetworking();
    void StopNetworking();
    void LoadRememberedWifiServer();
    void RememberWifiServer(const char* serverIp);
    void ResetConnection(const char* reason);
    void OnConnectionLost(const char* reason);
    bool IsConnected() const { return connectionState_.load() == ConnectionState::Connected; }
    bool HasServerConnection() const
    {
        ConnectionState state = connectionState_.load();
        return state == ConnectionState::Connecting || state == ConnectionState::Connected;
    }

    void OnServerFound(const protocol::ServerAnnounce& server, const char* serverIp);
    void ApplyPendingServerDiscovery();
    void ClearPendingServerDiscovery();
    void ConfigureServerConnection(const protocol::ServerAnnounce& server, const char* serverIp,
                                   TransportMode transportMode);
    // A USB ADB control connection that answered with a ServerAnnounce (socket -1 otherwise).
    struct UsbAdbProbe
    {
        int socket = -1;
        protocol::ServerAnnounce server = {};
    };
    static UsbAdbProbe ProbeUsbAdbServer(bool logUnavailable);
    bool AdoptUsbAdbProbe(const UsbAdbProbe& probe);
    void DiscardUsbAdbProbe();
    bool TryStartUsbAdbTransport(bool logUnavailable = true);
    void RetryUsbAdbTransportIfNeeded();
    bool OpenControlSocket(const char* serverIp);
    static int OpenUsbControlSocket();
    bool HasControlTcpSocket() const;
    bool SendControlTcpRecord(protocol::TcpRecordType type, const void* payload,
                              size_t payloadSize);
    void CloseControlSocket();
    bool OpenUsbSpatialSocket(uint16_t spatialPort);
    void CloseSpatialSocket();
    void CompleteServerConnectionIfReady();
    void SendClientConnect(const char* serverIp);
    void StartControlReceiver();
    void StopControlReceiver();
    void ControlReceiveThreadMain();
    void HandleControlPayload(const uint8_t* data, size_t size);
    void ApplyPendingHaptics();
    void HandleStreamConfigUpdate(const protocol::StreamConfigUpdate& update);
    void StartStreamConfigWorker();
    void StopStreamConfigWorker();
    void StreamConfigWorkerMain();
    void ApplyCompletedStreamConfigUpdate();
    void ApplyStreamConfigParameters(const protocol::StreamConfigUpdate& update);
    void SendStreamConfigAck(const protocol::StreamConfigUpdate& update, uint8_t status);
    void SendLatencyReport();
    void SendFrameTiming();
    void RequestKeyframe(uint32_t reasonFlags, uint32_t detail, bool ignoreCooldown = false);
    // Render thread: has a new decoder built when the current one has stopped working (DecoderHealth.h), and asks for
    // a keyframe when it is there.
    void RebuildDecoderIfDead(int64_t nowNs);
    // Stream config worker: builds it.
    void RebuildDecoderOnWorker(decoder_health::Rebuild why);
    float GetCurrentRefreshRateHz() const;
    void OnNalUnitReceived(const uint8_t* data, size_t size,
                           int64_t timestampNs, int64_t receiveTimeNs, uint8_t flags, uint8_t codec);

    bool RenderFrame(XrTime predictedDisplayTime, bool* swapchainsReady = nullptr);
    void BlitVideoToSwapchain(int eye);
    bool CreateShellResources();
    void DestroyShellResources();
    void ReleaseShellForStream(bool keepPassthrough);
    void RenderShellToSwapchain(int eye, bool transparentBackground);
    void ClearSwapchain(int eye, float r, float g, float b);
    XrPosef BuildEyePoseFromRenderPose(const NetworkReceiver::RenderPose& renderPose,
                                       int eye) const;
    XrPosef BuildCurrentHeadPose() const;
    bool ResolveRenderPoseForFrame(int64_t presentationTimeUs,
                                   NetworkReceiver::RenderPose* renderPose,
                                   bool* usedFallback);
    void UpdateReprojectionWarp(bool reusingFrame);
    protocol::TrackingPacket BuildTrackingPacket(XrTime predictedDisplayTime);
    void SendTracking(const protocol::TrackingPacket& packet);
#if OXRSYS_LAB
    bool SendTrackingPacket(const protocol::TrackingPacket& packet, lab::QuestSample* sample);
#else
    bool SendTrackingPacket(const protocol::TrackingPacket& packet);
#endif

    // The tracking thread (OXRSYS_TRACKING_SAMPLES_PER_REFRESH > 1). The frame loop hands over its sample of each
    // refresh; the thread sends it and adds the others. It runs only while the session runs: it is stopped before
    // OpenXR handles that it uses are destroyed.
    struct TrackingRefresh
    {
        protocol::TrackingPacket packet = {}; // the frame loop's sample; buttons and the like for the others too
        int64_t sampleNs = 0;                 // steady clock, just before the frame loop's xrLocateViews
        int64_t leadNs = 0;                   // predicted display time minus sampleNs: the others predict as far
        int64_t periodNs = 0;
        uint64_t serial = 0;
#if OXRSYS_LAB
        lab::QuestSample sample = {};         // of the frame loop's sample
#if OXRSYS_LAB_MOTION
        bool pathOn = false;
        int64_t pathStartNs = 0;              // display time of PathStart; 0: not yet
#endif
#endif
    };
    void PublishTrackingRefresh(const TrackingRefresh& refresh);
    void StopTrackingThread();
    void TrackingThreadMain();
    // Locates head, controllers and hands for one more sample, predicted for target (OpenXR time).
    bool LocateTrackingSample(XrTime target, protocol::TrackingPacket* packet, uint32_t* viewStateFlags,
                              XrView views[2]);
    std::thread trackingThread_;
    std::mutex trackingThreadMutex_;
    std::condition_variable trackingThreadWake_;
    TrackingRefresh trackingRefresh_;     // guarded
    bool trackingRefreshValid_ = false;   // guarded
    bool trackingThreadStop_ = false;     // guarded
    uint64_t trackingRefreshSerial_ = 0;  // frame loop
    int64_t lastTrackingSampleId_ = 0;    // tracking thread
    // trackingSender_ between the frame loop, which makes, connects and ends it, and the tracking thread.
    std::mutex trackingSenderMutex_;
    void UpdateShellPose();
    void UpdateShellInteractions();
    bool SetShellPassthroughActive(bool active);
    bool CanUseShellPassthrough() const;
    quest_passthrough::AlphaKeyDecision EvaluatePassthroughAlphaKey() const;
    void SetShellStatusText(std::string text);
    std::string ShellStatusText() const;

    bool SetupActions();

    // OpenXR
    XrInstance instance_ = XR_NULL_HANDLE;
    XrSystemId systemId_ = XR_NULL_SYSTEM_ID;
    XrSession session_ = XR_NULL_HANDLE;
    XrSpace appSpace_ = XR_NULL_HANDLE;
    XrSpace viewSpace_ = XR_NULL_HANDLE;  // For velocity-based tracking
    bool handTrackingExtensionAvailable_ = false;
    bool handTrackingSupported_ = false;
    PFN_xrCreateHandTrackerEXT xrCreateHandTrackerEXT_ = nullptr;
    PFN_xrDestroyHandTrackerEXT xrDestroyHandTrackerEXT_ = nullptr;
    PFN_xrLocateHandJointsEXT xrLocateHandJointsEXT_ = nullptr;
    XrHandTrackerEXT handTrackers_[2] = {};
    bool foveationAvailable_ = false;
    bool passthroughExtensionAvailable_ = false;
    bool passthroughSupported_ = false;
    bool foveationConfigurationAvailable_ = false;
    bool swapchainUpdateAvailable_ = false;
    bool displayRefreshRateAvailable_ = false;
    bool compositionLayerSettingsAvailable_ = false;
    bool colourSpaceAvailable_ = false;
    PFN_xrSetColorSpaceFB xrSetColorSpaceFB_ = nullptr;
    void TellColourSpace(); // after each xrBeginSession
    bool serverFoveationEyeCentered_ = false;
    PFN_xrCreateFoveationProfileFB xrCreateFoveationProfileFB_ = nullptr;
    PFN_xrDestroyFoveationProfileFB xrDestroyFoveationProfileFB_ = nullptr;
    PFN_xrUpdateSwapchainFB xrUpdateSwapchainFB_ = nullptr;
    PFN_xrEnumerateDisplayRefreshRatesFB xrEnumerateDisplayRefreshRatesFB_ = nullptr;
    PFN_xrGetDisplayRefreshRateFB xrGetDisplayRefreshRateFB_ = nullptr;
    PFN_xrRequestDisplayRefreshRateFB xrRequestDisplayRefreshRateFB_ = nullptr;
    XrFoveationProfileFB foveationProfile_ = XR_NULL_HANDLE;
    PFN_xrCreatePassthroughFB xrCreatePassthroughFB_ = nullptr;
    PFN_xrDestroyPassthroughFB xrDestroyPassthroughFB_ = nullptr;
    PFN_xrPassthroughStartFB xrPassthroughStartFB_ = nullptr;
    PFN_xrPassthroughPauseFB xrPassthroughPauseFB_ = nullptr;
    PFN_xrCreatePassthroughLayerFB xrCreatePassthroughLayerFB_ = nullptr;
    PFN_xrDestroyPassthroughLayerFB xrDestroyPassthroughLayerFB_ = nullptr;
    PFN_xrPassthroughLayerResumeFB xrPassthroughLayerResumeFB_ = nullptr;
    PFN_xrPassthroughLayerPauseFB xrPassthroughLayerPauseFB_ = nullptr;
    PFN_xrPassthroughLayerSetStyleFB xrPassthroughLayerSetStyleFB_ = nullptr;
    XrPassthroughFB passthrough_ = XR_NULL_HANDLE;
    XrPassthroughLayerFB passthroughLayer_ = XR_NULL_HANDLE;
    bool passthroughRunning_ = false;
    bool passthroughLayerRunning_ = false;

    // Controller actions
    XrActionSet actionSet_ = XR_NULL_HANDLE;
    bool actionSetAttached_ = false;
    XrAction gripPoseAction_ = XR_NULL_HANDLE;
    XrAction aimPoseAction_ = XR_NULL_HANDLE;
    XrAction triggerAction_ = XR_NULL_HANDLE;
    XrAction gripAction_ = XR_NULL_HANDLE;
    XrAction thumbstickAction_ = XR_NULL_HANDLE;
    XrAction thumbstickClickAction_ = XR_NULL_HANDLE;
    XrAction aButtonAction_ = XR_NULL_HANDLE;
    XrAction bButtonAction_ = XR_NULL_HANDLE;
    XrAction menuAction_ = XR_NULL_HANDLE;
    XrAction hapticAction_ = XR_NULL_HANDLE;
    XrSpace gripSpaces_[2] = {};     // [0]=left, [1]=right
    XrSpace aimSpaces_[2] = {};      // [0]=left, [1]=right
    XrPath handPaths_[2] = {};       // /user/hand/left, /user/hand/right

    XrSwapchain swapchains_[2] = {};
    std::vector<uint32_t> swapchainImages_[2]; // GL texture names per eye
    uint32_t swapchainWidth_ = 0;
    uint32_t swapchainHeight_ = 0;

    XrViewConfigurationView viewConfigs_[2] = {};
    XrView views_[2] = {{XR_TYPE_VIEW}, {XR_TYPE_VIEW}};
    char headsetSystemName_[XR_MAX_SYSTEM_NAME_SIZE] = "Android XR Headset";

    XrSessionState sessionState_ = XR_SESSION_STATE_UNKNOWN;
    bool sessionRunning_ = false;
    bool running_ = false;

    // EGL
    EGLDisplay eglDisplay_ = EGL_NO_DISPLAY;
    EGLContext eglContext_ = EGL_NO_CONTEXT;
    EGLConfig eglConfig_ = nullptr;

    // EGL extension function pointers (for AHardwareBuffer → EGLImage → GL texture)
    PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC eglGetNativeClientBufferANDROID_ = nullptr;
    PFNEGLCREATEIMAGEKHRPROC eglCreateImageKHR_ = nullptr;
    PFNEGLDESTROYIMAGEKHRPROC eglDestroyImageKHR_ = nullptr;
    PFNGLEGLIMAGETARGETTEXTURE2DOESPROC glEGLImageTargetTexture2DOES_ = nullptr;

    // Video rendering (GL resources)
    GLuint videoTexture_ = 0;       // GL_TEXTURE_EXTERNAL_OES for decoded video
    GLuint blitProgram_ = 0;
    GLuint blitVao_ = 0;
    GLuint blitVbo_ = 0;
    GLuint shellProgram_ = 0;
    GLuint shellVao_ = 0;
    GLuint shellVbo_ = 0;
    GLuint fbo_ = 0;               // Framebuffer for blit-to-swapchain
    GLint blitTextureUniform_ = -1;
    GLint blitEyeSourceMinUniform_ = -1;
    GLint blitEyeSourceMaxUniform_ = -1;
    GLint blitLogicalTexelSizeUniform_ = -1;
    GLint blitFoveatedEncodingEnabledUniform_ = -1;
    GLint blitClientUpscalingEnabledUniform_ = -1;
    GLint blitUpscaleEdgeThresholdUniform_ = -1;
    GLint blitUpscaleSharpnessUniform_ = -1;
    GLint blitFoveationCenterSizeUniform_ = -1;
    GLint blitFoveationCenterShiftUniform_ = -1;
    GLint blitFoveationEdgeRatioUniform_ = -1;
    GLint blitFoveationEyeSizeRatioUniform_ = -1;
    GLint blitReprojectionWarpEnabledUniform_ = -1;
    GLint blitReprojectionWarpOffsetUniform_ = -1;
    GLint blitPassthroughAlphaEnabledUniform_ = -1;
    GLint blitPackedAlphaEnabledUniform_ = -1;
    GLint blitAlphaOriginUniform_ = -1;
    GLint blitContentTexelSizeUniform_ = -1;
    GLint blitAlphaTileSizeUniform_ = -1;
    GLint shellMvpUniform_ = -1;

    // Networking
    std::unique_ptr<NetworkReceiver> networkReceiver_;
    std::unique_ptr<TrackingSender> trackingSender_;
    std::unique_ptr<VideoDecoder> videoDecoder_;
    std::mutex videoDecoderMutex_;
    int controlSocket_ = -1;
    mutable std::mutex controlTcpSendMutex_;
    int controlTcpSocket_ = -1;
    int spatialTcpSocket_ = -1;
    std::thread controlReceiveThread_;
    std::atomic<bool> controlReceiveRunning_{false};
    TransportMode transportMode_ = TransportMode::WifiUdp;

    std::atomic<ConnectionState> connectionState_{ConnectionState::Disconnected};
    std::atomic<bool> needsReconnect_{false};
    std::atomic<bool> shellPendingNetworkReset_{false};
    std::chrono::steady_clock::time_point lastUsbAdbRetryTime_;
    uint32_t usbAdbRetryAttempts_ = 0;
    std::future<UsbAdbProbe> usbAdbProbe_;
    char serverIp_[64] = {};
    // Last server that streamed over Wi-Fi, persisted in the app's internal storage.
    std::string rememberedServerPath_;
    std::string rememberedServerIp_;
    uint16_t serverVideoPort_ = 0;
    uint16_t serverTrackingPort_ = 0;
    uint16_t serverSpatialPort_ = 0;
    uint16_t serverAudioPort_ = 0; // 0: this server sends no sound
    quest_audio::AudioPlayer audioPlayer_;
    uint32_t decoderEncodedWidth_ = 0;
    uint32_t decoderEncodedHeight_ = 0;
    std::atomic<protocol::VideoCodec> activeVideoCodec_{protocol::VideoCodec::H265};
    std::chrono::steady_clock::time_point connectionTime_;
    mutable std::mutex shellStatusMutex_;
    std::string shellStatusText_ = "Searching for runtime";
    // Why the last session ended (a string literal), turned into shellHint_ on reconnect.
    std::atomic<const char*> lastConnectionLossReason_{nullptr};
    quest_link::ShellHint shellHint_;
    char serverName_[64] = {};

    // Discovered UDP server announcement queued from DiscoveryThread and applied on the OpenXR
    // frame thread so OpenXR calls, connection state, and thread launches stay single-threaded.
    struct PendingServerDiscovery
    {
        protocol::ServerAnnounce server = {};
        std::string serverIp;
        TransportMode transportMode = TransportMode::WifiUdp;
    };
    std::mutex pendingDiscoveryMutex_;
    PendingServerDiscovery pendingDiscovery_;
    bool hasPendingDiscovery_ = false;

    // Aspect-ratio-correct blit viewport (computed in ConfigureServerConnection)
    uint32_t blitWidth_ = 0;
    uint32_t blitHeight_ = 0;
    int32_t blitOffsetX_ = 0;
    int32_t blitOffsetY_ = 0;
    float macEyeAspect_ = 0.0f;

    // Decoded frame state
    std::atomic<uint32_t> videoWidth_{0};
    std::atomic<uint32_t> videoHeight_{0};
    bool hasVideoTexture_ = false;  // True once we've bound at least one decoded frame
    std::chrono::steady_clock::time_point lastVideoFrameTime_;  // Detect stream loss
    float videoContentUMin_ = 0.0f;
    float videoContentUMax_ = 1.0f;
    float videoContentVMin_ = 0.0f;
    float videoContentVMax_ = 1.0f;
    uint32_t videoContentWidth_ = 0;
    uint32_t videoContentHeight_ = 0;
    std::atomic<bool> streamHasPackedAlpha_{false};
    uint32_t clientRefreshRateHz_ = 90;
    uint32_t requestedRefreshRateHz_ = 0; // 0 = no refresh change requested
    std::chrono::steady_clock::time_point refreshRequestTime_;
    XrSession refreshRequestSession_ = XR_NULL_HANDLE; // the session that requestedRefreshRateHz_ belongs to
    bool refreshReachLogged_ = true; // the line on how long the requested rate took to come is written
    // Set when the sockets are ready and only ClientConnect is missing. RunFrame() sends it once
    // the requested display refresh is active, because the server keeps that rate for the session.
    std::atomic<bool> clientConnectPending_{false};
    protocol::ClientFoveationPreset clientFoveationPreset_ =
        protocol::ClientFoveationPreset::Off;
    // Foveation preset requested by the server, applied on the render thread in RunFrame().
    // The FB foveation functions touch swapchains_/session_ and MUST NOT run on the discovery
    // thread — doing so races the render thread's session teardown on reconnect and crashes
    // (SIGSEGV in ShutdownFoveation). -1 means nothing pending.
    std::atomic<int> pendingFoveationPreset_{-1};
    // The foveation preset currently applied to the live swapchains (-1 = none applied yet).
    // Re-applying the same preset tears down a live foveation profile and rebuilds it every
    // reconnect; the Meta driver faults destroying a profile still bound to valid swapchains, so
    // we skip the churn unless the preset actually changed. Reset to -1 when the session stops so
    // a fresh session re-applies. Touched only on the render thread.
    int appliedFoveationPreset_ = -1;
    protocol::ClientReprojectionMode clientReprojectionMode_ =
        protocol::ClientReprojectionMode::Pose;
    bool serverFoveatedEncodingEnabled_ = false;
    bool clientUpscalingEnabled_ = false;
    bool serverMixedRealityPassthroughEnabled_ = false;
    bool hasObservedProtocolAlphaFrame_ = false;
    bool loggedTransparentClearFallback_ = false;
    float foveationCenterSizeX_ = 1.0f;
    float foveationCenterSizeY_ = 1.0f;
    float foveationCenterShiftX_ = 0.0f;
    float foveationCenterShiftY_ = 0.0f;
    float foveationEdgeRatioX_ = 1.0f;
    float foveationEdgeRatioY_ = 1.0f;
    float foveationEyeWidthRatio_ = 1.0f;
    float foveationEyeHeightRatio_ = 1.0f;
    float decodedTexelWidth_ = 1.0f;
    float decodedTexelHeight_ = 1.0f;
    std::mutex pendingHapticsMutex_;
    std::array<protocol::HapticsCommand, 2> pendingHaptics_ = {};
    std::array<bool, 2> hasPendingHaptics_ = {};
    std::mutex pendingStreamConfigMutex_;
    std::condition_variable pendingStreamConfigCv_;
    protocol::StreamConfigUpdate pendingStreamConfigUpdate_;
    decoder_health::Rebuild pendingDecoderRebuild_ = decoder_health::Rebuild::No; // for the worker, under that mutex
    bool hasPendingStreamConfigUpdate_ = false;
    std::mutex completedStreamConfigMutex_;
    protocol::StreamConfigUpdate completedStreamConfigUpdate_;
    bool hasCompletedStreamConfigUpdate_ = false;
    bool completedStreamConfigAccepted_ = false;
    bool completedStreamConfigDecoderKept_ = false;
    protocol::StreamConfigUpdate frameDeferredStreamConfig_ = {};
    std::chrono::steady_clock::time_point frameDeferredStreamConfigSince_ = {};
    bool hasFrameDeferredStreamConfig_ = false;
    std::thread streamConfigWorkerThread_;
    std::atomic<bool> streamConfigWorkerRunning_{false};
    std::atomic<uint32_t> streamConfigWorkerSequence_{0};
    std::atomic<uint32_t> streamConfigSequence_{0};
    int64_t predictedDisplayPeriodNs_ = 11111111;
    int64_t lastFrameReceiveTimeNs_ = 0;
    int64_t lastFrameSubmitTimeNs_ = 0;
    int64_t lastFrameAcquireTimeNs_ = 0;
    // Phase lock of the Mac's frames (FrameTiming): frame thread only.
    int64_t frameWakeNs_ = 0;                 // return of this refresh's xrWaitFrame
    int64_t frameWakeLeadNs_ = 0;             // its predictedDisplayTime minus frameWakeNs_ on the XrTime clock
    bool frameWakeLeadWarned_ = false;        // the one warning about a lead outside 1-200 ms is written
#if OXRSYS_LAB
    int64_t xrMinusSteadyNs_ = 0;             // XrTime minus steady_clock, measured once (lab builds)
    bool xrMinusSteadyKnown_ = false;
#endif
    uint32_t refreshesSinceNewPicture_ = 0;   // drawn refreshes since the last new picture, this one included
    uint32_t frameTimingSequence_ = 0;        // per connection
    bool frameTimingPending_ = false;
    protocol::FrameTiming pendingFrameTiming_ = {};
    int64_t lastReportedAcquireTimeNs_ = 0;
    uint32_t skippedDecodedFrames_ = 0;
    struct PresentedVideoFrame
    {
        bool valid = false;
        GLuint texture = 0;
        int64_t presentationTimeUs = 0;
        int64_t localReceiveTimeNs = 0;
        int64_t localSubmitTimeNs = 0;
        int64_t localAcquireTimeNs = 0;
        NetworkReceiver::RenderPose renderPose = {};
        bool hasRenderPose = false;
        bool alphaBlend = false;
        XrPosef headsetPoseAtPresentation = {
            {0.0f, 0.0f, 0.0f, 1.0f},
            {0.0f, 0.0f, 0.0f}
        };
        uint32_t consecutiveReuses = 0;
    };
    PresentedVideoFrame presentedVideoFrame_;
    NetworkReceiver::RenderPose currentRenderPose_;
    bool hasCurrentRenderPose_ = false;
    bool reprojectionWarpEnabled_ = false;
    float reprojectionWarpOffsetX_ = 0.0f;
    float reprojectionWarpOffsetY_ = 0.0f;
    uint32_t reprojectedFramesSinceLastReport_ = 0;
    uint32_t renderPoseFallbacksSinceLastReport_ = 0;
    uint32_t staleFrameReusesSinceLastReport_ = 0;
    uint32_t renderPoseHitCount_ = 0;
    uint32_t renderPoseMissCount_ = 0;
    std::chrono::steady_clock::time_point lastRenderPoseLogTime_;
    std::chrono::steady_clock::time_point lastLatencyReportTime_;
    std::chrono::steady_clock::time_point lastKeyframeRequestTime_;
    uint32_t lastObservedDroppedFrames_ = 0;
    // Video packet arrival, tracked apart from decoded frames to tell a lossy link from a lost one.
    uint32_t lastObservedPacketsReceived_ = 0;
    int64_t lastPacketProgressNs_ = 0;
    int64_t lastClientConnectSentNs_ = 0;
    // StreamIdle and ConnectResult from the control receive thread, read by the frame loop.
    std::mutex serverRepliesMutex_;
    quest_link::ServerReplies serverReplies_;

    struct LatencySamples
    {
        std::vector<double> receiveToSubmitMs;
        std::vector<double> submitToDecodeMs;
        std::vector<double> decodeToCompositorMs;
        std::vector<double> totalClientMs;
        std::vector<double> frameAgeMs;
    } latencySamples_;

    // Diagnostic counters
    std::atomic<uint64_t> nalUnitsReceived_{0};
    std::atomic<uint32_t> pendingDecoderSubmitFailures_{0};
    // Set when a NAL unit could not be queued to the decoder; cleared by the next keyframe.
    std::atomic<bool> decoderAwaitingKeyframe_{false};
    // Set when a piece of a keyframe could not be queued: ask again at once, without the cooldown.
    std::atomic<bool> keyframeSubmitFailed_{false};
    uint32_t decodedFrameCount_ = 0;
    int64_t lastDecoderRebuildNs_ = 0;        // render thread: when a rebuild was last asked for
    decoder_health::Drawing decoderDrawing_;  // render thread: when RenderFrame asked the decoder for pictures
    uint32_t decoderRebuilds_ = 0;            // render thread, per connection
    bool decoderRebuildPending_ = false;      // render thread: asked for, the worker has not answered yet
    enum class DecoderRebuildResult
    {
        None,
        Rebuilt,
        NotDone,
    };
    std::atomic<DecoderRebuildResult> decoderRebuildResult_{DecoderRebuildResult::None}; // worker -> render thread

    struct ShellControllerInput
    {
        bool active = false;
        bool aimActive = false;
        XrPosef gripPose = {{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
        XrPosef aimPose = {{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
        float triggerValue = 0.0f;
        quest_shell::Ray ray = {};
        quest_shell::ControllerClickState clickState = {};
    };
    struct ShellHandInput
    {
        bool active = false;
        quest_shell::Vec3 indexTip = {};
        quest_shell::Ray ray = {};
        float pinchValue = 0.0f;
        quest_shell::ControllerClickState pinchClickState = {};
        std::array<bool, XR_HAND_JOINT_COUNT_EXT> jointActive = {};
        std::array<quest_shell::Vec3, XR_HAND_JOINT_COUNT_EXT> joints = {};
    };
    ShellControllerInput shellControllers_[2];
    ShellHandInput shellHands_[2];
    quest_shell::PanelLayout shellPanelLayout_;
    bool shellPanelInitialized_ = false;
    bool shellPassthroughMode_ = false;
    bool appSpaceIsStage_ = false;
    float shellFloorY_ = 0.0f;
    quest_shell::ButtonId shellHoveredButton_ = quest_shell::ButtonId::None;

#if OXRSYS_LAB
    // OpenXR time against CLOCK_MONOTONIC, for the records.
    bool RecordClockOffset();
    PFN_xrConvertTimespecTimeToTimeKHR xrConvertTimespecTimeToTimeKHR_ = nullptr;
    bool labClockOffsetRecorded_ = false;        // at least once
    int64_t labClockOffsetDueNs_ = 0;            // display time of the next comparison
    lab::QuestSample labSample_;                 // of this refresh
    bool labRenderPoseFallback_ = false;         // of the picture being shown
    int64_t labShownPresentationTimeUs_ = 0;     // last picture shown
#if OXRSYS_LAB_MOTION
    lab::Injector labInjector_;
#endif
    // Lab word "samplephase", and without an order (SamplePhase.h): the Mac's reports place one tracking sample of each
    // refresh just before its pose read. Reports come on a control thread, the plan is made on the tracking thread.
    std::mutex samplePhaseMutex_;
    oxr::sample_phase::Scheduler samplePhase_;         // guarded by samplePhaseMutex_
    std::atomic<int64_t> samplePhasePeriodNs_{0};     // the display period, from the tracking thread
    void NoteSampleSent(const lab::QuestSample& sample, int64_t anchorNs, int64_t dueNs, bool extra);

    // Lab options of LabPerf.h. P1: performance levels; P3: thread of the frame loop. Session start, frame thread.
    void LabApplyPerfSettings();
    PFN_xrPerfSettingsSetPerformanceLevelEXT xrPerfSettingsSetPerformanceLevelEXT_ = nullptr;
    PFN_xrSetAndroidApplicationThreadKHR xrSetAndroidApplicationThreadKHR_ = nullptr;
    // Lab word "yuvmatrix" (LabYuvFit.h): once per start, on the picture that is about to be drawn.
    void LabProbeYuvMatrix();
    bool labYuvProbed_ = false;
    // Lab word "colourspace": what the headset says about colours, once per start.
    void LabLogColourSpaces();
    bool labColourSpacesLogged_ = false;
    PFN_xrEnumerateColorSpacesFB xrEnumerateColorSpacesFB_ = nullptr;
    // P2 "fence": a GPU fence instead of glFinish before the previous picture goes back to the decoder. Returns the
    // fence's fd, or -1 after glFinish when no fence could be made. Called by AcquireFrame with this XrApp.
    static int LabReleasePrevious(void* app);
    bool labFenceAvailable_ = false;
    PFNEGLCREATESYNCKHRPROC eglCreateSyncKHR_ = nullptr;
    PFNEGLDESTROYSYNCKHRPROC eglDestroySyncKHR_ = nullptr;
    PFNEGLDUPNATIVEFENCEFDANDROIDPROC eglDupNativeFenceFDANDROID_ = nullptr;
    // P2 "cache": one EGLImage per decoder buffer, as Android's own SurfaceTexture keeps one per buffer slot. Each
    // entry holds a reference to its buffer, so that its address cannot be taken by another buffer while it is here.
    // Emptied when the decoder gets a new image reader, when the GL resources go, and when it is full.
    struct LabCachedImage
    {
        AHardwareBuffer* buffer = nullptr;
        EGLImageKHR image = EGL_NO_IMAGE_KHR;
        uint64_t lastUse = 0;
    };
    EGLImageKHR LabCachedImageFor(AHardwareBuffer* buffer, uint64_t readerGeneration, bool* made);
    void LabClearImageCache();
    std::vector<LabCachedImage> labImageCache_;
    uint64_t labImageCacheGeneration_ = 0;
    uint64_t labImageUses_ = 0;
    lab::PerfStats labPerfStats_;

    // Lab option "surface" (LabSurface.h): the decoder writes into a surface swapchain, read by the compositor when it
    // composes; nothing is drawn by the app while there is video. Session start, frame thread.
    bool LabStartSurface();
    void LabServeSurface();
    bool LabMakeSurfaceSwapchain(int32_t width, int32_t height);
    void LabDropSurfaceSwapchain();
    void LabDestroySurfaceSwapchain();
    void LabSurfaceRefused(XrResult endResult);
    void LabSurfaceLatency(const lab::SurfacePicture& picture, int64_t displayNs, int64_t displayPeriodNs);
    bool labSurfaceLatencySaid_ = false;
    void LabAwaitSurface(protocol::VideoCodec videoCodec);
    void LabSurfaceForNewSize(uint32_t width, uint32_t height);
    static constexpr int64_t kLabSurfaceWaitNs = 250'000'000; // a few refreshes of a frame thread that is not stuck
    static constexpr int64_t kLabSurfaceFramesRunNs = 100'000'000; // the frame thread ran a refresh this recently
    std::atomic<int64_t> labSurfaceServedNs_{0};
    int64_t LabSurfaceWaitNs() const;
    // The picture the compositor is expected to take for this refresh, with its pose. False: no video on the surface,
    // the normal path draws (the local shell).
    bool LabSurfaceFrame(XrTime displayTime);
    // The layer of this refresh: one projection view per eye, each half of the surface, or a quad per eye once the
    // runtime has refused the projection layer.
    uint32_t LabSurfaceLayers(XrCompositionLayerProjectionView views[2], XrCompositionLayerQuad quads[2],
                              const XrCompositionLayerBaseHeader** layers, uint32_t layerCount);
    void LabSurfaceEnded(XrTime displayTime, XrResult endResult, bool submitted);
    int64_t LabSurfaceSteadyNs(XrTime time) const { return time - labSurfaceXrMinusSteadyNs_; }
    PFN_xrCreateSwapchainAndroidSurfaceKHR xrCreateSwapchainAndroidSurfaceKHR_ = nullptr;
    JavaVM* labJavaVm_ = nullptr;
    bool labSurfaceAvailable_ = false;           // asked for, and the runtime has the extensions
    XrSwapchain labSurfaceSwapchain_ = XR_NULL_HANDLE;
    ANativeWindow* labSurfaceWindow_ = nullptr;  // a reference of ours (ANativeWindow_fromSurface)
    int32_t labSurfaceWidth_ = 0;
    int32_t labSurfaceHeight_ = 0;
    int64_t labSurfaceXrMinusSteadyNs_ = 0;
    enum class LabSurfaceKind
    {
        Projection, // the layer of the surface
        Quads,      // the runtime refused the projection layer: a quad per eye
        Off,        // it refused the quads too: the normal path again
    };
    LabSurfaceKind labSurfaceKind_ = LabSurfaceKind::Projection;
    bool labSurfaceLayer_ = false;               // this refresh submits the surface
    lab::SurfaceChoice labSurfaceChoice_;        // of this refresh
    int64_t labSurfaceSeenReleaseNs_ = 0;        // newest release seen by the frame loop
    bool labSurfaceNewPicture_ = false;          // this refresh submits a picture for the first time
    bool labSurfaceStreamWarned_ = false;
    struct LabSurfaceTiming
    {
        int64_t ptsUs = 0;
        int64_t wakeNs = 0;
        uint32_t refreshes = 0;
        int64_t wakeLeadNs = 0;
        int64_t displayPeriodNs = 0;
    };
    // FrameTimings that wait for their pictures' decoder output, oldest first: a picture submitted ahead of its release
    // has none yet. One goes to the Mac per refresh.
    std::deque<LabSurfaceTiming> labSurfaceTimings_;
    // Pictures submitted ahead of their release, oldest first: their latency samples wait for the release.
    struct LabSurfaceAhead
    {
        int64_t ptsUs = 0;
        int64_t displayNs = 0; // steady_clock, of their first refresh
        int64_t displayPeriodNs = 0;
    };
    std::deque<LabSurfaceAhead> labSurfaceAhead_;

    // Lab option "metrics": XR_META_performance_metrics counters with every stats line.
    void LabStartMetrics();
    std::string LabMetricsText();
    PFN_xrEnumeratePerformanceMetricsCounterPathsMETA xrEnumeratePerformanceMetricsCounterPathsMETA_ = nullptr;
    PFN_xrSetPerformanceMetricsStateMETA xrSetPerformanceMetricsStateMETA_ = nullptr;
    PFN_xrQueryPerformanceMetricsCounterMETA xrQueryPerformanceMetricsCounterMETA_ = nullptr;
    std::vector<std::pair<XrPath, std::string>> labMetricsCounters_;
#endif
};

} // namespace oxr
