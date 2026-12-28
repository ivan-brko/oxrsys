// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <chrono>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <istream>
#include <mutex>
#include <string>
#include <thread>

struct ConfigValues
{
    bool runtimeEnabled = true;     // Allow this runtime to accept xrCreateInstance
    uint32_t bitrateMbps = 50;      // H.265 encoding bitrate in Mbps
    uint32_t fovDegrees = 100;      // Legacy fallback FOV when a client omits eyeFov
    uint32_t refreshRateHz = 72;    // Preferred headset refresh rate
    float resolutionScale = 0.75f;  // Encode resolution multiplier (0.25-1.0)
    float dynamicResolutionMinScale = 0.50f; // Lowest ABR full-mode encode scale (0.25-resolutionScale)
    std::string renderDevice = "quest3"; // Per-eye render resolution target: "quest1", "quest2", "quest3", "quest3s", "quest_pro", "pico4", "avp", "custom"
    uint32_t customRenderWidth = 1512;   // Custom per-eye render width when render_device = "custom" (512-4096, 8-px aligned)
    uint32_t customRenderHeight = 1680;  // Custom per-eye render height when render_device = "custom" (512-4096, 8-px aligned)
    // Seconds between forced keyframes, 1-10. 0 = none by the clock, only when one is needed; only over the cable alone
    // (transport "usb_adb" with usb_only), else refused and keyframeIntervalRefused is set for the log.
    uint32_t keyframeIntervalSec = 2;
    bool keyframeIntervalRefused = false;
    std::string videoCodec = "h265"; // "h265", "h264", "auto"
    std::string encoderPreset = "balanced"; // "quality", "balanced", "speed"
    // encoder_realtime: "true" sets kVTCompressionPropertyKey_RealTime on the compression session (in-process
    // and helper); "unset" leaves it unset, and a watchdog renews the session when 80 % of its frames of 2 s
    // are above max(1.5 x early level, early + 4 ms) (EncoderStallWatchdog.h). Never false: that stalls a busy Mac.
    std::string encoderRealtime = "true";
    // encoder_renewal: with encoder_realtime = "unset", whether that watchdog may renew the session. A renewal opens a second
    // session before it closes the first one. false (default): it only writes to the log that it would have done it.
    bool encoderRenewal = false;
    // encoder_input: the pixel format the encoder session is fed. "bgra" (default) lets VideoToolbox convert
    // the BGRA surface to 4:2:0 itself; "nv12" has the Metal copy kernel write BT.709 video-range 4:2:0
    // (the encoder's own input format), which saves that conversion. NV12 is used only for 8-bit sessions
    // without foveated encoding or packed alpha; the others stay BGRA.
    std::string encoderInput = "bgra";
    // encode_sharpening: how much the Metal copy sharpens the picture before it is encoded (0.0-1.0; VideoCopyShader.h),
    // so that text and edges survive the headset's bilinear enlarging. 0 = off, the copy of before. Works with both
    // encoder_input formats; not with foveated encoding (its own kernel) and not for Quest Link. Read per frame, so it
    // can be changed while streaming. Unlike client_sharpening it costs the headset nothing.
    float encodeSharpening = 0.0f;
    // encoder_min_qp: the lowest quantiser (QP) the encoder may use for any picture, 0 = off (the encoder's own choice),
    // else 1 to 40. It is what holds single large pictures down: VideoToolbox keeps only an average, saves while the view
    // is still and spends that at once when it moves. The average and its limit over a second stay as they are, and above
    // the floor the rate control works as before. No limit in bytes: there is none in VideoToolbox (VideoEncoder.mm).
    // Read when an encoder session starts; the encoder takes no change while it runs.
    int encoderMinQp = 0;
    bool encoder10Bit = false;      // Encode HEVC Main10 for capable H.265 clients
    // send_pacing_ms: spread each encoded frame's UDP packets evenly over this many ms instead
    // of handing them to the socket as one burst (an AP queue under contention drops a burst's
    // tail, and the XOR FEC cannot repair consecutive losses). Capped at 0.8 of the frame period;
    // the rest of a frame goes at once if a newer frame is waiting. 0 = burst (the old behaviour).
    float sendPacingMs = 0.0f;
    // send_pacing_keyframe_ms: the window for frames that carry a keyframe (up to ~300 kB).
    // 0 = twice send_pacing_ms. Same cap.
    float sendPacingKeyframeMs = 0.0f;
    // pacing_thread: "default" | "realtime". realtime gives each thread that calls xrWaitFrame a
    // Mach time-constraint policy (period = one frame, computation = a third of it, constraint =
    // half of it), so its sleep to the frame deadline wakes on time instead of up to several ms
    // late. Set again when the frame period changes; the thread's previous policy comes back when
    // the session ends or the key is switched off. Anything else reads as "default".
    std::string pacingThread = "default";
    // phase_sync: move the xrWaitFrame grid, by at most 0.1 ms per frame, so that each picture is
    // decoded on the headset just before the headset's frame picks it up (PhaseLock.h). Needs a
    // client that sends FrameTiming; without one the grid stays as it is. Read per frame.
    bool phaseSync = true;
    // phase_sync_target_ms: how long before the headset's wake-up a picture should be decoded, at
    // the start (0.5-5). The lock then adapts it between 1 and 5 ms by the misses (repeats, skipped wakes).
    // Read when streaming starts.
    float phaseSyncTargetMs = 1.5f;
    // phase_sync_target_fixed (lab): the target stays at phase_sync_target_ms for the whole stream (no raise, no lower,
    // no raise on trial); the lock still gives up where it costs more than no lock. Read when streaming starts.
    bool phaseSyncTargetFixed = false;
    // phase_margin_extra_us (lab): the lock aims at its adapted target plus this (0-5000 us), so every picture is decoded
    // this much earlier before the headset's wake: the Mac's frame grid (wake, pose read, render, encode, send) moves
    // this much earlier, and the motion-to-photon latency grows by as much. A Mac hiccup shorter than the extra no longer
    // costs a repeat. 0 = the lock of before. Read when streaming starts.
    int phaseMarginExtraUs = 0;
    // phase_sync_keep_over_stall: when the app comes back late (a scene that loads), the frame grid leaves out the
    // missed deadlines and keeps its phase, and the lock keeps what it knows and takes no phase from the pictures that
    // began late (FrameGrid.h). false = a new grid at a random phase, and the lock starts anew. Off by default: not yet
    // measured on a headset with the other defaults (a target that adapts, no extra margin). Only with phase_sync. Read
    // per frame.
    bool phaseSyncKeepOverStall = false;
    bool KeepsGridPhase() const { return phaseSync && phaseSyncKeepOverStall; }
    // phase_sync_late_limit_us (lab): with the above, a picture whose frame began more than this after its deadline gives
    // the lock no phase (500-20000; PhaseLock.h, Settings::maxLateNs). Read when streaming starts.
    int phaseSyncLateLimitUs = 2000;
    // keep_cpu_warm_pct (lab): while the stream runs (StreamingServer Start to Stop), one background thread is busy this
    // % of every 10 ms and sleeps the rest, like the bench's `macload cpu1@N`, so the Mac's CPU stays out of its slow
    // state. 0 = off (no thread), 1-100. Read when streaming starts.
    int keepCpuWarmPct = 0;
    // keep_gpu_steady: a very small filler for the Mac's graphics chip while pictures are being sent, so that macOS does
    // not lower and raise its clock between two pictures. GpuSteady.h says where, when and how much. Read when the
    // stream starts; a change to false and back is read again while it runs. keep_gpu_steady_minutes (1-1440): it is off
    // for the rest of the session after so many minutes of running. Read when the stream starts.
    // "auto" sets both: the filler waits until the encoder's copies show that the clock swings (SwingRule).
    bool keepGpuSteady = false;
    bool keepGpuSteadyAuto = false;
    int keepGpuSteadyMinutes = 120;
    // sample_phase (lab): tell a client that asks for it (CLIENT_CAPABILITY_LAB_SAMPLE_PHASE) when each frame's pose
    // was read against the newest tracking sample, so that it sends one of its samples to arrive just before the read
    // (SamplePhase.h). Off by default; without such a client nothing is sent. Read per frame.
    bool samplePhase = false;
    // sample_phase_margin_us: how long before the pose read that sample should arrive, for the cable's jitter (0-2000).
    // Read per frame.
    int samplePhaseMarginUs = 300;

    // Out-of-process native-arm64 hardware encoder helper. When the runtime
    // dylib is loaded by an x86_64/Rosetta host it cannot reach VideoToolbox's
    // hardware HEVC encoder; the runtime then spawns a native-arm64 helper that
    // can, sharing the compose IOSurfaces zero-copy, and falls back to the
    // in-process encoder if anything about that fails.
    //   "auto"  (default) use the helper only when this process is refused a
    //           hardware encoder for the negotiated codec
    //   "true"  always use the helper (debugging)
    //   "false" never use the helper (debugging)
    std::string encoderHelperMode = "auto";
    std::string encoderHelperPath; // empty = sibling of the runtime dylib
    bool linkEmulation = false; // Wired Quest Link uses its own USB interface.
    std::string streamingTransport = "wifi"; // "wifi", "usb_adb", "usb_ncm"
    // usb_only: with transport "usb_adb", stream over the USB ADB listeners on 127.0.0.1 alone, with
    // no Wi-Fi failover, discovery or UDP socket. Any other transport then refuses to start.
    // Off by default, but on when no settings file can be read (ReadConfigFile).
    bool usbOnly = false;
    // wifi_peer_to_peer: with transport "wifi", advertise a Bonjour
    // _oxrsys-p2p._udp service that accepts a direct Wi-Fi peer-to-peer (AWDL) link and relays it
    // to the Wi-Fi server over loopback (see PeerToPeerBridge.h).
    bool wifiPeerToPeer = false;
    std::string foveatedEncodingPreset = "off"; // "off", "light", "medium", "medium_plus", "high"
    std::string clientFoveationPreset = "auto"; // "auto", "off", "light", "medium", "high"
    bool clientUpscaling = false;    // Enable Quest shader upscaling
    float clientSharpening = 0.0f;   // Headset contrast-adaptive sharpen strength (0.0-1.0); 0 = off
    std::string clientReprojectionMode = "pose"; // "off", "pose", "pose_warp"
    std::string abrMode = "bitrate"; // "off", "bitrate", "full"
    bool passthroughEnabled = false;  // Keep headset passthrough available for streaming
    bool appAlphaBlendPassthrough = false; // Advertise OpenXR alpha blend for explicit MR apps
    std::string occlusionMode = "off"; // "off", "scene_mesh", "environment_depth"
    bool headsetAudio = false;       // Play the application's sound in the headset (USB ADB only)
    bool headsetAudioMuteMac = true; // Ask the application to silence its own output meanwhile

    bool spatialEnabled = false;
    bool spatialAnchors = false;
    bool spatialScene = false;
    bool spatialPersistence = false;

    // Manual calibration for the STAGE (standing/roomscale) floor. Added to the
    // head height a game sees in STAGE and LOCAL_FLOOR spaces. 0 = trust the
    // client's floor-relative pose unchanged. Positive raises the player (taller);
    // negative lowers them (shorter). Use this when the headset's guardian floor
    // is miscalibrated so a standing player stands at the wrong height in-game.
    float stageHeightOffsetM = 0.0f;

    bool fileLogging = true;        // Write logs to oxrsys-runtime.log
    bool questLogcat = false;       // Capture Quest logcat to oxrsys-headset.log

    bool operator==(const ConfigValues&) const = default;
};

ConfigValues ParseConfigToml(std::istream& input, const ConfigValues& defaults = {});
// The settings in the file at path. Without a readable file the defaults apply, but with usb_only on: the
// default transport "wifi" would otherwise open the network although no settings file asked for it.
ConfigValues ReadConfigFile(const std::string& path, bool fileExists);

// Per-eye render resolution for the configured `render_device`, advertised to the app.
void RenderBaseEyeResolution(const ConfigValues& values, uint32_t& width, uint32_t& height);
void RenderBaseEyeResolution(uint32_t& width, uint32_t& height);

/**
 * Runtime configuration loaded from
 * ~/Library/Application Support/OXRSys on macOS
 * with a fallback to the library-local config file.
 *
 * Singleton initialized once on first access. Configures spdlog sinks
 * (console + optional rotating file) and optionally captures Quest logcat.
 *
 * Dynamic fields are reloaded opportunistically when the config file changes.
 * Logging sink changes still require a restart.
 */
class Config
{
public:
    static Config& Get();

    ConfigValues GetValues();
    void RefreshIfNeeded();

    // Resolved paths
    std::string appSupportDir;      // Platform config directory
    std::string dylibDir;           // Directory containing the runtime library
    std::string configFilePath;     // Resolved config file path
    std::string logFilePath;        // Full path to oxrsys-runtime.log
    std::string questLogFilePath;   // Full path to oxrsys-headset.log
    std::string runtimeStatusPath;  // Full path to runtime_status.json

    void Shutdown();

private:
    Config();
    ~Config();

    Config(const Config&) = delete;
    Config& operator=(const Config&) = delete;

    void DetectDylibDir();
    void LoadConfigFile();
    void SetupLogging();
    bool ResolveConfigFilePath(std::string& resolvedPath, bool& fileExists) const;
    bool ReloadIfChangedLocked(bool force);
    void StartLogcatCapture();
    void StopLogcatCapture();

    mutable std::mutex mutex_;
    ConfigValues values_;
    std::filesystem::file_time_type lastConfigWriteTime_ = {};
    bool hasConfigFile_ = false;
    bool hasKnownWriteTime_ = false;
    std::chrono::steady_clock::time_point lastReloadCheck_ = std::chrono::steady_clock::time_point::min();
    FILE* logcatPipe_ = nullptr;
    FILE* logcatFile_ = nullptr;
    std::atomic_bool logcatRunning_{false};
    std::thread logcatThread_;
    int logcatPid_ = -1;
};
