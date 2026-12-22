// SPDX-License-Identifier: MPL-2.0
// Runs the real android_main() of the Quest client on the Mac: main.cpp, XrApp, NetworkReceiver, VideoDecoder,
// TrackingSender and the lab code are the files that go into the package. Faked are Android, OpenXR, EGL, the decoder,
// and the Mac's runtime at the other end of the three connections. connect() hands out socket pairs: no port is opened.
//
//   fake_headset FOLDER [name=value ...]     the options are in struct Options
// With the lab option "surface" the decoder writes into a surface swapchain: the fake compositor latches its pictures
// as BufferQueue does with presentation times, and counts the poses that did not belong to the picture shown.
// Writes into FOLDER what the client did: log.txt, packets.csv (tracking), ends.csv (one line per xrEndFrame), and
// calls.csv (when it made the calls that the records have time stamps for), timing.csv (the FrameTiming reports for
// the Mac's phase lock), waits.csv (with xr_lead_us: predicted display time and return of each xrWaitFrame).

#include <Protocol.h>
#include <android/hardware_buffer.h>
#include <android/log.h>
#include <android/multinetwork.h>
#include <android/native_window_jni.h>
#include <android_native_app_glue.h>
#include <lab/lab_motion.h>
#include <lab/lab_records.h>
#include <media/NdkImageReader.h>
#include <media/NdkMediaCodec.h>

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <algorithm>
#include <arpa/inet.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <dlfcn.h>
#include <fcntl.h>
#include <map>
#include <mutex>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace oxr;

// Refresh numbers; 0 = never.
struct Options
{
    long refreshes = 500;       // then Android destroys the activity
    long worn = 0;              // someone wears the headset: it moves by 30 cm and 40 degrees all the time
    long move_at = 0;           // the real headset moves to the side
    long move2_at = 0;          // and once more
    long move3_at = 0;          // and again
    long move_by = 60;          // mm, each time
    long turn_at = 0;           // the real headset turns
    long turn_by = 12;          // degrees
    long creep = 0;             // the real headset slides by so many micrometres per refresh
    long creep_at = 0;          // from this refresh on
    long lift_at = 0;           // someone puts the headset on within 2 s (50 cm, 70 degrees) and then sits still
    long shift_at = 0;          // the real headset moves 3 cm and 5 degrees: allowed
    long jump_at = 0;           // the tracking of the headset on its stand jumps to the side within jump_frames refreshes
    long jump_by = 77;          // mm, as on 19 Dec: 7.7 cm in two refreshes, 0.15 degrees
    long jump_frames = 2;
    long jump_count = 1;        // so many jumps in all,
    long jump_every = 300;      // so many refreshes apart
    long pickup_at = 0;         // someone picks the headset up, pickup_mm upwards and pickup_deg turned within
    long pickup_mm = 100;       // pickup_ms, and then holds it, not quite still
    long pickup_deg = 30;
    long pickup_ms = 300;
    long recenter_at = 0;       // the runtime moves the origin of STAGE: the event comes before this refresh, the poses
                                // are in the new space from the refresh after it
    long recenter_pose = 1;     // 0: the event has no valid pose
    long recenter_mm = 100;     // the new origin in the old space: so far along x and z
    long recenter_deg = 20;     // and turned about y
    long three_dof_at = 0;      // the position is not tracked (view state flags 5, as a Quest after a sleep), and the
    long three_dof_for = 1000000; // position the runtime gives wanders off by 15 cm
    long three_dof_hold = 0;    // 1: instead the runtime holds the position of the refresh before, as a Quest 3 on 20 Dec.
                                // 2: the same, and 6DOF then goes on from the held position: a lift in 3DOF is no step
    long settle_at = 0;         // the 6DOF position slides along x by settle_mm within settle_ms, with no turn, then stays
    long settle_mm = 75;        // (20 Dec: 7.5 cm, under 1 degree, soon after 6DOF came back)
    long settle_ms = 2000;
    long orientation_lost_at = 0; // flags 1: not even the orientation is tracked
    long orientation_lost_for = 1;
    long flap_at = 0;           // the position is tracked in every other refresh only (flags 7 and 15)
    long flap_for = 0;
    long recenter_event = 1;    // 0: the poses change, but the runtime says nothing
    long untracked_at = 0;      // one refresh without position tracking
    long untracked_for = 1;     // or more
    long invalid_at = 0;        // one refresh without a valid position
    long locate_fails_at = 0;   // one refresh in which xrLocateViews fails
    long drop_at = 0;           // the Mac closes all connections
    long drop2_at = 0;          // and once more
    long silent_at = 0;         // the Mac sends no more pictures
    long silent_until = 0;      // and then again
    long boot_follows = 0;      // CLOCK_BOOTTIME advances by one period per refresh, as on a headset
    long rates = 0;             // the display starts at 72 Hz, and a requested rate comes 3 refreshes later
    long rate_after_ms = 0;     // or that many real milliseconds later, as on a Quest
    long mac_from_ms = 0;       // the Mac accepts no connection in the first real milliseconds
    long real_time = 0;         // one refresh per period of real time, for the timers of the client
    long stop_at = 0;           // the OpenXR session stops
    long pause_at = 0;          // Android pauses the app
    long destroy_ms = 0;        // and destroys it so long after the start, also when no session draws
    long boot_jump_at = 0;      // the headset sleeps for an hour: only CLOCK_BOOTTIME goes on
    long no_render_at = 0;      // one refresh with shouldRender = false
    long no_render_for = 1;     // or more. The app then takes no pictures: the image reader fills up, the decoder
                                // stops giving pictures and then taking input, as on the headset
    long no_pose_every = 0;     // every n-th picture comes without its RenderPose message
    long no_id_every = 0;       // every n-th RenderPose message has id 0
    long keyframe_every = 100;  // frames
    long lose_every = 0;        // the decoder has no input buffer for every n-th piece
    long hold_at = 0;           // one picture comes a refresh late, so that the one before is repeated
    long point_at = 0;          // the real controllers point at the button "Reset" of the local shell, which stands
                                // in front of 1 the real head, 2 the resting path
    long hands = 0;             // real hands and real controllers are active, all buttons pressed
    long session = 1;           // 0: the session never starts
    long resume = 1;            // 0: Android never brings the app to the front
    long timespec = 1;          // 0: the runtime cannot convert times
    long boot_jump_s = 3600;    // length of these jumps
    long offset_jump_at = 0;    // OpenXR time jumps by 5 ms against CLOCK_MONOTONIC
    long boot_jump_pass = 0;    // like boot_jump_at, counted in passes of the main loop
    long low_latency = 1;       // components by name: 1 exist, 0 do not exist, 2 exist and refuse every format
    long mac_late_us = 0;       // with real_time: the Mac draws this long into the refresh instead of at its start
    long mac_sample_phase_us = 0; // > 0: every frame the Mac sends a SamplePhase report that puts a sample this long
                                  // after the frame loop's (it names the frame loop's sample of the refresh just drawn)
    // Decoders that stop working. Only the first codec of the process has these faults; a new one works.
    long codec_error_at = 0;    // from the n-th input buffer asked for, every call returns AMEDIA_ERROR_UNKNOWN
    long codec_stuck_at = 0;    // from the n-th input buffer asked for, nothing comes out any more
    long codec_stuck_takes = 0; // and after that many more buffers taken, none is free any more
    long strict_parameters = 0; // 1: a keyframe slice without both parameter sets in its buffer puts the codec into
                                // its error state, as the Quest's decoder seems to do
    long first_input_after_us = 0; // a new codec has its first input buffer only this long after start
    long codec_start_ms = 0;    // starting a codec after the first one, of the first one's kind, takes so long
    long codec_limit = 0;       // while the first codec exists, no other starts if that makes more than so many
    long cut_first_keyframe = 0; // 1: the first keyframe comes without its VPS (SPS for H.264), as a decoder built in
                                 // the middle of a keyframe gets it
    long codec_stop_ms = 0;     // stopping the first codec takes so long
    long codec_start_fails = 0; // so many codecs after the first one, of the first one's kind, do not start. A codec of
                                // the other kind (an H.264 one after a change from H.265) starts at once and works, so
                                // that a rebuild that races a codec change always loses to it
    long h264_from = 0;         // the Mac sends H.264 from this frame on (from a keyframe)
    long switch_codec_on_rebuild = 0; // 1: the Mac changes to H.264 as soon as the client asks for a new decoder
    long rebuild_mid_keyframe = 0; // 1: the first keyframe after the client asks for a new decoder is cut after its
                                   // VPS until the new decoder is there
    long answer_keyframes = 0;  // 1: the Mac answers keyframe requests, unless it sent one in the last 200 ms
    long start_mid_gop = 0;     // 1: a new video connection does not start with a keyframe
    long hz = 90;               // the rate that the fake Mac announces and draws at, and the display's without `rates`
    long period_jitter_ns = 0;  // xrWaitFrame's predictedDisplayPeriod differs from the period by up to so many ns, a
                                // new value each refresh, as on a Quest (display times still go one period apart)
    long xr_lead_us = 0;        // XrTime runs with the clock, as xrConvertTimespecTimeToTimeKHR has it (CLOCK_MONOTONIC
                                // + kXrMinusMonotonic): xrWaitFrame returns so long before the predicted display time.
                                // 0: XrTime counts refreshes from kXrBase
    long xr_is_steady = 0;      // with xr_lead_us, 1: the display times count steady_clock, as the Quest's do
    long mac_reads_v1 = 0;      // 1: the fake Mac reads FrameTiming as a Mac of version 1 does, the first 24 bytes
    long perf_ext = 1;          // the runtime has XR_EXT_performance_settings
    long thread_ext = 1;        // the runtime has XR_KHR_android_thread_settings
    long perf_notice_at = 0;    // the runtime says that the GPU gets warm, and 10 refreshes later that the CPU is slow
    long buffers = 3;           // buffers behind the image reader, handed out in turn; new ones with every new reader
    long native_fence = 1;      // EGL has EGL_ANDROID_native_fence_sync
    long fence_fails = 0;       // and still makes no fence
    long image_fails = 0;       // the first so many EGLImages cannot be made
    // Lab option "surface". The fake compositor latches latch_lead_us before each display time of a refresh whose layers
    // used the surface: first in, first out, the front picture retired while the next is due, then taken if due.
    long surface_ext = 1;       // 1: XR_KHR_android_surface_swapchain and XR_FB_android_surface_swapchain_create,
                                // 2: only the first, 0: neither
    long surface_projection = 1; // 0: xrEndFrame refuses a projection layer on the surface swapchain
    long surface_slots = 3;     // pictures the surface's queue holds before the decoder's next release has to wait
    long surface_quads = 1;     // 0: xrEndFrame refuses quad layers on the surface swapchain too
    long end_error_at = 0;
    long resize_at = 0;         // the Mac's stream gets another encoded size from this frame on      // xrEndFrame fails with XR_ERROR_RUNTIME_FAILURE in this refresh
    long late_output_us = 0;    // the decoder gives a picture this long after its input, and the Mac does not wait
    long id_ahead_us = 0;       // the Mac draws for a display time this much later than the sample's
    long latch_lead_us = 4000;  // the fake compositor's latch, this long before the display time
    long meta_metrics = 0;      // the runtime has XR_META_performance_metrics
    // Sound (fake_audio.h). Its times are real ones: use real_time=1.
    long audio = 0;             // 1: the Mac announces sound
    long audio_reverse = 1;     // 0: adb reverse does not know the port, 2: it does, but nothing listens on the Mac
    long audio_silent = 0;      // 1: the connection stands, but the application gives no sound
    long audio_ends_ms = 0;     // the Mac ends the first audio connection after that long
    long audio_bad_ms = 0;      // or sends bytes that are no record
    long audio_lost_ms = 0;     // the first output of the headset goes away (headphones)
    long audio_lost_all = 0;    // 1: and every other one too, that long after it opened
    long audio_dead = 0;        // 1: an output opens and starts, but never asks for sound
    long audio_stops_ms = 0;    // the first output asks for no more sound after that long, without an error
    long audio_open_fails = 0;  // 1: the headset has no output for the client
    long audio_xruns = 0;       // the output runs dry while its buffer has fewer bursts than this
    long off_at = 0;            // the headset is taken off: the session goes to SYNCHRONIZED
    long on_at = 0;             // and put on again
    // XR_FB_color_space.
    long colour_ext = 1;        // the runtime has XR_FB_color_space; 2: it says so, but has no xrSetColorSpaceFB,
                                // 3: no xrEnumerateColorSpacesFB
    long colour_709 = 1;        // 0: it does not list REC709, and refuses it as the specification says
    long colour_result = 0;     // xrSetColorSpaceFB gives this result
    long colour_list_fails = 0; // 1: xrEnumerateColorSpacesFB fails
    long colour_own = 6;        // the display's own space (XrSystemColorSpacePropertiesFB); -1: not filled in
    long yuv_ext = 1;           // the GPU's driver has GL_EXT_YUV_target
    long yuv_matrix = 709;      // the matrix it takes for samplerExternalOES: 709 or 601
    long yuv_grey = 0;          // 1: the pictures have no colours
    long yuv_error = 0;         // 1: glReadPixels fails
    long focus_at = 0;          // the session becomes focused, loses the focus to the system menu and has it again
    long wake_at = 0;           // the headset sleeps: the session stops, and is ready again before the next refresh
} options;

static std::string folder;
static FILE* logFile;
static FILE* packetFile;
static FILE* endFile;
static FILE* callFile;
static FILE* timingFile;
static FILE* waitFile;
static std::mutex logMutex;

static void Log(const char* format, ...)
{
    std::lock_guard<std::mutex> lock(logMutex);
    va_list arguments;
    va_start(arguments, format);
    vfprintf(logFile, format, arguments);
    va_end(arguments);
    fputc('\n', logFile);
    fflush(logFile);
}

static void FlushFiles()
{
    fflush(packetFile);
    fflush(endFile);
    fflush(callFile);
    fflush(timingFile);
    fflush(waitFile);
}

static int64_t SteadyNs() { return (int64_t)clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW); }
static const int64_t startNs = SteadyNs();

// One call of the client with the times of its start and end. Takes 20 us, so that a stamp on the wrong side is seen.
class Call
{
public:
    Call(const char* name, int64_t key) : name_(name), key_(key), start_(SteadyNs()) { Spin(); }
    ~Call()
    {
        Spin();
        std::lock_guard<std::mutex> lock(logMutex);
        fprintf(callFile, "%s,%" PRId64 ",%" PRId64 ",%" PRId64 "\n", name_, key_, start_, SteadyNs());
    }

private:
    static void Spin()
    {
        const int64_t until = SteadyNs() + 10000;
        while (SteadyNs() < until) {}
    }
    const char* name_;
    int64_t key_;
    int64_t start_;
};

static int64_t basePeriodNs = 11111111; // of options.hz
constexpr int64_t kXrBase = 9000000000000;
constexpr int64_t kXrMinusMonotonic = 777777777;
static long refresh = 0;
// The client's tracking thread (OXRSYS_TRACKING_SAMPLES_PER_REFRESH > 1) locates from a thread of its own. Its calls are
// told apart from the frame loop's, and read the refresh under this lock.
static std::thread::id frameThread;
static std::mutex frameStateMutex;
static bool OffFrameThread() { return frameThread != std::thread::id{} && std::this_thread::get_id() != frameThread; }
static std::atomic<long> offThreadLocates{0};
static int64_t periodNs = basePeriodNs;
static int64_t displayTime = kXrBase;
static int64_t DisplayTime() { return displayTime; }

// --- Clocks ---------------------------------------------------------------------------------------------------------

static std::atomic<int64_t> bootJumpNs{0};

extern "C" int clock_gettime(clockid_t clock, struct timespec* time)
{
    int64_t ns = 0;
    switch ((int)clock)
    {
    case 7: ns = SteadyNs() + 5000000000 + bootJumpNs.load(); break; // Android's CLOCK_BOOTTIME
    case CLOCK_MONOTONIC: ns = SteadyNs(); break;                    // as on Android, the clock of steady_clock
    default: ns = (int64_t)clock_gettime_nsec_np(clock); break;
    }
    time->tv_sec = ns / 1000000000;
    time->tv_nsec = ns % 1000000000;
    return 0;
}

namespace fake_audio
{
static void Summary();
}

// --- Android --------------------------------------------------------------------------------------------------------

// What the fake Mac learns from the client's log, to time its faults: a new decoder was asked for, and it is there.
static std::atomic<bool> rebuildAsked{false};
static std::atomic<bool> rebuiltDecoderIn{false};

extern "C" int __android_log_print(int, const char* tag, const char* format, ...)
{
    char text[2048];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(text, sizeof(text), format, arguments);
    va_end(arguments);
    Log("%s: %s", tag, text);
    if (strncmp(text, "Rebuilding the decoder", 22) == 0)
    {
        rebuildAsked = true;
    }
    else if (rebuildAsked && strstr(text, "decoder initialized") != nullptr)
    {
        rebuiltDecoderIn = true;
    }
    return 0;
}

static android_app app;
static std::deque<int32_t> commands;
static long pass = 0;

static void ProcessCommand(android_app* target, android_poll_source*)
{
    const int32_t command = commands.front();
    commands.pop_front();
    if (target->onAppCmd != nullptr)
    {
        target->onAppCmd(target, command);
    }
    if (command == APP_CMD_DESTROY)
    {
        target->destroyRequested = 1;
    }
}

extern "C" int ALooper_pollOnce(int timeoutMs, int*, int*, void** data)
{
    static android_poll_source source = {LOOPER_ID_MAIN, &app, ProcessCommand};
    if (!commands.empty())
    {
        *data = &source;
        return LOOPER_ID_MAIN;
    }
    if (options.destroy_ms != 0 && SteadyNs() - startNs >= options.destroy_ms * 1000000)
    {
        options.destroy_ms = 0;
        commands.push_back(APP_CMD_DESTROY);
    }
    if (++pass == options.boot_jump_pass)
    {
        bootJumpNs += options.boot_jump_s * 1000000000;
    }
    if (timeoutMs < 0)
    {
        fake_audio::Summary();
        Log("FAKE the main loop sleeps without limit");
        FlushFiles();
        _exit(0);
    }
    if (timeoutMs > 0)
    {
        usleep(2000); // faster than on the headset
    }
    return ALOOPER_POLL_TIMEOUT;
}

extern "C" void ANativeActivity_finish(ANativeActivity*)
{
    Log("FAKE ANativeActivity_finish");
    commands.push_back(APP_CMD_PAUSE);
    commands.push_back(APP_CMD_DESTROY);
}

// eventfd: the client waits for the read end of a pipe and writes to the same number.
static std::mutex eventMutex;
static std::map<int, int> eventWriteEnds; // read end -> write end

extern "C" int eventfd(unsigned int, int)
{
    int ends[2];
    if (pipe(ends) != 0)
    {
        return -1;
    }
    fcntl(ends[0], F_SETFL, O_NONBLOCK);
    fcntl(ends[1], F_SETFL, O_NONBLOCK);
    std::lock_guard<std::mutex> lock(eventMutex);
    eventWriteEnds[ends[0]] = ends[1];
    return ends[0];
}

extern "C" ssize_t write(int fd, const void* data, size_t size)
{
    static const auto realWrite = (ssize_t (*)(int, const void*, size_t))dlsym(RTLD_NEXT, "write");
    {
        std::lock_guard<std::mutex> lock(eventMutex);
        const auto found = eventWriteEnds.find(fd);
        if (found != eventWriteEnds.end())
        {
            fd = found->second;
        }
    }
    return realWrite(fd, data, size);
}

extern "C" int close(int fd)
{
    static const auto realClose = (int (*)(int))dlsym(RTLD_NEXT, "close");
    {
        std::lock_guard<std::mutex> lock(eventMutex);
        const auto found = eventWriteEnds.find(fd);
        if (found != eventWriteEnds.end())
        {
            realClose(found->second);
            eventWriteEnds.erase(found);
        }
    }
    return realClose(fd);
}

extern "C" int android_setsocknetwork(net_handle_t, int) { return 0; }

#include "fake_audio.h"

// --- The Mac's end of the connections -------------------------------------------------------------------------------

static std::vector<uint8_t> trackingBytes;
static std::vector<uint8_t> controlBytes; // what the fake Mac has of the client's control records
static std::map<int, int> macSockets; // port -> our end
static bool streamStarts = false;     // as the Mac, a new video connection starts with a keyframe

static void SendRecord(int port, protocol::TcpRecordType type, const void* payload, size_t size)
{
    std::vector<uint8_t> data(sizeof(protocol::TcpRecordHeader) + size);
    protocol::TcpRecordHeader header;
    header.type = type;
    header.payloadSize = (uint32_t)size;
    memcpy(data.data(), &header, sizeof(header));
    memcpy(data.data() + sizeof(header), payload, size);
    if (write(macSockets[port], data.data(), data.size()) != (ssize_t)data.size())
    {
        Log("FAKE the Mac could not send");
    }
}

extern "C" int connect(int client, const struct sockaddr* address, socklen_t)
{
    const int port = ntohs(((const sockaddr_in*)address)->sin_port);
    const uint32_t ip = ntohl(((const sockaddr_in*)address)->sin_addr.s_addr);
    // The client's audio thread must not read `refresh`, which belongs to the main thread.
    Log("FAKE connect %s port %d at refresh %ld", ip == INADDR_LOOPBACK ? "loopback" : "ELSEWHERE", port,
        port == protocol::AUDIO_PORT ? -1 : refresh);
    if (ip != INADDR_LOOPBACK || port == protocol::SPATIAL_PORT ||
        SteadyNs() - startNs < options.mac_from_ms * 1000000)
    {
        errno = ECONNREFUSED;
        return -1;
    }
    if (port == protocol::AUDIO_PORT) return fake_audio::Connect(client);
    int pair[2];
    socketpair(AF_UNIX, SOCK_STREAM, 0, pair);
    const int buffer = 4 << 20;
    const int on = 1;
    for (const int end : pair)
    {
        setsockopt(end, SOL_SOCKET, SO_SNDBUF, &buffer, sizeof(buffer));
        setsockopt(end, SOL_SOCKET, SO_RCVBUF, &buffer, sizeof(buffer));
        setsockopt(end, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on));
    }
    dup2(pair[0], client);
    close(pair[0]);
    macSockets[port] = pair[1];
    if (port == protocol::TRACKING_PORT) trackingBytes.clear();
    if (port == protocol::CONTROL_PORT) controlBytes.clear(); // a new connection, even on a reused descriptor
    if (port == protocol::VIDEO_PORT) streamStarts = options.start_mid_gop == 0;
    if (port == protocol::CONTROL_PORT)
    {
        protocol::ServerAnnounce announce = {};
        announce.renderWidth = 3360;
        announce.renderHeight = 1760;
        announce.encodedWidth = 3360;
        announce.encodedHeight = 1760;
        announce.refreshRateHz = (uint32_t)options.hz;
        strcpy(announce.serverName, "fake Mac");
        if (options.audio != 0) announce.serverFeatures |= protocol::SERVER_FEATURE_HEADSET_AUDIO;
        SendRecord(port, protocol::TcpRecordType::ServerAnnounce, &announce, sizeof(announce));
    }
    return 0;
}

extern "C" int bind(int, const struct sockaddr*, socklen_t)
{
    Log("FAKE bind refused");
    errno = EACCES;
    return -1;
}

// The tracking samples are the only records of their size that the client sends. A record goes out in two parts.
extern "C" ssize_t send(int socket, const void* data, size_t size, int flags)
{
    static thread_local int64_t headerStart = 0;
    protocol::TcpRecordHeader header;
    if (size == sizeof(header))
    {
        memcpy(&header, data, sizeof(header));
        headerStart = header.type == protocol::TcpRecordType::Tracking ? SteadyNs() : 0;
    }
    if (size == sizeof(protocol::TrackingPacket) && headerStart != 0)
    {
        int64_t id;
        memcpy(&id, data, sizeof(id));
        {
            std::lock_guard<std::mutex> lock(logMutex);
            fprintf(callFile, "header,%" PRId64 ",%" PRId64 ",0\n", id, headerStart);
        }
        Call call("send", id);
        return sendto(socket, data, size, flags, nullptr, 0);
    }
    return sendto(socket, data, size, flags, nullptr, 0);
}

static void CloseConnections()
{
    for (const auto& [port, socket] : macSockets)
    {
        close(socket);
    }
    macSockets.clear();
}

static bool ReadTracking(protocol::TrackingPacket* newest)
{
    const auto found = macSockets.find(protocol::TRACKING_PORT);
    if (found == macSockets.end())
    {
        return false;
    }
    uint8_t buffer[65536];
    ssize_t got;
    while ((got = recv(found->second, buffer, sizeof(buffer), MSG_DONTWAIT)) > 0)
    {
        trackingBytes.insert(trackingBytes.end(), buffer, buffer + got);
    }
    constexpr size_t record = sizeof(protocol::TcpRecordHeader) + sizeof(protocol::TrackingPacket);
    bool any = false;
    while (trackingBytes.size() >= record)
    {
        memcpy(newest, trackingBytes.data() + sizeof(protocol::TcpRecordHeader), sizeof(*newest));
        trackingBytes.erase(trackingBytes.begin(), trackingBytes.begin() + record);
        any = true;

        const protocol::TrackingPacket& p = *newest;
        fprintf(packetFile, "%" PRId64 ",%u,%u,%g,%g,%g,%g", p.timestampNs, p.trackingFlags, p.buttonState,
                p.leftTrigger + p.rightTrigger, p.leftGrip + p.rightGrip, fabs(p.leftThumbstick[0]) + fabs(p.leftThumbstick[1]),
                fabs(p.rightThumbstick[0]) + fabs(p.rightThumbstick[1]));
        double joints = 0;
        for (int i = 0; i < 26 * 4; ++i)
        {
            joints += fabs((&p.leftHandJoints[0][0])[i]) + fabs((&p.rightHandJoints[0][0])[i]);
        }
        fprintf(packetFile, ",%g,%.9g", joints, p.ipd);
        const auto put = [](const float* values, int count) {
            for (int i = 0; i < count; ++i)
            {
                fprintf(packetFile, ",%.9g", values[i]);
            }
        };
        put(p.headPosition, 3), put(p.headOrientation, 4), put(p.headLinearVelocity, 3), put(p.headAngularVelocity, 3);
        put(p.leftControllerPos, 3), put(p.leftControllerRot, 4);
        put(p.leftControllerLinearVelocity, 3), put(p.leftControllerAngularVelocity, 3);
        put(p.rightControllerPos, 3), put(p.rightControllerRot, 4);
        put(p.rightControllerLinearVelocity, 3), put(p.rightControllerAngularVelocity, 3);
        put(p.rightControllerAimPos, 3), put(p.rightControllerAimRot, 4);
        put(p.rightControllerAimLinearVelocity, 3), put(p.rightControllerAimAngularVelocity, 3);
        put(p.leftControllerAimPos, 3), put(p.leftControllerAimRot, 4);
        put(p.leftControllerAimLinearVelocity, 3), put(p.leftControllerAimAngularVelocity, 3);
        fputc('\n', packetFile);
    }
    return any;
}

// NAL headers of the pieces the fake Mac sends: H.265 (type << 1), H.264 (nal_ref_idc 3 or 2, type).
struct Headers
{
    uint8_t first, second, key, picture; // VPS SPS IDR P, or SPS PPS IDR P
};
constexpr Headers kH265 = {32 << 1, 33 << 1, 19 << 1, 1 << 1};
constexpr Headers kH264 = {0x67, 0x68, 0x65, 0x41};
static bool sendH264 = false;

// Keyframe requests on the control connection.
static bool keyframeWanted = false;
static int64_t lastKeyframeNs = 0;

static void SendPiece(uint32_t frame, int64_t timeNs, uint8_t nalHeader, bool last, bool keyframe)
{
    uint8_t data[sizeof(protocol::TcpVideoNalHeader) + 64] = {};
    protocol::TcpVideoNalHeader header;
    header.presentationTimeNs = timeNs;
    header.frameIndex = frame;
    header.payloadSize = 64;
    header.codec = (uint8_t)(sendH264 ? protocol::VideoCodec::H264 : protocol::VideoCodec::H265);
    header.flags = keyframe ? protocol::VIDEO_FLAG_KEYFRAME : 0;
    memcpy(data, &header, sizeof(header));
    const uint8_t start[] = {0, 0, 0, 1, nalHeader, last};
    memcpy(data + sizeof(header), start, sizeof(start));
    SendRecord(protocol::VIDEO_PORT, protocol::TcpRecordType::VideoNal, data, sizeof(data));
}

static void WaitForPicture(int64_t presentationTimeUs);

// --- Surface swapchain ----------------------------------------------------------------------------------------------
// XR_KHR_android_surface_swapchain with XR_FB_android_surface_swapchain_create (lab option "surface"). The decoder is
// the surface's one producer; it queues pictures with releaseOutputBufferAtTime. The compositor composes each refresh
// whose layers used the surface latch_lead_us before its display time, as BufferQueue acquires with a presentation time:
// first in, first out, the front picture retired while the next one is due, then taken if due itself. Times are those
// of the client's steady_clock, display times converted from XrTime.

static long jniAttaches = 0, jniDetaches = 0;
static XrSwapchain const kSurfaceSwapchain = (XrSwapchain)0x5f;
static ANativeWindow* const kSurfaceWindow = (ANativeWindow*)0x5e;
static jobject const kSurfaceObject = (jobject)0x5d;
static int64_t ClientNs() { return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct SurfaceBuffer
{
    int64_t us = 0;
    int64_t timestampNs = 0;
    int64_t queuedNs = 0;
};
struct SurfaceComposition
{
    long refresh = 0;
    int64_t displayNs = 0;
    XrQuaternionf orientation = {};
    bool hasPosition = false; // the head's position: halfway between the eyes of a projection layer
    XrVector3f position = {};
};
static struct FakeSurface
{
    std::mutex mutex;
    bool exists = false;
    long made = 0;
    long windowRefs = 0;           // ANativeWindow_fromSurface minus ANativeWindow_release
    long producer = 0;             // number of the codec connected, 0: none
    long connects = 0;
    std::deque<SurfaceBuffer> queue;
    bool holding = false;
    SurfaceBuffer shown;
    std::deque<SurfaceComposition> compositions;
    std::map<int64_t, XrPosef> sent; // each picture's render pose
    long released = 0, latched = 0, retired = 0, blocked = 0, notRendered = 0, untimed = 0, afterFree = 0;
    long secondProducer = 0, disconnectedQueued = 0, wrongCalls = 0, match = 0, mismatch = 0, none = 0, refused = 0;
    long projectionLayers = 0, quadLayers = 0, earliest = 0, wrongSize = 0, rendered = 0;
    uint32_t width = 0, height = 0;           // declared
    uint32_t codecWidth = 0, codecHeight = 0; // of the pictures of the codec that writes into it
    AMediaCodec* producerCodec = nullptr;
    void (*renderedCallback)(AMediaCodec*, void*, int64_t, int64_t) = nullptr;
    void* renderedContext = nullptr;
    std::deque<std::pair<int64_t, int64_t>> renderedDue; // picture, when the compositor took it
    int64_t mostAheadNs = 0;       // the latest timestamp after its release
    int64_t lastShownUs = 0;
} surface;

static double Dot(const XrQuaternionf& a, const XrQuaternionf& b)
{
    return (double)a.x * b.x + (double)a.y * b.y + (double)a.z * b.z + (double)a.w * b.w;
}

// The compositions due by nowNs; surface.mutex held.
static void SurfaceCompose(int64_t nowNs)
{
    while (!surface.compositions.empty() && surface.compositions.front().displayNs - options.latch_lead_us * 1000 <= nowNs)
    {
        const SurfaceComposition composition = surface.compositions.front();
        surface.compositions.pop_front();
        const int64_t latchNs = composition.displayNs - options.latch_lead_us * 1000;
        size_t size = 0;
        while (size < surface.queue.size() && surface.queue[size].queuedNs <= latchNs) ++size;
        const auto due = [&](size_t i) { return surface.queue[i].timestampNs <= composition.displayNs; };
        while (size >= 2 && due(1))
        {
            surface.queue.pop_front();
            --size;
            ++surface.retired;
        }
        if (size >= 1 && due(0))
        {
            surface.shown = surface.queue.front();
            surface.renderedDue.push_back({surface.shown.us, latchNs});
            surface.queue.pop_front();
            surface.holding = true;
            ++surface.latched;
            if (surface.shown.us < surface.lastShownUs) Log("FAKE ERROR the surface shows an older picture");
            surface.lastShownUs = surface.shown.us;
        }
        if (!surface.holding)
        {
            ++surface.none;
            continue;
        }
        // The picture whose render pose the layer has: the nearest one.
        int64_t nearest = 0;
        double best = 1e9;
        for (const auto& [us, pose] : surface.sent)
        {
            double distance = 1 - std::fabs(Dot(pose.orientation, composition.orientation));
            if (composition.hasPosition)
            {
                const XrVector3f& a = pose.position;
                const XrVector3f& b = composition.position;
                distance += std::fabs(a.x - b.x) + std::fabs(a.y - b.y) + std::fabs(a.z - b.z);
            }
            if (distance < best) best = distance, nearest = us;
        }
        if (nearest == surface.shown.us) ++surface.match;
        else
        {
            if (surface.mismatch++ < 5)
                Log("FAKE surface: refresh %ld shows picture %lld with the pose of %lld", composition.refresh,
                    (long long)surface.shown.us, (long long)nearest);
        }
    }
}

static void SurfaceSummary()
{
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (surface.made == 0 && surface.refused == 0) return;
    Log("FAKE surface: made=%ld window_refs=%ld producer=%ld connects=%ld released=%ld latched=%ld retired=%ld "
        "wrong_size=%ld rendered=%ld blocked=%ld not_rendered=%ld untimed=%ld after_free=%ld second_producer=%ld disconnected_queued=%ld "
        "wrong_calls=%ld match=%ld mismatch=%ld none=%ld refused=%ld projection_layers=%ld quad_layers=%ld "
        "most_ahead_us=%lld jni_attaches=%ld jni_detaches=%ld",
        surface.made, surface.windowRefs, surface.producer, surface.connects, surface.released, surface.latched,
        surface.retired, surface.wrongSize, surface.rendered, surface.blocked, surface.notRendered, surface.untimed, surface.afterFree,
        surface.secondProducer, surface.disconnectedQueued, surface.wrongCalls, surface.match, surface.mismatch,
        surface.none, surface.refused, surface.projectionLayers, surface.quadLayers,
        (long long)(surface.mostAheadNs / 1000), jniAttaches, jniDetaches);
}


static bool IsSilent()
{
    return options.silent_at != 0 && refresh >= options.silent_at &&
           (options.silent_until == 0 || refresh < options.silent_until);
}

// The control records of the client. FrameTiming is kept: sequence, refreshes, period, presentation time, decoded
// before the wake-up, and the size of the payload. With answer_keyframes a keyframe request is answered.
static long latencyReports = 0, latencyReportsWithTotal = 0; // the "client latency" lines of the Mac's log

static void ReadControl()
{
    const auto found = macSockets.find(protocol::CONTROL_PORT);
    if (found == macSockets.end())
    {
        return;
    }
    std::vector<uint8_t>& bytes = controlBytes;
    uint8_t buffer[65536];
    ssize_t got;
    while ((got = recv(found->second, buffer, sizeof(buffer), MSG_DONTWAIT)) > 0)
    {
        bytes.insert(bytes.end(), buffer, buffer + got);
    }
    while (bytes.size() >= sizeof(protocol::TcpRecordHeader))
    {
        protocol::TcpRecordHeader header;
        memcpy(&header, bytes.data(), sizeof(header));
        const size_t whole = sizeof(header) + header.payloadSize;
        if (header.magic != protocol::TCP_RECORD_MAGIC || header.payloadSize > 65536)
        {
            Log("FAKE bad control record");
            bytes.clear();
            return;
        }
        if (bytes.size() < whole)
        {
            return;
        }
        const uint8_t* payload = bytes.data() + sizeof(header);
        if (header.type == protocol::TcpRecordType::ClientConnect && header.payloadSize >= protocol::CLIENT_CONNECT_BASE_SIZE)
        {
            protocol::ClientConnect connect = {};
            memcpy(&connect, payload, std::min<size_t>(header.payloadSize, sizeof(connect)));
            Log("FAKE client capabilities 0x%x", connect.clientCapabilities);
        }
        if (header.type == protocol::TcpRecordType::Control && header.payloadSize >= protocol::FRAME_TIMING_BASE_SIZE &&
            payload[0] == static_cast<uint8_t>(protocol::ControlType::FrameTiming))
        {
            // As the Mac: the known prefix of a longer report counts, and a shorter one leaves the rest zero.
            protocol::FrameTiming timing = {};
            const size_t known = options.mac_reads_v1 ? protocol::FRAME_TIMING_BASE_SIZE : sizeof(timing);
            memcpy(&timing, payload, std::min<size_t>(header.payloadSize, known));
            fprintf(timingFile, "%u,%u,%u,%" PRId64 ",%d,%u,%u,%d\n", timing.sequence, timing.refreshes,
                    timing.displayPeriodNs, timing.presentationTimeNs, timing.decodedBeforeWakeNs, header.payloadSize,
                    timing.version, timing.wakeLeadNs);
        }
        if (header.type == protocol::TcpRecordType::Control && header.payloadSize >= sizeof(protocol::LatencyReport) &&
            payload[0] == static_cast<uint8_t>(protocol::ControlType::LatencyReport))
        {
            protocol::LatencyReport report = {};
            memcpy(&report, payload, sizeof(report));
            ++latencyReports;
            if (report.totalClientLatencyMs > 0) ++latencyReportsWithTotal;
        }
        if (options.answer_keyframes && header.type == protocol::TcpRecordType::Control &&
            header.payloadSize >= sizeof(protocol::RequestKeyframe) &&
            payload[0] == static_cast<uint8_t>(protocol::ControlType::RequestKeyframe))
        {
            // As the Mac's coalescer: a request within 200 ms after a keyframe was sent is taken as answered.
            if (SteadyNs() - lastKeyframeNs >= 200000000)
            {
                keyframeWanted = true;
            }
            else
            {
                Log("FAKE keyframe request coalesced");
            }
        }
        bytes.erase(bytes.begin(), bytes.begin() + whole);
    }
}

static bool IsDrawn(long at)
{
    return options.no_render_at == 0 || at < options.no_render_at || at >= options.no_render_at + options.no_render_for;
}

// One picture, drawn with the newest tracking sample exactly as it was sent. While the headset does not draw it sends
// no samples, and the Mac's app goes on drawing with the last one.
static void MacFrame()
{
    ReadControl();
    static protocol::TrackingPacket last;
    static bool hasLast = false;
    protocol::TrackingPacket packet;
    if (ReadTracking(&packet))
    {
        last = packet;
        hasLast = true;
    }
    else if (IsDrawn(refresh) || !hasLast)
    {
        return;
    }
    packet = last;
    if (options.mac_sample_phase_us > 0 && macSockets.count(protocol::CONTROL_PORT) != 0)
    {
        // As a Mac whose read came (phase + margin) after the arrival of the frame loop's sample: the client should
        // send one phase after it. Sent whether or not the client asked, as a Mac that ignored the capability would.
        static uint32_t sequence = 0;
        protocol::SamplePhase report;
        report.sequence = sequence++;
        report.sampleId = DisplayTime();
        report.marginNs = 300000;
        report.readAfterArrivalNs = (int32_t)(options.mac_sample_phase_us * 1000 + report.marginNs);
        report.framePeriodNs = (uint32_t)basePeriodNs;
        SendRecord(protocol::CONTROL_PORT, protocol::TcpRecordType::Control, &report, sizeof(report));
    }
    if (macSockets.count(protocol::VIDEO_PORT) == 0 || IsSilent())
    {
        return;
    }
    static uint32_t frame = 0;
    ++frame;
    const int64_t timeNs = 5000000000000 + (int64_t)frame * basePeriodNs;
    if (options.no_pose_every == 0 || frame % options.no_pose_every != 0)
    {
        protocol::TcpRenderPose pose;
        pose.presentationTimeNs = timeNs;
        pose.frameIndex = frame;
        memcpy(pose.position, packet.headPosition, sizeof(pose.position));
        memcpy(pose.orientation, packet.headOrientation, sizeof(pose.orientation));
        if (options.no_id_every == 0 || frame % options.no_id_every != 0)
        {
            const lab::IdHalves id = lab::SplitId(packet.timestampNs + options.id_ahead_us * 1000);
            pose.reserved = id.reserved;
            pose.reserved2 = id.reserved2;
        }
        SendRecord(protocol::VIDEO_PORT, protocol::TcpRecordType::RenderPose, &pose, sizeof(pose));
        std::lock_guard<std::mutex> lock(surface.mutex);
        surface.sent[timeNs / 1000] = {{pose.orientation[0], pose.orientation[1], pose.orientation[2], pose.orientation[3]},
                                       {pose.position[0], pose.position[1], pose.position[2]}};
        while (surface.sent.size() > 256) surface.sent.erase(surface.sent.begin());
    }
    if (options.resize_at != 0 && (long)frame == options.resize_at && macSockets.count(protocol::CONTROL_PORT) != 0)
    {
        protocol::StreamConfigUpdate update;
        update.sequence = 1;
        update.renderWidth = 2880;
        update.renderHeight = 1504;
        update.encodedWidth = 2880;
        update.encodedHeight = 1504;
        update.refreshRateHz = (uint32_t)options.hz;
        SendRecord(protocol::CONTROL_PORT, protocol::TcpRecordType::Control, &update, sizeof(update));
        keyframeWanted = true;
        Log("FAKE the Mac resizes its stream to 2880x1504 from frame %u", frame);
    }
    const bool wantH264 = (options.h264_from != 0 && (long)frame >= options.h264_from) ||
                          (options.switch_codec_on_rebuild && rebuildAsked);
    const bool switchCodec = wantH264 && !sendH264;
    if (switchCodec)
    {
        sendH264 = true;
        Log("FAKE the Mac sends H.264 from frame %u", frame);
    }
    const Headers& nal = sendH264 ? kH264 : kH265;
    if (frame % options.keyframe_every == 1 % options.keyframe_every || streamStarts || switchCodec || keyframeWanted)
    {
        streamStarts = false;
        keyframeWanted = false;
        lastKeyframeNs = SteadyNs();
        static bool cut = options.cut_first_keyframe != 0;
        if (!cut)
        {
            SendPiece(frame, timeNs, nal.first, false, true);
        }
        cut = false;
        static bool midDone = false;
        if (options.rebuild_mid_keyframe && rebuildAsked && !midDone)
        {
            // The rest of this keyframe only once the new decoder is there: it is built in the middle of the keyframe.
            midDone = true;
            const int64_t until = SteadyNs() + 3000000000;
            while (!rebuiltDecoderIn && SteadyNs() < until)
            {
                usleep(1000);
            }
            Log("FAKE the Mac sends the rest of keyframe %u %s the new decoder came", frame,
                rebuiltDecoderIn ? "after" : "although not");
        }
        SendPiece(frame, timeNs, nal.second, false, true);
        SendPiece(frame, timeNs, nal.key, true, true);
    }
    else
    {
        SendPiece(frame, timeNs, nal.picture, false, false);
        SendPiece(frame, timeNs, nal.picture, true, false);
    }
    if (refresh != options.hold_at)
    {
        WaitForPicture(timeNs / 1000);
    }
}

// --- Decoder --------------------------------------------------------------------------------------------------------

static std::mutex decoderMutex;
static std::condition_variable decoderWake;
static std::deque<int64_t> decoded;   // waiting for dequeueOutputBuffer
static std::deque<int64_t> pictures;  // released to the image reader
static std::deque<int64_t> decodedAtNs; // when each of decoded came in (late_output_us)
static int64_t surfaceNewestUs = 0;    // the newest picture released into the surface swapchain
// The client asked for a surface swapchain. Its frame thread makes it of the decoder's size once the decoder asks,
// while the decoder's thread waits: the Mac waits for no picture on the frame thread before the first one came.
static std::atomic<bool> surfaceAsked{false};
static int64_t outputUs = 0;
static int64_t acquiredUs = 0;
static uint8_t inputBuffer[4096];
// As the client's AImageReader_new: with so many pictures in the reader the decoder can give no more.
constexpr size_t kReaderImages = 3;
// The decoder's input buffers. With so many pictures waiting for their output it takes no more input.
constexpr size_t kInputBuffers = 8;

static void WaitForPicture(int64_t presentationTimeUs)
{
    if (options.late_output_us != 0)
    {
        return; // the Mac does not wait for a decoder that is late
    }
    const bool faults = options.lose_every || options.codec_error_at || options.codec_stuck_at ||
                        options.strict_parameters || options.first_input_after_us || options.cut_first_keyframe ||
                        options.answer_keyframes || options.start_mid_gop || options.h264_from;
    std::unique_lock<std::mutex> lock(decoderMutex);
    const bool firstOnSurface = surfaceAsked && surfaceNewestUs == 0;
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(faults || firstOnSurface ? 20 : 2000);
    decoderWake.wait_until(lock, until, [&] {
        return pictures.size() >= kReaderImages || (!pictures.empty() && pictures.back() >= presentationTimeUs) ||
               surfaceNewestUs >= presentationTimeUs;
    });
}

extern "C"
{
const char* AMEDIAFORMAT_KEY_HEIGHT = "height";
const char* AMEDIAFORMAT_KEY_MAX_INPUT_SIZE = "max-input-size";
const char* AMEDIAFORMAT_KEY_MIME = "mime";
const char* AMEDIAFORMAT_KEY_WIDTH = "width";
}

// A format keeps its keys, so that the client's log says what it asked for. The fake component takes every key.
struct AMediaFormat
{
    std::map<std::string, std::string> values;
    std::string text;
};
struct AMediaCodec
{
    std::string name;
    AMediaFormat configured;
    bool refuses = false;
    long number = 0;              // 1 for the first codec of the process
    long asked = 0;               // input buffers asked for
    long takenWhileStuck = 0;
    bool failed = false;          // in its error state
    bool stuck = false;
    long errorReturns = 0;        // calls that returned an error
    long inputs = 0;              // buffers with data queued
    bool waitedAgain = false;     // asked to wait for an input buffer, not the first time
    bool surface = false;         // configured with the surface swapchain's window
    std::chrono::steady_clock::time_point started;
};
static long codecsMade = 0;
static long codecsAlive = 0;
static bool firstCodecAlive = false;

static bool IsAvc(const std::string& name) { return name.find("avc") != std::string::npos; }
static int firstCodecKind = -1; // IsAvc of codec 1
static AMediaCodec* MakeCodec(std::string name, bool refuses)
{
    std::lock_guard<std::mutex> lock(decoderMutex);
    auto* codec = new AMediaCodec{std::move(name), {}, refuses};
    codec->number = ++codecsMade;
    ++codecsAlive;
    firstCodecAlive = firstCodecAlive || codec->number == 1;
    if (codec->number == 1) firstCodecKind = IsAvc(codec->name);
    Log("FAKE codec %ld made: %s", codec->number, codec->name.c_str());
    return codec;
}

static bool Faulty(const AMediaCodec* codec) { return codec->number == 1; }
// Slow and failing starts are for the new decoders of a rebuild: those of the first codec's kind.
static bool SlowKind(const AMediaCodec* codec) { return codec->number > 1 && (int)IsAvc(codec->name) == firstCodecKind; }


// The codec lets the surface go: what it queued and no composition took goes with it.
static void SurfaceDisconnect(AMediaCodec* codec)
{
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (!codec->surface || surface.producer != codec->number) return;
    SurfaceCompose(ClientNs());
    surface.disconnectedQueued += (long)surface.queue.size();
    surface.queue.clear();
    surface.producer = 0;
    surface.producerCodec = nullptr;
    surface.renderedCallback = nullptr;
    surface.renderedDue.clear();
    codec->surface = false;
    Log("FAKE surface: codec %ld lets the surface go", codec->number);
}

extern "C"
{
AMediaFormat* AMediaFormat_new() { return new AMediaFormat; }
media_status_t AMediaFormat_delete(AMediaFormat* format) { delete format; return AMEDIA_OK; }
void AMediaFormat_setInt32(AMediaFormat* format, const char* key, int32_t value) { format->values[key] = "int32(" + std::to_string(value) + ")"; }
void AMediaFormat_setString(AMediaFormat* format, const char* key, const char* value) { format->values[key] = std::string("string(") + value + ")"; }
const char* AMediaFormat_toString(AMediaFormat* format)
{
    format->text.clear();
    for (const auto& [key, value] : format->values) format->text += (format->text.empty() ? "" : ", ") + key + ": " + value;
    return format->text.c_str();
}
AMediaCodec* AMediaCodec_createDecoderByType(const char* mime)
{
    return MakeCodec(std::string("c2.fake.") + (strcmp(mime, "video/avc") == 0 ? "avc" : "hevc") + ".decoder", false);
}
AMediaCodec* AMediaCodec_createCodecByName(const char* name)
{
    return options.low_latency == 0 ? nullptr : MakeCodec(name, options.low_latency == 2);
}
media_status_t AMediaCodec_getName(AMediaCodec* codec, char** name) { *name = strdup(codec->name.c_str()); return AMEDIA_OK; }
void AMediaCodec_releaseName(AMediaCodec*, char* name) { free(name); }
media_status_t AMediaCodec_configure(AMediaCodec* codec, const AMediaFormat* format, ANativeWindow* window, AMediaCrypto*, uint32_t)
{
    if (codec->refuses) return AMEDIA_ERROR_UNSUPPORTED;
    if (window == kSurfaceWindow)
    {
        std::lock_guard<std::mutex> lock(surface.mutex);
        if (!surface.exists || surface.windowRefs <= 0)
        {
            ++surface.afterFree;
            Log("FAKE ERROR codec %ld is configured with a surface that is gone", codec->number);
            return AMEDIA_ERROR_UNKNOWN;
        }
        if (surface.producer != 0)
        {
            ++surface.secondProducer;
            Log("FAKE codec %ld cannot connect: codec %ld writes into the surface", codec->number, surface.producer);
            return AMEDIA_ERROR_UNKNOWN; // as BufferQueue: one producer
        }
        surface.producer = codec->number;
        surface.producerCodec = codec;
        surface.renderedCallback = nullptr;
        ++surface.connects;
        codec->surface = true;
        const auto size = [&](const char* key) {
            const auto found = format->values.find(key);
            return found == format->values.end() ? 0u : (uint32_t)std::stoul(found->second.substr(6)); // int32(N)
        };
        surface.codecWidth = size("width");
        surface.codecHeight = size("height");
        if (surface.codecWidth != surface.width || surface.codecHeight != surface.height)
        {
            ++surface.wrongSize;
            Log("FAKE ERROR the surface is declared %ux%u, the pictures are %ux%u", surface.width, surface.height,
                surface.codecWidth, surface.codecHeight);
        }
        Log("FAKE surface: codec %ld connects, %ux%u", codec->number, surface.codecWidth, surface.codecHeight);
    }
    codec->configured.values = format->values;
    return AMEDIA_OK;
}
media_status_t AMediaCodec_start(AMediaCodec* codec)
{
    if (SlowKind(codec) && options.codec_start_ms)
    {
        Log("FAKE codec %ld starts slowly", codec->number);
        std::this_thread::sleep_for(std::chrono::milliseconds(options.codec_start_ms));
    }
    {
        std::lock_guard<std::mutex> lock(decoderMutex);
        static long startsFailed = 0;
        if (SlowKind(codec) && startsFailed < options.codec_start_fails)
        {
            ++startsFailed;
            Log("FAKE codec %ld does not start", codec->number);
            return AMEDIA_ERROR_UNKNOWN;
        }
        if (options.codec_limit && firstCodecAlive && codecsAlive > options.codec_limit)
        {
            Log("FAKE codec %ld cannot start while %ld others exist", codec->number, codecsAlive - 1);
            return AMEDIA_ERROR_UNKNOWN;
        }
    }
    codec->started = std::chrono::steady_clock::now();
    return AMEDIA_OK;
}
media_status_t AMediaCodec_stop(AMediaCodec* codec)
{
    SurfaceDisconnect(codec);
    if (codec->number == 1 && options.codec_stop_ms)
    {
        Log("FAKE codec 1 stops slowly");
        std::this_thread::sleep_for(std::chrono::milliseconds(options.codec_stop_ms));
    }
    return AMEDIA_OK;
}
media_status_t AMediaCodec_delete(AMediaCodec* codec)
{
    SurfaceDisconnect(codec);
    {
        std::lock_guard<std::mutex> lock(decoderMutex);
        Log("FAKE codec %ld deleted after %ld error returns", codec->number, codec->errorReturns);
        --codecsAlive;
        firstCodecAlive = firstCodecAlive && codec->number != 1;
    }
    delete codec;
    return AMEDIA_OK;
}
AMediaFormat* AMediaCodec_getInputFormat(AMediaCodec* codec) { return new AMediaFormat{codec->configured.values, ""}; }
AMediaFormat* AMediaCodec_getOutputFormat(AMediaCodec*) { return new AMediaFormat{{{"mime", "string(video/raw)"}}, ""}; }
uint8_t* AMediaCodec_getInputBuffer(AMediaCodec*, size_t, size_t* size) { *size = sizeof(inputBuffer); return inputBuffer; }
ssize_t AMediaCodec_dequeueInputBuffer(AMediaCodec* codec, int64_t timeoutUs)
{
    static long piece = 0;
    {
        std::lock_guard<std::mutex> lock(decoderMutex);
        ++codec->asked;
        if (timeoutUs > 0 && codec->asked > 1 && !codec->waitedAgain)
        {
            codec->waitedAgain = true;
            Log("FAKE codec %ld waited for an input buffer again", codec->number);
        }
        if (Faulty(codec) && options.codec_error_at && codec->asked >= options.codec_error_at && !codec->failed)
        {
            codec->failed = true;
            Log("FAKE codec %ld goes into its error state", codec->number);
        }
        if (Faulty(codec) && options.codec_stuck_at && codec->asked >= options.codec_stuck_at && !codec->stuck)
        {
            codec->stuck = true;
            Log("FAKE codec %ld is stuck", codec->number);
        }
        if (codec->failed)
        {
            ++codec->errorReturns;
            return AMEDIA_ERROR_UNKNOWN;
        }
        if (codec->stuck && codec->takenWhileStuck++ >= options.codec_stuck_takes)
        {
            return AMEDIACODEC_INFO_TRY_AGAIN_LATER;
        }
        if (decoded.size() >= kInputBuffers)
        {
            return AMEDIACODEC_INFO_TRY_AGAIN_LATER;
        }
    }
    if (options.first_input_after_us)
    {
        const auto ready = codec->started + std::chrono::microseconds(options.first_input_after_us);
        const auto now = std::chrono::steady_clock::now();
        if (now < ready)
        {
            if (now + std::chrono::microseconds(timeoutUs) < ready)
            {
                std::this_thread::sleep_for(std::chrono::microseconds(timeoutUs));
                return AMEDIACODEC_INFO_TRY_AGAIN_LATER;
            }
            std::this_thread::sleep_until(ready);
        }
    }
    return options.lose_every != 0 && ++piece % options.lose_every == 0 ? -1 : 0;
}
// Pieces are 64 bytes; byte 4 is the NAL header, byte 5 says whether it is the last piece of the picture.
static bool HasPiece(size_t size, uint8_t header)
{
    for (size_t at = 0; at + 64 <= size; at += 64)
    {
        if (inputBuffer[at + 4] == header) return true;
    }
    return false;
}
static const Headers& HeadersOf(const AMediaCodec* codec)
{
    return codec->name.find("avc") != std::string::npos ? kH264 : kH265;
}
media_status_t AMediaCodec_queueInputBuffer(AMediaCodec* codec, size_t, off_t, size_t size, uint64_t timeUs, uint32_t)
{
    std::lock_guard<std::mutex> lock(decoderMutex);
    if (codec->failed)
    {
        ++codec->errorReturns;
        return AMEDIA_ERROR_UNKNOWN;
    }
    const Headers& nal = HeadersOf(codec);
    const bool key = HasPiece(size, nal.key);
    if (options.strict_parameters && key && !(HasPiece(size, nal.first) && HasPiece(size, nal.second)))
    {
        codec->failed = true;
        Log("FAKE codec %ld got a keyframe without its parameter sets and goes into its error state", codec->number);
        return AMEDIA_OK; // as MediaCodec: the error shows in the next calls
    }
    if (options.strict_parameters && size > 0 && codec->inputs == 0 && !key)
    {
        codec->failed = true;
        Log("FAKE codec %ld got a P frame first and goes into its error state", codec->number);
        return AMEDIA_OK;
    }
    if (size > 0 && codec->inputs++ == 0)
    {
        Log("FAKE codec %ld first input: %s", codec->number, key ? "keyframe" : "no keyframe");
    }
    if (codec->stuck)
    {
        return AMEDIA_OK; // taken, but nothing comes out
    }
    // Every piece is 64 bytes, and the client may put several into one buffer: the last one says whether the picture
    // is complete.
    if (size >= 64 && inputBuffer[size - 64 + 5] != 0) // the last piece of a picture
    {
        decoded.push_back((int64_t)timeUs);
        decodedAtNs.push_back(SteadyNs());
        decoderWake.notify_all();
    }
    return AMEDIA_OK;
}
ssize_t AMediaCodec_dequeueOutputBuffer(AMediaCodec* codec, AMediaCodecBufferInfo* info, int64_t timeoutUs)
{
    std::unique_lock<std::mutex> lock(decoderMutex);
    if (codec->failed)
    {
        ++codec->errorReturns; // at once, as a codec in its error state does
        return AMEDIA_ERROR_UNKNOWN;
    }
    if (!decoderWake.wait_for(lock, std::chrono::microseconds(timeoutUs),
                              [] { return !decoded.empty() && pictures.size() < kReaderImages; }))
    {
        return AMEDIACODEC_INFO_TRY_AGAIN_LATER;
    }
    if (options.late_output_us != 0)
    {
        const int64_t readyNs = decodedAtNs.front() + options.late_output_us * 1000;
        if (SteadyNs() < readyNs)
        {
            lock.unlock();
            std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<int64_t>(readyNs - SteadyNs(), timeoutUs * 1000)));
            lock.lock();
            if (SteadyNs() < readyNs || decoded.empty()) return AMEDIACODEC_INFO_TRY_AGAIN_LATER;
        }
    }
    lock.unlock();
    usleep(300); // decoding
    lock.lock();
    outputUs = decoded.front();
    decoded.pop_front();
    decodedAtNs.pop_front();
    *info = {};
    info->presentationTimeUs = outputUs;
    return 0;
}
media_status_t AMediaCodec_releaseOutputBuffer(AMediaCodec* codec, size_t, bool render)
{
    if (codec->surface)
    {
        std::lock_guard<std::mutex> lock(surface.mutex);
        ++(render ? surface.untimed : surface.notRendered);
        if (render) Log("FAKE ERROR a picture goes into the surface without its time");
    }
    if (codec->surface)
    {
        std::lock_guard<std::mutex> lock(decoderMutex);
        surfaceNewestUs = std::max(surfaceNewestUs, outputUs); // decoded, though not shown
        decoderWake.notify_all();
        return AMEDIA_OK;
    }
    Call call("release", outputUs);
    std::lock_guard<std::mutex> lock(decoderMutex);
    pictures.push_back(outputUs);
    decoderWake.notify_all();
    return AMEDIA_OK;
}
int android_get_device_api_level()
{
    return 34;
}
media_status_t AMediaCodec_setOnFrameRenderedCallback(AMediaCodec* codec,
                                                      void (*callback)(AMediaCodec*, void*, int64_t, int64_t),
                                                      void* context)
{
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (codec->surface && surface.producer == codec->number)
    {
        surface.renderedCallback = callback;
        surface.renderedContext = context;
    }
    return AMEDIA_OK;
}
media_status_t AMediaCodec_releaseOutputBufferAtTime(AMediaCodec* codec, size_t, int64_t timestampNs)
{
    Call call("release", outputUs);
    const int64_t nowNs = ClientNs();
    {
        std::lock_guard<std::mutex> lock(surface.mutex);
        if (!codec->surface || !surface.exists || surface.windowRefs <= 0 || surface.producer != codec->number)
        {
            ++surface.afterFree;
            Log("FAKE ERROR codec %ld releases into a surface it has not got", codec->number);
            return AMEDIA_ERROR_UNKNOWN;
        }
        SurfaceCompose(nowNs);
        if ((long)surface.queue.size() + (surface.holding ? 1 : 0) >= options.surface_slots)
        {
            ++surface.blocked;
            Log("FAKE ERROR the decoder's release waits for a free buffer of the surface");
        }
        surface.queue.push_back({outputUs, timestampNs, nowNs});
        ++surface.released;
        surface.mostAheadNs = std::max(surface.mostAheadNs, timestampNs - nowNs);
        if (surface.released <= 3)
        {
            Log("FAKE surface: picture %lld released, due %lld us later", (long long)outputUs,
                (long long)((timestampNs - nowNs) / 1000));
        }
    }
    std::lock_guard<std::mutex> lock(decoderMutex);
    surfaceNewestUs = std::max(surfaceNewestUs, outputUs);
    decoderWake.notify_all();
    return AMEDIA_OK;
}
// The pictures and their buffers. A picture that goes back to the decoder while the GPU may still read it is counted:
// glFinish or a fence made after the last draw must come between. Only the previous picture, which AcquireFrame gives
// back, is judged; at the decoder's shutdown the client gives its picture back without either, as before.
struct FakeImage
{
    int buffer;
    int64_t us;
};
struct Gpu
{
    std::mutex mutex;
    long readers = 0;              // AImageReader_new
    long handedOut = 0;            // pictures acquired
    std::map<FakeImage*, bool> images; // live pictures
    bool acquiring = false;        // between acquireLatestImage and the first look at the new picture: the release
    FakeImage* acquired = nullptr; // the newest picture
    long sequence = 0;             // GL commands that count: draws, glFinish, fences
    long finished = 0;             // sequence of the last glFinish
    std::map<int, long> lastDraw;  // buffer -> sequence of its last draw
    int boundBuffer = -1;          // the buffer of the video texture
    long finishes = 0, unsafe = 0, shutdownReleases = 0, wrongBinding = 0, destroyedBound = 0, draws = 0;
    long imagesMade = 0, imagesDestroyed = 0, fencesMade = 0, fencesUsed = 0, mostBuffersHeld = 0;
    std::map<int, long> refs;      // buffer -> references the client holds
    std::map<long, int> imageBuffer; // EGLImage -> buffer; erased when destroyed
    long nextImage = 0;
    struct Fence { long sequence; bool flushed; };
    std::map<long, Fence> syncs;   // EGLSync -> fence
    long nextSync = 0;
    std::map<int, long> fenceFds;  // fd -> sequence
} gpu;
static char bufferMemory[64];
static AHardwareBuffer* BufferHandle(int buffer) { return (AHardwareBuffer*)&bufferMemory[buffer % 64]; }
static int BufferOf(const AHardwareBuffer* handle) { return (int)((const char*)handle - bufferMemory); }

static void GiveBack(AImage* image, int fenceFd)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    auto* fake = (FakeImage*)image;
    if (gpu.images.erase(fake) == 0)
    {
        Log("FAKE ERROR a picture given back twice");
        return;
    }
    long safeFrom = gpu.finished;
    if (fenceFd >= 0)
    {
        const auto found = gpu.fenceFds.find(fenceFd);
        if (found == gpu.fenceFds.end())
        {
            Log("FAKE ERROR a fence fd that EGL did not make");
        }
        else
        {
            safeFrom = std::max(safeFrom, found->second);
            gpu.fenceFds.erase(found);
            ++gpu.fencesUsed;
        }
        close(fenceFd); // AImage_deleteAsync owns it
    }
    if (!gpu.acquiring)
    {
        ++gpu.shutdownReleases;
    }
    else if (gpu.lastDraw[fake->buffer] > safeFrom)
    {
        ++gpu.unsafe;
    }
    delete fake;
}

static void GpuSummary()
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    long refsLeft = 0;
    for (const auto& [buffer, count] : gpu.refs) refsLeft += count;
    Log("FAKE gpu: pictures=%ld readers=%ld unsafe_releases=%ld shutdown_releases=%ld glFinish=%ld images_made=%ld "
        "images_destroyed=%ld wrong_binding=%ld destroyed_bound=%ld buffer_refs_left=%ld fences_made=%ld fences_used=%ld "
        "fence_fds_left=%zu most_buffers_held=%ld draws=%ld",
        gpu.handedOut, gpu.readers, gpu.unsafe, gpu.shutdownReleases, gpu.finishes, gpu.imagesMade,
        gpu.imagesDestroyed, gpu.wrongBinding, gpu.destroyedBound, refsLeft, gpu.fencesMade, gpu.fencesUsed,
        gpu.fenceFds.size(), gpu.mostBuffersHeld, gpu.draws);
}

media_status_t AImageReader_new(int32_t, int32_t, int32_t, int32_t, AImageReader** reader)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    ++gpu.readers;
    *reader = (AImageReader*)1;
    return AMEDIA_OK;
}
void AImageReader_delete(AImageReader*) {}
media_status_t AImageReader_getWindow(AImageReader*, ANativeWindow** window) { *window = (ANativeWindow*)1; return AMEDIA_OK; }
media_status_t AImageReader_acquireLatestImage(AImageReader*, AImage** image)
{
    Call call("acquire", DisplayTime()); // the client draws once per refresh
    std::lock_guard<std::mutex> lock(decoderMutex);
    if (pictures.empty())
    {
        return AMEDIA_IMGREADER_NO_BUFFER_AVAILABLE;
    }
    acquiredUs = pictures.back();
    pictures.clear();
    std::lock_guard<std::mutex> gpuLock(gpu.mutex);
    // The decoder writes into the buffers in turn; a new reader has buffers of its own.
    const int buffer = (int)((gpu.readers * options.buffers + gpu.handedOut++ % options.buffers) % 64);
    for (const auto& [held, live] : gpu.images)
    {
        if (held->buffer == buffer) Log("FAKE ERROR the decoder writes into a buffer that the client still holds");
    }
    auto* fake = new FakeImage{buffer, acquiredUs};
    gpu.images[fake] = true;
    gpu.acquired = fake;
    gpu.acquiring = true;
    *image = (AImage*)fake;
    return AMEDIA_OK;
}
void AImage_delete(AImage* image) { GiveBack(image, -1); }
void AImage_deleteAsync(AImage* image, int releaseFenceFd) { GiveBack(image, releaseFenceFd); }
media_status_t AImage_getHardwareBuffer(const AImage* image, AHardwareBuffer** buffer)
{
    *buffer = BufferHandle(((const FakeImage*)image)->buffer);
    return AMEDIA_OK;
}
media_status_t AImage_getTimestamp(const AImage* image, int64_t* timeNs)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    gpu.acquiring = false; // the picture before has gone back
    *timeNs = ((const FakeImage*)image)->us * 1000;
    return AMEDIA_OK;
}
media_status_t AImage_getWidth(const AImage*, int32_t* width) { *width = 3360; return AMEDIA_OK; }
media_status_t AImage_getHeight(const AImage*, int32_t* height) { *height = 1760; return AMEDIA_OK; }
media_status_t AImage_getCropRect(const AImage*, AImageCropRect* rect) { *rect = {0, 0, 3360, 1760}; return AMEDIA_OK; }
void AHardwareBuffer_acquire(AHardwareBuffer* buffer)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    ++gpu.refs[BufferOf(buffer)];
    long held = 0;
    for (const auto& [handle, count] : gpu.refs) held += count > 0 ? 1 : 0;
    gpu.mostBuffersHeld = std::max(gpu.mostBuffersHeld, held);
}
void AHardwareBuffer_release(AHardwareBuffer* buffer)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    if (--gpu.refs[BufferOf(buffer)] < 0) Log("FAKE ERROR a buffer released more often than acquired");
}
void AHardwareBuffer_describe(const AHardwareBuffer*, AHardwareBuffer_Desc* description)
{
    *description = {};
    description->width = 3360;
    description->height = 1760;
}

// --- EGL and OpenGL: nothing is drawn -------------------------------------------------------------------------------

EGLDisplay eglGetDisplay(EGLNativeDisplayType) { return (EGLDisplay)1; }
EGLBoolean eglInitialize(EGLDisplay, EGLint* major, EGLint* minor) { *major = 1, *minor = 5; return EGL_TRUE; }
EGLBoolean eglChooseConfig(EGLDisplay, const EGLint*, EGLConfig*, EGLint, EGLint* count) { *count = 1; return EGL_TRUE; }
EGLContext eglCreateContext(EGLDisplay, EGLConfig, EGLContext, const EGLint*) { return (EGLContext)1; }
static thread_local EGLContext currentContext = EGL_NO_CONTEXT;
EGLBoolean eglMakeCurrent(EGLDisplay, EGLSurface, EGLSurface, EGLContext context)
{
    currentContext = context;
    return EGL_TRUE;
}
EGLContext eglGetCurrentContext() { return currentContext; }
EGLBoolean eglDestroyContext(EGLDisplay, EGLContext) { return EGL_TRUE; }
EGLBoolean eglTerminate(EGLDisplay) { return EGL_TRUE; }
EGLint eglGetError() { return 0; }
const char* eglQueryString(EGLDisplay, EGLint name)
{
    if (name != EGL_EXTENSIONS) return "";
    return options.native_fence ? "EGL_KHR_image_base EGL_ANDROID_get_native_client_buffer EGL_KHR_fence_sync "
                                  "EGL_ANDROID_native_fence_sync"
                                : "EGL_KHR_image_base EGL_ANDROID_get_native_client_buffer";
}
static void* AnyHandle() { return (void*)1; }
static EGLClientBuffer GetNativeClientBuffer(const AHardwareBuffer* buffer) { return (EGLClientBuffer)buffer; }
static EGLImageKHR CreateImage(EGLDisplay, EGLContext, EGLenum target, EGLClientBuffer buffer, const EGLint*)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    if (target != EGL_NATIVE_BUFFER_ANDROID) Log("FAKE ERROR an image of something else than a buffer");
    if (options.image_fails > 0)
    {
        --options.image_fails;
        return EGL_NO_IMAGE_KHR;
    }
    ++gpu.imagesMade;
    gpu.imageBuffer[++gpu.nextImage] = BufferOf((const AHardwareBuffer*)buffer);
    return (EGLImageKHR)gpu.nextImage;
}
static EGLBoolean DestroyImage(EGLDisplay, EGLImageKHR image)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    if (gpu.imageBuffer.erase((long)image) == 0) Log("FAKE ERROR an image destroyed that does not exist");
    ++gpu.imagesDestroyed;
    return EGL_TRUE;
}
static void ImageTargetTexture(GLenum, GLeglImageOES image)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    const auto found = gpu.imageBuffer.find((long)image);
    if (found == gpu.imageBuffer.end())
    {
        ++gpu.destroyedBound;
        return;
    }
    gpu.boundBuffer = found->second;
    if (gpu.acquired == nullptr || gpu.images.count(gpu.acquired) == 0 || gpu.acquired->buffer != found->second)
    {
        ++gpu.wrongBinding;
    }
}
static EGLSyncKHR CreateSync(EGLDisplay, EGLenum type, const EGLint* attributes)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    if (!options.native_fence || options.fence_fails || type != EGL_SYNC_NATIVE_FENCE_ANDROID ||
        attributes == nullptr || attributes[0] != EGL_SYNC_NATIVE_FENCE_FD_ANDROID ||
        attributes[1] != EGL_NO_NATIVE_FENCE_FD_ANDROID)
    {
        return EGL_NO_SYNC_KHR;
    }
    gpu.syncs[++gpu.nextSync] = {++gpu.sequence, false};
    ++gpu.fencesMade;
    return (EGLSyncKHR)gpu.nextSync;
}
static EGLBoolean DestroySync(EGLDisplay, EGLSyncKHR sync)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    return gpu.syncs.erase((long)sync) == 1 ? EGL_TRUE : EGL_FALSE;
}
static EGLint DupNativeFenceFd(EGLDisplay, EGLSyncKHR sync)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    const auto found = gpu.syncs.find((long)sync);
    if (found == gpu.syncs.end() || !found->second.flushed)
    {
        return EGL_NO_NATIVE_FENCE_FD_ANDROID; // as on Android: the fd exists once the fence has been flushed
    }
    const int fd = open("/dev/null", O_RDONLY | O_CLOEXEC);
    gpu.fenceFds[fd] = found->second.sequence;
    return fd;
}
__eglMustCastToProperFunctionPointerType eglGetProcAddress(const char* name)
{
    const std::string wanted = name;
    const std::map<std::string, void*> functions = {
        {"eglGetNativeClientBufferANDROID", (void*)GetNativeClientBuffer}, {"eglCreateImageKHR", (void*)CreateImage},
        {"eglDestroyImageKHR", (void*)DestroyImage}, {"glEGLImageTargetTexture2DOES", (void*)ImageTargetTexture},
        {"eglCreateSyncKHR", (void*)CreateSync}, {"eglDestroySyncKHR", (void*)DestroySync},
        {"eglDupNativeFenceFDANDROID", (void*)DupNativeFenceFd}};
    const auto found = functions.find(wanted);
    return (__eglMustCastToProperFunctionPointerType)(found != functions.end() ? found->second : (void*)AnyHandle);
}
static bool sourceIsRawYuv = false;    // the shader source last given samples the picture's YUV as it is
static GLuint programInUse = 0;
static GLenum glError = GL_NO_ERROR;
void glActiveTexture(GLenum) {}
void glAttachShader(GLuint, GLuint) {}
void glBindBuffer(GLenum, GLuint) {}
void glBindFramebuffer(GLenum, GLuint) {}
void glBindTexture(GLenum, GLuint) {}
void glBindVertexArray(GLuint) {}
void glBlendFunc(GLenum, GLenum) {}
void glBufferData(GLenum, GLsizeiptr, const void*, GLenum) {}
void glClear(GLbitfield) {}
void glClearColor(GLfloat, GLfloat, GLfloat, GLfloat) {}
void glCompileShader(GLuint) {}
GLuint glCreateProgram() { return sourceIsRawYuv ? 2 : 1; }
GLuint glCreateShader(GLenum) { return 1; }
void glDeleteBuffers(GLsizei, const GLuint*) {}
void glDeleteFramebuffers(GLsizei, const GLuint*) {}
void glDeleteProgram(GLuint) {}
void glDeleteShader(GLuint) {}
void glDeleteTextures(GLsizei, const GLuint*) {}
void glDeleteVertexArrays(GLsizei, const GLuint*) {}
void glDisable(GLenum) {}
void glDrawArrays(GLenum, GLint, GLsizei)
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    ++gpu.draws;
    if (gpu.boundBuffer >= 0) gpu.lastDraw[gpu.boundBuffer] = ++gpu.sequence; // it may sample the video texture
}
void glEnable(GLenum) {}
void glEnableVertexAttribArray(GLuint) {}
void glFinish()
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    ++gpu.finishes;
    gpu.finished = ++gpu.sequence;
}
void glFlush()
{
    std::lock_guard<std::mutex> lock(gpu.mutex);
    for (auto& [sync, fence] : gpu.syncs) fence.flushed = true;
}
void glFramebufferTexture2D(GLenum, GLenum, GLenum, GLuint, GLint) {}
static void Names(GLsizei count, GLuint* names) { for (GLsizei i = 0; i < count; ++i) names[i] = 1; }
void glGenBuffers(GLsizei n, GLuint* names) { Names(n, names); }
void glGenFramebuffers(GLsizei n, GLuint* names) { Names(n, names); }
void glGenTextures(GLsizei n, GLuint* names) { Names(n, names); }
void glGenVertexArrays(GLsizei n, GLuint* names) { Names(n, names); }
void glGetProgramInfoLog(GLuint, GLsizei, GLsizei*, GLchar*) {}
void glGetShaderInfoLog(GLuint, GLsizei, GLsizei*, GLchar*) {}
void glGetProgramiv(GLuint, GLenum, GLint* value) { *value = GL_TRUE; }
void glGetShaderiv(GLuint, GLenum, GLint* value) { *value = GL_TRUE; }
GLint glGetUniformLocation(GLuint, const GLchar*) { return 1; }
void glLinkProgram(GLuint) {}
void glShaderSource(GLuint, GLsizei, const GLchar* const* source, const GLint*)
{
    sourceIsRawYuv = strstr(source[0], "__samplerExternal2DY2YEXT") != nullptr;
}
void glTexParameteri(GLenum, GLenum, GLint) {}
void glUniform1f(GLint, GLfloat) {}
void glUniform1i(GLint, GLint) {}
void glUniform2f(GLint, GLfloat, GLfloat) {}
void glUniformMatrix4fv(GLint, GLsizei, GLboolean, const GLfloat*) {}
void glUseProgram(GLuint program) { programInUse = program; }
// Lab word "yuvmatrix": the points of a picture as YUV, or as the RGB this driver makes of them.
const GLubyte* glGetString(GLenum)
{
    return (const GLubyte*)(options.yuv_ext ? "GL_OES_EGL_image_external_essl3 GL_EXT_YUV_target" : "GL_OES_EGL_image_external_essl3");
}
GLenum glGetError() { const GLenum error = glError; glError = GL_NO_ERROR; return error; }
void glGenRenderbuffers(GLsizei n, GLuint* names) { Names(n, names); }
void glBindRenderbuffer(GLenum, GLuint) {}
void glRenderbufferStorage(GLenum, GLenum, GLsizei, GLsizei) {}
void glFramebufferRenderbuffer(GLenum, GLenum, GLenum, GLuint) {}
void glDeleteRenderbuffers(GLsizei, const GLuint*) {}
GLenum glCheckFramebufferStatus(GLenum) { return GL_FRAMEBUFFER_COMPLETE; }
void glReadPixels(GLint, GLint, GLsizei width, GLsizei height, GLenum, GLenum, void* pixels)
{
    {
        std::lock_guard<std::mutex> lock(gpu.mutex);
        Log("FAKE glReadPixels %dx%d as %s, a picture bound %d, %ld refreshes", width, height,
            programInUse == 2 ? "yuv" : "rgb", gpu.boundBuffer >= 0, refresh);
    }
    if (options.yuv_error)
    {
        glError = GL_INVALID_OPERATION;
        return;
    }
    const bool bt709 = options.yuv_matrix == 709;
    for (int i = 0; i < width * height; ++i)
    {
        const double y = 60 + i % 16 * 8, u = options.yuv_grey ? 0 : (i % 7 - 3) * 10, v = options.yuv_grey ? 0 : (i % 5 - 2) * 14;
        const double raw[4] = {y, 128 + u, 128 + v, 255};
        const double rgb[4] = {1.1644 * (y - 16) + (bt709 ? 1.7927 : 1.5960) * v,
                               1.1644 * (y - 16) - (bt709 ? 0.2132 * u + 0.5329 * v : 0.3918 * u + 0.8130 * v),
                               1.1644 * (y - 16) + (bt709 ? 2.1124 : 2.0172) * u, 255};
        for (int c = 0; c < 4; ++c)
            ((uint8_t*)pixels)[4 * i + c] = (uint8_t)std::lround(std::clamp((programInUse == 2 ? raw : rgb)[c], 0.0, 255.0));
    }
}
void glVertexAttribPointer(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {}
void glViewport(GLint, GLint, GLsizei, GLsizei) {}
}

// --- JNI and the surface's window -----------------------------------------------------------------------------------

static JNIEnv fakeEnv = {};
static thread_local bool jniAttached = false;
static jint VmAttach(JavaVM*, JNIEnv** env, void*)
{
    jniAttached = true;
    ++jniAttaches;
    *env = &fakeEnv;
    return JNI_OK;
}
static jint VmDetach(JavaVM*)
{
    if (!jniAttached) Log("FAKE ERROR a thread that is not attached detaches");
    jniAttached = false;
    ++jniDetaches;
    return JNI_OK;
}
static jint VmGetEnv(JavaVM*, void** env, jint)
{
    *env = jniAttached ? &fakeEnv : nullptr;
    return jniAttached ? JNI_OK : JNI_EDETACHED;
}
static const JNIInvokeInterface vmFunctions = {nullptr, nullptr, nullptr, nullptr, VmAttach, VmDetach, VmGetEnv, nullptr};
static JavaVM fakeVm = {&vmFunctions};

extern "C"
{
ANativeWindow* ANativeWindow_fromSurface(JNIEnv* env, jobject object)
{
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (!jniAttached || env != &fakeEnv || object != kSurfaceObject || !surface.exists)
    {
        Log("FAKE ERROR ANativeWindow_fromSurface without an attached thread or a surface");
        return nullptr;
    }
    ++surface.windowRefs;
    return kSurfaceWindow;
}
void ANativeWindow_release(ANativeWindow* window)
{
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (window != kSurfaceWindow || --surface.windowRefs < 0)
    {
        ++surface.afterFree;
        Log("FAKE ERROR a window released that was not taken");
    }
}
}

// --- OpenXR ---------------------------------------------------------------------------------------------------------

static std::deque<XrSessionState> sessionStates;
static int viewsLocated, spacesLocated, jointsLocated;
static XrPosef realEyes[2];
static const char* const kExtensions[] = {XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME, XR_EXT_HAND_TRACKING_EXTENSION_NAME,
                                          XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME,
                                          XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME};
static bool timespecEnabled = false;
static bool surfaceKhrEnabled = false, surfaceFbEnabled = false, metricsEnabled = false, metricsOn = false;
static std::map<XrPath, std::string> pathNames;
static XrResult CreateSurfaceSwapchain(XrSession, const XrSwapchainCreateInfo* info, XrSwapchain* chain, jobject* object)
{
    const auto* fb = (const XrAndroidSurfaceSwapchainCreateInfoFB*)info->next;
    const bool valid = surfaceKhrEnabled && surfaceFbEnabled && info->format == 0 && info->sampleCount == 0 &&
                       info->faceCount == 0 && info->arraySize == 0 && info->mipCount == 0 && info->width > 0 &&
                       info->height > 0 && fb != nullptr && fb->type == XR_TYPE_ANDROID_SURFACE_SWAPCHAIN_CREATE_INFO_FB &&
                       fb->createFlags == (XR_ANDROID_SURFACE_SWAPCHAIN_SYNCHRONOUS_BIT_FB |
                                           XR_ANDROID_SURFACE_SWAPCHAIN_USE_TIMESTAMPS_BIT_FB);
    if (!valid || !jniAttached)
    {
        Log("FAKE ERROR xrCreateSwapchainAndroidSurfaceKHR: %s", valid ? "the thread is not attached" : "invalid");
        return XR_ERROR_VALIDATION_FAILURE;
    }
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (surface.exists) Log("FAKE ERROR a second surface swapchain");
    surface.exists = true;
    surface.width = info->width;
    surface.height = info->height;
    ++surface.made;
    Log("FAKE surface swapchain %ux%u made", info->width, info->height);
    *chain = kSurfaceSwapchain;
    *object = kSurfaceObject;
    return XR_SUCCESS;
}
static bool IsSurface(XrSwapchain chain)
{
    if (chain != kSurfaceSwapchain) return false;
    std::lock_guard<std::mutex> lock(surface.mutex);
    ++surface.wrongCalls;
    Log("FAKE ERROR a call other than xrDestroySwapchain on the surface swapchain");
    return true;
}
static const char* const kMetrics[] = {"/perfmetrics_meta/app/motion_to_photon_latency", "/perfmetrics_meta/compositor/dropped_frame_count"};
static XrResult EnumerateMetrics(XrInstance, uint32_t capacity, uint32_t* count, XrPath* paths)
{
    *count = 2;
    for (uint32_t i = 0; i < capacity && i < 2; ++i)
    {
        paths[i] = std::hash<std::string>{}(kMetrics[i]) | 1;
        pathNames[paths[i]] = kMetrics[i];
    }
    return XR_SUCCESS;
}
static XrResult SetMetrics(XrSession, const XrPerformanceMetricsStateMETA* state)
{
    metricsOn = state->enabled == XR_TRUE;
    Log("FAKE metrics %s", metricsOn ? "on" : "off");
    return XR_SUCCESS;
}
static XrResult QueryMetric(XrSession, XrPath path, XrPerformanceMetricsCounterMETA* counter)
{
    counter->counterFlags = 0;
    if (!metricsOn) return XR_SUCCESS;
    if (pathNames[path] == kMetrics[0])
    {
        counter->counterFlags = XR_PERFORMANCE_METRICS_COUNTER_ANY_VALUE_VALID_BIT_META | XR_PERFORMANCE_METRICS_COUNTER_FLOAT_VALUE_VALID_BIT_META;
        counter->counterUnit = XR_PERFORMANCE_METRICS_COUNTER_UNIT_MILLISECONDS_META;
        counter->floatValue = 1.5f;
    }
    else
    {
        counter->counterFlags = XR_PERFORMANCE_METRICS_COUNTER_ANY_VALUE_VALID_BIT_META | XR_PERFORMANCE_METRICS_COUNTER_UINT_VALUE_VALID_BIT_META;
        counter->uintValue = 3;
    }
    return XR_SUCCESS;
}
static bool perfEnabled = false, threadEnabled = false;
static bool colourEnabled = false;
static long sessionBegins = 0;
static std::vector<XrColorSpaceFB> ColourSpaces()
{
    std::vector<XrColorSpaceFB> spaces = {XR_COLOR_SPACE_REC2020_FB, XR_COLOR_SPACE_RIFT_CV1_FB, XR_COLOR_SPACE_QUEST_FB, XR_COLOR_SPACE_P3_FB};
    if (options.colour_709) spaces.push_back(XR_COLOR_SPACE_REC709_FB);
    return spaces;
}
static XrResult ListColourSpaces(XrSession session, uint32_t capacity, uint32_t* count, XrColorSpaceFB* spaces)
{
    if (session == XR_NULL_HANDLE) return XR_ERROR_HANDLE_INVALID;
    if (options.colour_list_fails) return XR_ERROR_RUNTIME_FAILURE;
    const std::vector<XrColorSpaceFB> known = ColourSpaces();
    *count = (uint32_t)known.size();
    if (capacity == 0) return XR_SUCCESS;
    if (capacity < known.size()) return XR_ERROR_SIZE_INSUFFICIENT;
    std::copy(known.begin(), known.end(), spaces);
    return XR_SUCCESS;
}
static XrResult SetColourSpace(XrSession session, const XrColorSpaceFB space)
{
    Log("FAKE colour space %d asked for: session %s, begun %ld times, %ld refreshes", (int)space,
        session == XR_NULL_HANDLE ? "missing" : "there", sessionBegins, refresh);
    if (session == XR_NULL_HANDLE) return XR_ERROR_HANDLE_INVALID;
    if (options.colour_result != 0) return (XrResult)options.colour_result;
    const std::vector<XrColorSpaceFB> known = ColourSpaces();
    return std::find(known.begin(), known.end(), space) != known.end() ? XR_SUCCESS : XR_ERROR_COLOR_SPACE_UNSUPPORTED_FB;
}
static int perfNoticesSent = 0;
static std::atomic<int> nextThreadNumber{1000};
extern "C" pid_t gettid(void)
{
    static thread_local const int number = nextThreadNumber++;
    return number;
}
static XrResult SetPerformanceLevel(XrSession, XrPerfSettingsDomainEXT domain, XrPerfSettingsLevelEXT level)
{
    Log("FAKE performance level %s %d", domain == XR_PERF_SETTINGS_DOMAIN_CPU_EXT ? "cpu" : "gpu", (int)level);
    return XR_SUCCESS;
}
static XrResult SetApplicationThread(XrSession, XrAndroidThreadTypeKHR type, uint32_t thread)
{
    Log("FAKE thread type %d, thread %u", (int)type, thread);
    return XR_SUCCESS;
}

static long recenterFrom = 0; // the first refresh in the new space
static bool recenterSent = false;
static lab::Pose RecenterOrigin()
{
    const double half = (double)options.recenter_deg * M_PI / 360, metres = 0.001 * (double)options.recenter_mm;
    return {{metres, 0, metres}, {0, std::sin(half), 0, std::cos(half)}};
}

// On its stand, not quite still, and neither level nor in the middle of the room.
// Where the headset really is in refresh r, as 6DOF tracking sees it.
static void PhysicalHead(long r, lab::Pose* head)
{
    const double t = (double)r * 0.011;
    double yaw = 25 + 0.2 * std::sin(t), x = 0.3 + 0.001 * std::sin(1.3 * t), z = 0.2;
    if (options.worn)
    {
        yaw += 40 * std::sin(t);
        x += 0.3 * std::sin(0.7 * t);
    }
    if (options.move_at != 0 && r >= options.move_at) x += 0.001 * options.move_by;
    if (options.move2_at != 0 && r >= options.move2_at) x += 0.001 * options.move_by;
    if (options.move3_at != 0 && r >= options.move3_at) x += 0.001 * options.move_by;
    if (options.turn_at != 0 && r >= options.turn_at) yaw += options.turn_by;
    x += 1e-6 * (double)(options.creep * std::max(0L, r - options.creep_at));
    if (options.lift_at != 0 && r >= options.lift_at)
    {
        double part = std::min(1.0, (double)(r - options.lift_at) / 180);
        part = part * part * (3 - 2 * part);
        x += part * (0.5 + 0.01 * std::sin(3.1 * t));
        yaw += part * (70 + 2 * std::sin(2.3 * t));
    }
    if (options.shift_at != 0 && r >= options.shift_at) yaw += 5, z += 0.03;
    for (long k = 0; options.jump_at != 0 && k < options.jump_count; ++k)
    {
        const long start = options.jump_at + k * options.jump_every;
        if (r >= start)
        {
            const double part = std::min(1.0, (double)(r - start + 1) / (double)options.jump_frames);
            x += part * 0.001 * (double)options.jump_by;
            yaw += part * 0.15;
        }
    }
    if (options.settle_at != 0 && r >= options.settle_at)
    {
        const double refreshes = std::max(1.0, (double)options.settle_ms * (double)options.hz / 1000);
        x += 0.001 * (double)options.settle_mm * std::min(1.0, (double)(r - options.settle_at) / refreshes);
    }
    double height = 1.1 + 0.0005 * std::cos(t);
    if (options.pickup_at != 0 && r >= options.pickup_at)
    {
        const double refreshes = std::max(1.0, (double)options.pickup_ms * (double)options.hz / 1000);
        double part = std::min(1.0, (double)(r - options.pickup_at) / refreshes);
        part = part * part * (3 - 2 * part);
        height += part * 0.001 * (double)options.pickup_mm;
        yaw += part * (double)options.pickup_deg;
        x += part * 0.005 * std::sin(6 * t); // held in the hands
        yaw += part * 2 * std::sin(5 * t);
    }
    const double y = yaw * M_PI / 360, p = -10 * M_PI / 360;
    head->q = lab::Multiply({0, std::sin(y), 0, std::cos(y)}, {std::sin(p), 0, 0, std::cos(p)});
    head->p = {x, height, z};
}

static void RealHead(lab::Pose* head)
{
    PhysicalHead(refresh, head);
    const long back = options.three_dof_at + options.three_dof_for; // the first refresh with 6DOF again
    if (options.three_dof_at != 0 && options.three_dof_hold == 2 && refresh >= back)
    {
        lab::Pose held, then;
        PhysicalHead(options.three_dof_at - 1, &held);
        PhysicalHead(back, &then);
        head->p = {held.p.x + head->p.x - then.p.x, held.p.y + head->p.y - then.p.y, held.p.z + head->p.z - then.p.z};
    }
    if (options.three_dof_at != 0 && refresh >= options.three_dof_at && refresh < back)
    {
        if (options.three_dof_hold)
        {
            lab::Pose held;
            PhysicalHead(options.three_dof_at - 1, &held);
            head->p = held.p;
        }
        else
        {
            head->p.x += 0.15 * std::min(1.0, (double)(refresh - options.three_dof_at) / 200);
        }
    }
    if (recenterFrom != 0 && refresh >= recenterFrom)
    {
        *head = lab::Compose(lab::Inverse(RecenterOrigin()), *head);
    }
}

static XrPosef ToXr(const lab::Pose& pose)
{
    XrPosef out;
    lab::ToFloats(pose, &out.position.x, &out.orientation.x);
    return out;
}

static XrResult ConvertTime(XrInstance, const struct timespec* time, XrTime* xrTime)
{
    *xrTime = (int64_t)time->tv_sec * 1000000000 + time->tv_nsec + kXrMinusMonotonic +
              (options.offset_jump_at != 0 && refresh >= options.offset_jump_at ? 5000000 : 0);
    return XR_SUCCESS;
}
// Now in XrTime, as ConvertTime gives it.
static int64_t XrNow()
{
    timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    XrTime xrTime;
    ConvertTime(XR_NULL_HANDLE, &now, &xrTime);
    return xrTime;
}
static float displayRate = 72, requestedRate = 72;
static long rateChangeAt = 0;
static int64_t rateChangeNs = 0;
static XrResult ListRates(XrSession, uint32_t capacity, uint32_t* count, float* rates)
{
    *count = 3;
    for (uint32_t i = 0; i < capacity && i < 3; ++i) rates[i] = i == 0 ? 72.0f : i == 1 ? 90.0f : 120.0f;
    return XR_SUCCESS;
}
static XrResult GetRate(XrSession, float* rate) { *rate = displayRate; return XR_SUCCESS; }
static XrResult RequestRate(XrSession, float rate)
{
    Log("FAKE the app asks for %.0f Hz, the display has %.0f Hz", rate, displayRate);
    requestedRate = rate;
    rateChangeAt = refresh + 3;
    rateChangeNs = SteadyNs() + options.rate_after_ms * 1000000;
    return XR_SUCCESS;
}
static XrResult CreateHandTracker(XrSession, const XrHandTrackerCreateInfoEXT*, XrHandTrackerEXT* tracker) { *tracker = (XrHandTrackerEXT)1; return XR_SUCCESS; }
static XrResult DestroyHandTracker(XrHandTrackerEXT) { return XR_SUCCESS; }
static XrResult LocateHandJoints(XrHandTrackerEXT, const XrHandJointsLocateInfoEXT*, XrHandJointLocationsEXT* locations)
{
    jointsLocated += OffFrameThread() ? 0 : 1;
    locations->isActive = options.hands ? XR_TRUE : XR_FALSE;
    for (uint32_t i = 0; options.hands && i < locations->jointCount; ++i)
    {
        XrHandJointLocationEXT& joint = locations->jointLocations[i];
        joint.locationFlags = 15;
        joint.pose = {{0, 0, 0, 1}, {0.1f + 0.01f * (float)i, 0.9f, -0.3f}};
        joint.radius = 0.01f;
    }
    return XR_SUCCESS;
}

extern "C"
{
XrResult xrGetInstanceProcAddr(XrInstance, const char* name, PFN_xrVoidFunction* function)
{
    const std::string wanted = name;
    *function = nullptr;
    if (wanted == "xrConvertTimespecTimeToTimeKHR" && timespecEnabled) *function = (PFN_xrVoidFunction)ConvertTime;
    if (wanted == "xrEnumerateDisplayRefreshRatesFB") *function = (PFN_xrVoidFunction)ListRates;
    if (wanted == "xrGetDisplayRefreshRateFB") *function = (PFN_xrVoidFunction)GetRate;
    if (wanted == "xrRequestDisplayRefreshRateFB") *function = (PFN_xrVoidFunction)RequestRate;
    if (wanted == "xrCreateHandTrackerEXT") *function = (PFN_xrVoidFunction)CreateHandTracker;
    if (wanted == "xrDestroyHandTrackerEXT") *function = (PFN_xrVoidFunction)DestroyHandTracker;
    if (wanted == "xrLocateHandJointsEXT") *function = (PFN_xrVoidFunction)LocateHandJoints;
    if (wanted == "xrPerfSettingsSetPerformanceLevelEXT" && perfEnabled) *function = (PFN_xrVoidFunction)SetPerformanceLevel;
    if (wanted == "xrSetAndroidApplicationThreadKHR" && threadEnabled) *function = (PFN_xrVoidFunction)SetApplicationThread;
    if (wanted == "xrCreateSwapchainAndroidSurfaceKHR" && surfaceKhrEnabled) *function = (PFN_xrVoidFunction)CreateSurfaceSwapchain;
    if (wanted == "xrEnumeratePerformanceMetricsCounterPathsMETA" && metricsEnabled) *function = (PFN_xrVoidFunction)EnumerateMetrics;
    if (wanted == "xrSetPerformanceMetricsStateMETA" && metricsEnabled) *function = (PFN_xrVoidFunction)SetMetrics;
    if (wanted == "xrQueryPerformanceMetricsCounterMETA" && metricsEnabled) *function = (PFN_xrVoidFunction)QueryMetric;
    if (wanted == "xrEnumerateColorSpacesFB" && colourEnabled && options.colour_ext != 3) *function = (PFN_xrVoidFunction)ListColourSpaces;
    if (wanted == "xrSetColorSpaceFB" && colourEnabled && options.colour_ext != 2) *function = (PFN_xrVoidFunction)SetColourSpace;
    return *function != nullptr ? XR_SUCCESS : XR_ERROR_FUNCTION_UNSUPPORTED;
}
XrResult xrEnumerateInstanceExtensionProperties(const char*, uint32_t capacity, uint32_t* count, XrExtensionProperties* properties)
{
    std::vector<const char*> names(kExtensions, kExtensions + (options.rates ? 4 : options.timespec ? 3 : 2));
    if (options.perf_ext) names.push_back(XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME);
    if (options.thread_ext) names.push_back(XR_KHR_ANDROID_THREAD_SETTINGS_EXTENSION_NAME);
    if (options.surface_ext != 0) names.push_back(XR_KHR_ANDROID_SURFACE_SWAPCHAIN_EXTENSION_NAME);
    if (options.surface_ext == 1) names.push_back(XR_FB_ANDROID_SURFACE_SWAPCHAIN_CREATE_EXTENSION_NAME);
    if (options.meta_metrics) names.push_back(XR_META_PERFORMANCE_METRICS_EXTENSION_NAME);
    if (options.colour_ext) names.push_back(XR_FB_COLOR_SPACE_EXTENSION_NAME);
    *count = (uint32_t)names.size();
    for (uint32_t i = 0; i < capacity && i < *count; ++i)
    {
        strcpy(properties[i].extensionName, names[i]);
    }
    return XR_SUCCESS;
}
XrResult xrCreateInstance(const XrInstanceCreateInfo* info, XrInstance* instance)
{
    std::string asked;
    for (uint32_t i = 0; i < info->enabledExtensionCount; ++i) asked += std::string(" ") + info->enabledExtensionNames[i];
    Log("FAKE extensions asked for:%s", asked.c_str());
    for (uint32_t i = 0; i < info->enabledExtensionCount; ++i)
    {
        timespecEnabled |= strcmp(info->enabledExtensionNames[i], kExtensions[2]) == 0;
        perfEnabled |= strcmp(info->enabledExtensionNames[i], XR_EXT_PERFORMANCE_SETTINGS_EXTENSION_NAME) == 0;
        threadEnabled |= strcmp(info->enabledExtensionNames[i], XR_KHR_ANDROID_THREAD_SETTINGS_EXTENSION_NAME) == 0;
        surfaceKhrEnabled |= strcmp(info->enabledExtensionNames[i], XR_KHR_ANDROID_SURFACE_SWAPCHAIN_EXTENSION_NAME) == 0;
        surfaceFbEnabled |= strcmp(info->enabledExtensionNames[i], XR_FB_ANDROID_SURFACE_SWAPCHAIN_CREATE_EXTENSION_NAME) == 0;
        metricsEnabled |= strcmp(info->enabledExtensionNames[i], XR_META_PERFORMANCE_METRICS_EXTENSION_NAME) == 0;
        colourEnabled |= strcmp(info->enabledExtensionNames[i], XR_FB_COLOR_SPACE_EXTENSION_NAME) == 0;
    }
    surfaceAsked = surfaceKhrEnabled;
    if (colourEnabled) Log("FAKE colour space extension enabled");
    if (surfaceKhrEnabled || surfaceFbEnabled)
    {
        Log("FAKE surface extensions enabled: khr=%d fb=%d", surfaceKhrEnabled, surfaceFbEnabled);
    }
    Log("FAKE performance settings %s, thread settings %s", perfEnabled ? "enabled" : "not enabled",
        threadEnabled ? "enabled" : "not enabled");
    *instance = (XrInstance)1;
    return XR_SUCCESS;
}
XrResult xrDestroyInstance(XrInstance)
{
    GpuSummary();
    SurfaceSummary();
    Log("FAKE latency reports: %ld with_total=%ld", latencyReports, latencyReportsWithTotal);
    Log("FAKE xrDestroyInstance");
    FlushFiles();
    return XR_SUCCESS;
}
XrResult xrGetSystem(XrInstance, const XrSystemGetInfo*, XrSystemId* system) { *system = 1; return XR_SUCCESS; }
XrResult xrGetSystemProperties(XrInstance, XrSystemId, XrSystemProperties* properties)
{
    strcpy(properties->systemName, "fake headset");
    for (auto* next = (XrBaseOutStructure*)properties->next; next != nullptr; next = next->next)
    {
        if (next->type == XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT)
        {
            ((XrSystemHandTrackingPropertiesEXT*)next)->supportsHandTracking = XR_TRUE;
        }
        if (next->type == XR_TYPE_SYSTEM_COLOR_SPACE_PROPERTIES_FB)
        {
            if (!colourEnabled) return XR_ERROR_VALIDATION_FAILURE;
            if (options.colour_own >= 0) ((XrSystemColorSpacePropertiesFB*)next)->colorSpace = (XrColorSpaceFB)options.colour_own;
        }
    }
    return XR_SUCCESS;
}
XrResult xrEnumerateViewConfigurationViews(XrInstance, XrSystemId, XrViewConfigurationType, uint32_t capacity, uint32_t* count, XrViewConfigurationView* views)
{
    *count = 2;
    for (uint32_t i = 0; i < capacity && i < 2; ++i)
    {
        views[i].recommendedImageRectWidth = 1680, views[i].maxImageRectWidth = 4128;
        views[i].recommendedImageRectHeight = 1760, views[i].maxImageRectHeight = 4416;
    }
    return XR_SUCCESS;
}
XrResult xrCreateSession(XrInstance, const XrSessionCreateInfo*, XrSession* session)
{
    *session = (XrSession)1;
    if (options.session) sessionStates.push_back(XR_SESSION_STATE_READY);
    if (options.audio)
    {
        sessionStates.push_back(XR_SESSION_STATE_SYNCHRONIZED);
        sessionStates.push_back(XR_SESSION_STATE_VISIBLE);
        sessionStates.push_back(XR_SESSION_STATE_FOCUSED);
    }
    return XR_SUCCESS;
}
XrResult xrDestroySession(XrSession) { return XR_SUCCESS; }
XrResult xrBeginSession(XrSession, const XrSessionBeginInfo*) { ++sessionBegins; return XR_SUCCESS; }
XrResult xrEndSession(XrSession) { return XR_SUCCESS; }
XrResult xrCreateReferenceSpace(XrSession, const XrReferenceSpaceCreateInfo* info, XrSpace* space) { *space = (XrSpace)(uintptr_t)(info->referenceSpaceType + 10); return XR_SUCCESS; }
XrResult xrDestroySpace(XrSpace) { return XR_SUCCESS; }
XrResult xrGetReferenceSpaceBoundsRect(XrSession, XrReferenceSpaceType, XrExtent2Df*) { return XR_SPACE_BOUNDS_UNAVAILABLE; }
XrResult xrStringToPath(XrInstance, const char* text, XrPath* path) { *path = std::hash<std::string>{}(text) | 1; return XR_SUCCESS; }
XrResult xrPathToString(XrInstance, XrPath path, uint32_t capacity, uint32_t* count, char* text)
{
    const auto found = pathNames.find(path); // only the metrics' paths are known
    if (found == pathNames.end() || capacity <= found->second.size()) { *count = 0; return XR_ERROR_PATH_INVALID; }
    strcpy(text, found->second.c_str());
    *count = (uint32_t)found->second.size() + 1;
    return XR_SUCCESS;
}
XrResult xrCreateActionSet(XrInstance, const XrActionSetCreateInfo*, XrActionSet* set) { *set = (XrActionSet)1; return XR_SUCCESS; }
XrResult xrCreateAction(XrActionSet, const XrActionCreateInfo*, XrAction* action) { *action = (XrAction)1; return XR_SUCCESS; }
XrResult xrCreateActionSpace(XrSession, const XrActionSpaceCreateInfo*, XrSpace* space) { *space = (XrSpace)2; return XR_SUCCESS; }
XrResult xrSuggestInteractionProfileBindings(XrInstance, const XrInteractionProfileSuggestedBinding*) { return XR_SUCCESS; }
XrResult xrAttachSessionActionSets(XrSession, const XrSessionActionSetsAttachInfo*) { return XR_SUCCESS; }
XrResult xrSyncActions(XrSession, const XrActionsSyncInfo*) { return XR_SUCCESS; }
XrResult xrGetCurrentInteractionProfile(XrSession, XrPath, XrInteractionProfileState* state) { state->interactionProfile = 0; return XR_SUCCESS; }
XrResult xrApplyHapticFeedback(XrSession, const XrHapticActionInfo*, const XrHapticBaseHeader*) { return XR_SUCCESS; }
XrResult xrStopHapticFeedback(XrSession, const XrHapticActionInfo*) { return XR_SUCCESS; }
XrResult xrGetActionStatePose(XrSession, const XrActionStateGetInfo*, XrActionStatePose* state) { state->isActive = options.hands; return XR_SUCCESS; }
XrResult xrGetActionStateFloat(XrSession, const XrActionStateGetInfo*, XrActionStateFloat* state) { state->isActive = options.hands; state->currentState = 1; return XR_SUCCESS; }
XrResult xrGetActionStateBoolean(XrSession, const XrActionStateGetInfo*, XrActionStateBoolean* state) { state->isActive = options.hands; state->currentState = XR_TRUE; return XR_SUCCESS; }
XrResult xrGetActionStateVector2f(XrSession, const XrActionStateGetInfo*, XrActionStateVector2f* state) { state->isActive = options.hands; state->currentState = {1, 1}; return XR_SUCCESS; }
XrResult xrCreateSwapchain(XrSession, const XrSwapchainCreateInfo*, XrSwapchain* chain) { *chain = (XrSwapchain)1; return XR_SUCCESS; }
XrResult xrDestroySwapchain(XrSwapchain chain)
{
    if (chain != kSurfaceSwapchain) return XR_SUCCESS;
    std::lock_guard<std::mutex> lock(surface.mutex);
    if (surface.producer != 0)
    {
        ++surface.afterFree;
        Log("FAKE ERROR the surface swapchain is destroyed while codec %ld writes into it", surface.producer);
    }
    if (surface.windowRefs != 0) Log("FAKE surface swapchain destroyed with %ld window references", surface.windowRefs);
    surface.exists = false;
    surface.queue.clear();
    surface.holding = false;
    surface.compositions.clear();
    Log("FAKE surface swapchain destroyed");
    return XR_SUCCESS;
}
XrResult xrEnumerateSwapchainImages(XrSwapchain chain, uint32_t, uint32_t* count, XrSwapchainImageBaseHeader*) { if (IsSurface(chain)) return XR_ERROR_VALIDATION_FAILURE; *count = 3; return XR_SUCCESS; }
XrResult xrAcquireSwapchainImage(XrSwapchain chain, const XrSwapchainImageAcquireInfo*, uint32_t* index) { if (IsSurface(chain)) return XR_ERROR_VALIDATION_FAILURE; *index = 0; return XR_SUCCESS; }
XrResult xrWaitSwapchainImage(XrSwapchain chain, const XrSwapchainImageWaitInfo*) { return IsSurface(chain) ? XR_ERROR_VALIDATION_FAILURE : XR_SUCCESS; }
XrResult xrReleaseSwapchainImage(XrSwapchain chain, const XrSwapchainImageReleaseInfo*) { return IsSurface(chain) ? XR_ERROR_VALIDATION_FAILURE : XR_SUCCESS; }

XrResult xrPollEvent(XrInstance, XrEventDataBuffer* event)
{
    // Two notices: the GPU gets warm, and later the CPU cannot keep up with the rendering.
    if (perfEnabled && options.perf_notice_at != 0 && perfNoticesSent < 2 &&
        refresh >= options.perf_notice_at + 10 * perfNoticesSent)
    {
        const bool first = perfNoticesSent++ == 0;
        auto* notice = (XrEventDataPerfSettingsEXT*)event;
        *notice = {XR_TYPE_EVENT_DATA_PERF_SETTINGS_EXT};
        notice->domain = first ? XR_PERF_SETTINGS_DOMAIN_GPU_EXT : XR_PERF_SETTINGS_DOMAIN_CPU_EXT;
        notice->subDomain = first ? XR_PERF_SETTINGS_SUB_DOMAIN_THERMAL_EXT : XR_PERF_SETTINGS_SUB_DOMAIN_RENDERING_EXT;
        notice->fromLevel = first ? XR_PERF_SETTINGS_NOTIF_LEVEL_NORMAL_EXT : XR_PERF_SETTINGS_NOTIF_LEVEL_WARNING_EXT;
        notice->toLevel = first ? XR_PERF_SETTINGS_NOTIF_LEVEL_WARNING_EXT : XR_PERF_SETTINGS_NOTIF_LEVEL_IMPAIRED_EXT;
        return XR_SUCCESS;
    }
    if (options.recenter_at != 0 && recenterFrom == 0 && refresh + 1 >= options.recenter_at)
    {
        recenterFrom = refresh + 2;
    }
    if (options.recenter_event && recenterFrom != 0 && !recenterSent)
    {
        recenterSent = true;
        auto* change = (XrEventDataReferenceSpaceChangePending*)event;
        *change = {XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING};
        change->referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
        change->changeTime = DisplayTime() + 2 * periodNs;
        change->poseValid = options.recenter_pose ? XR_TRUE : XR_FALSE;
        change->poseInPreviousSpace = ToXr(RecenterOrigin());
        return XR_SUCCESS;
    }
    if (sessionStates.empty())
    {
        return XR_EVENT_UNAVAILABLE;
    }
    auto* changed = (XrEventDataSessionStateChanged*)event;
    *changed = {XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED};
    changed->state = sessionStates.front();
    sessionStates.pop_front();
    return XR_SUCCESS;
}

XrResult xrWaitFrame(XrSession, const XrFrameWaitInfo*, XrFrameState* state)
{
    if (frameThread == std::thread::id{})
    {
        frameThread = std::this_thread::get_id();
        Log("FAKE the frame loop is thread %d", gettid());
    }
    {
        std::lock_guard<std::mutex> lock(surface.mutex);
        SurfaceCompose(ClientNs());
    }
    const long late = options.real_time ? std::min<long>(options.mac_late_us, basePeriodNs / 1000) : 0;
    if (late > 0) usleep(late);
    MacFrame();
    std::unique_lock<std::mutex> frameStateLock(frameStateMutex);
    ++refresh;
    frameStateLock.unlock();
    if (options.real_time) usleep(basePeriodNs / 1000 - late);
    if (refresh % 400 == 0) usleep(40000); // this headset is fast: let the thread that writes the records keep up
    if (refresh == options.refreshes) commands.push_back(APP_CMD_DESTROY);
    if (refresh == options.drop_at || refresh == options.drop2_at) CloseConnections();
    if (refresh == options.stop_at) sessionStates.push_back(XR_SESSION_STATE_STOPPING);
    if (refresh == options.focus_at)
    {
        for (const XrSessionState state : {XR_SESSION_STATE_SYNCHRONIZED, XR_SESSION_STATE_VISIBLE, XR_SESSION_STATE_FOCUSED,
                                           XR_SESSION_STATE_VISIBLE, XR_SESSION_STATE_FOCUSED})
            sessionStates.push_back(state);
    }
    if (refresh == options.wake_at)
    {
        for (const XrSessionState state : {XR_SESSION_STATE_STOPPING, XR_SESSION_STATE_IDLE, XR_SESSION_STATE_READY})
            sessionStates.push_back(state);
    }
    if (refresh == options.pause_at) commands.push_back(APP_CMD_PAUSE);
    if (refresh == options.off_at)
    {
        Log("FAKE the headset is taken off at %ld ms", fake_audio::NowMs());
        sessionStates.push_back(XR_SESSION_STATE_VISIBLE);
        sessionStates.push_back(XR_SESSION_STATE_SYNCHRONIZED);
    }
    if (refresh == options.on_at)
    {
        sessionStates.push_back(XR_SESSION_STATE_VISIBLE);
        sessionStates.push_back(XR_SESSION_STATE_FOCUSED);
    }
    if (refresh == options.boot_jump_at) bootJumpNs += options.boot_jump_s * 1000000000;
    if (IsSilent()) usleep(1000);
    if (options.rates)
    {
        if (options.rate_after_ms == 0 ? refresh == rateChangeAt : rateChangeNs != 0 && SteadyNs() >= rateChangeNs)
        {
            displayRate = requestedRate;
            rateChangeNs = 0;
        }
        periodNs = (int64_t)std::llround(1e9 / displayRate);
    }
    displayTime += periodNs;
    if (options.boot_follows) bootJumpNs += periodNs;
    if (options.xr_lead_us != 0)
    {
        displayTime = (options.xr_is_steady ? ClientNs() : XrNow()) + options.xr_lead_us * 1000;
    }
    state->predictedDisplayTime = DisplayTime();
    state->predictedDisplayPeriod = periodNs;
    if (options.period_jitter_ns > 0)
    {
        static uint32_t jitterState = 0x9e3779b9u; // xorshift32: the same values in every run
        jitterState ^= jitterState << 13;
        jitterState ^= jitterState >> 17;
        jitterState ^= jitterState << 5;
        state->predictedDisplayPeriod +=
            (int64_t)(jitterState % (uint32_t)(2 * options.period_jitter_ns + 1)) - options.period_jitter_ns;
    }
    state->shouldRender = IsDrawn(refresh) ? XR_TRUE : XR_FALSE;
    viewsLocated = spacesLocated = jointsLocated = 0;
    if (options.xr_lead_us != 0)
    {
        // The client's wake-up comes a little after this.
        fprintf(waitFile, "%" PRId64 ",%" PRId64 "\n", (int64_t)state->predictedDisplayTime, XrNow());
    }
    return XR_SUCCESS;
}
XrResult xrBeginFrame(XrSession, const XrFrameBeginInfo*) { return XR_SUCCESS; }

static bool IsUntracked();
static bool IsThreeDof()
{
    return options.three_dof_at != 0 && refresh >= options.three_dof_at &&
           refresh < options.three_dof_at + options.three_dof_for;
}
static uint32_t ViewStateFlags()
{
    if (options.orientation_lost_at != 0 && refresh >= options.orientation_lost_at &&
        refresh < options.orientation_lost_at + options.orientation_lost_for)
        return 1;
    if (refresh >= options.flap_at && refresh < options.flap_at + options.flap_for && refresh % 2 == 1) return 7;
    return refresh == options.invalid_at || IsThreeDof() ? 5 : IsUntracked() ? 7 : 15;
}
static bool IsUntracked()
{
    return options.untracked_at != 0 && refresh >= options.untracked_at &&
           refresh < options.untracked_at + options.untracked_for;
}

XrResult xrLocateViews(XrSession, const XrViewLocateInfo* info, XrViewState* state, uint32_t, uint32_t* count, XrView* views)
{
    if (OffFrameThread())
    {
        // A sample between refreshes: the headset where it is now, as the frame loop would see it in this refresh.
        Call call("locate", info->displayTime);
        ++offThreadLocates;
        std::lock_guard<std::mutex> lock(frameStateMutex);
        lab::Pose head;
        RealHead(&head);
        for (int eye = 0; eye < 2; ++eye)
        {
            views[eye].pose = ToXr(lab::Compose(head, {{eye == 0 ? -0.032 : 0.032, 0, 0}, {}}));
            views[eye].fov = {-0.9f, 0.8f, 0.8f, -0.9f};
        }
        state->viewStateFlags = ViewStateFlags();
        *count = 2;
        return XR_SUCCESS;
    }
    ++viewsLocated;
    Call call("locate", info->displayTime);
    if (info->displayTime != DisplayTime() || (uintptr_t)info->space != XR_REFERENCE_SPACE_TYPE_STAGE + 10)
    {
        Log("FAKE xrLocateViews for another time or space");
    }
    if (refresh == options.locate_fails_at)
    {
        return XR_ERROR_RUNTIME_FAILURE;
    }
    lab::Pose head;
    RealHead(&head);
    for (int eye = 0; eye < 2; ++eye)
    {
        realEyes[eye] = ToXr(lab::Compose(head, {{eye == 0 ? -0.032 : 0.032, 0, 0}, {}}));
        views[eye].pose = realEyes[eye];
        views[eye].fov = {-0.9f, 0.8f, 0.8f, -0.9f};
    }
    state->viewStateFlags = ViewStateFlags();
    *count = 2;
    return XR_SUCCESS;
}

XrResult xrLocateSpace(XrSpace space, XrSpace, XrTime time, XrSpaceLocation* location)
{
    const bool offThread = OffFrameThread();
    std::unique_lock<std::mutex> lock(frameStateMutex, std::defer_lock);
    if (offThread) lock.lock();
    spacesLocated += offThread ? 0 : 1;
    if (!offThread && time != DisplayTime())
    {
        Log("FAKE xrLocateSpace for another time");
    }
    const bool view = (uintptr_t)space == XR_REFERENCE_SPACE_TYPE_VIEW + 10;
    location->locationFlags = view || options.hands ? 15 : 0;
    location->pose = {{0, 0, 0, 1}, {9, 9, 9}};
    if (options.point_at != 0 && !view)
    {
        // The panel stands 1 m in front of the head, the button is 19 cm to the left and 15.5 cm down.
        lab::Pose head = {{0, 1.6, 0}, {}};
        if (options.point_at == 1)
        {
            RealHead(&head);
            head.q = lab::Normalize({0, head.q.y, 0, head.q.w});
        }
        location->pose = ToXr(lab::Compose(head, {{-0.19, -0.155, -0.5}, {}}));
    }
    if (auto* velocity = (XrSpaceVelocity*)location->next)
    {
        velocity->velocityFlags = 3;
        velocity->linearVelocity = {7, 7, 7};
        velocity->angularVelocity = {7, 7, 7};
    }
    return XR_SUCCESS;
}

XrResult xrEndFrame(XrSession, const XrFrameEndInfo* info)
{
    Call call("end", info->displayTime);
    {
        // MediaCodec says which pictures the consumer took, a little after it did.
        std::unique_lock<std::mutex> lock(surface.mutex);
        auto due = std::move(surface.renderedDue);
        surface.renderedDue.clear();
        const auto callback = surface.renderedCallback;
        AMediaCodec* const codec = surface.producerCodec;
        void* const context = surface.renderedContext;
        surface.rendered += callback != nullptr ? (long)due.size() : 0;
        lock.unlock();
        for (const auto& [us, ns] : due)
        {
            if (callback != nullptr) callback(codec, context, us, ns);
        }
    }
    if (refresh == options.end_error_at)
    {
        Log("FAKE xrEndFrame fails");
        return XR_ERROR_RUNTIME_FAILURE;
    }
    fprintf(endFile, "%ld,%" PRId64 ",%u,%d,%d,%d", refresh, (int64_t)info->displayTime, info->layerCount, viewsLocated,
            spacesLocated, jointsLocated);
    const auto put = [](const XrPosef& pose) {
        fprintf(endFile, ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g", pose.position.x, pose.position.y, pose.position.z,
                pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    };
    const XrPosef none = {};
    // The layer with the picture: the last one, or a quad per eye.
    const XrCompositionLayerProjection* projection = nullptr;
    const XrCompositionLayerQuad* quads[2] = {};
    for (uint32_t i = 0; i < info->layerCount; ++i)
    {
        if (info->layers[i]->type == XR_TYPE_COMPOSITION_LAYER_PROJECTION)
            projection = (const XrCompositionLayerProjection*)info->layers[i];
        if (info->layers[i]->type == XR_TYPE_COMPOSITION_LAYER_QUAD)
        {
            const auto* quad = (const XrCompositionLayerQuad*)info->layers[i];
            quads[quad->eyeVisibility == XR_EYE_VISIBILITY_RIGHT ? 1 : 0] = quad;
        }
    }
    for (int eye = 0; eye < 2; ++eye)
    {
        put(realEyes[eye]);
        put(projection != nullptr ? projection->views[eye].pose : quads[eye] != nullptr ? quads[eye]->pose : none);
    }
    fputc('\n', endFile);
    // The surface: each eye its half, as the stream has them side by side.
    const bool surfaceProjection = projection != nullptr && projection->views[0].subImage.swapchain == kSurfaceSwapchain;
    const bool surfaceQuads = quads[0] != nullptr && quads[0]->subImage.swapchain == kSurfaceSwapchain;
    if (surfaceProjection || surfaceQuads)
    {
        std::lock_guard<std::mutex> lock(surface.mutex);
        if ((surfaceProjection && options.surface_projection == 0) || (surfaceQuads && options.surface_quads == 0))
        {
            if (surface.refused++ == 0 || surfaceQuads) Log("FAKE xrEndFrame refuses a %s layer on the surface swapchain",
                                                           surfaceProjection ? "projection" : "quad");
            return XR_ERROR_VALIDATION_FAILURE;
        }
        // Each eye its half of the decoder's pictures, which are as large as the surface is declared.
        for (int eye = 0; eye < 2; ++eye)
        {
            const XrSwapchainSubImage& image =
                surfaceProjection ? projection->views[eye].subImage : quads[eye]->subImage;
            const int32_t half = (int32_t)surface.codecWidth / 2;
            if (image.swapchain != kSurfaceSwapchain || image.imageRect.offset.x != eye * half ||
                image.imageRect.offset.y != 0 || image.imageRect.extent.width != half ||
                image.imageRect.extent.height != (int32_t)surface.codecHeight)
            {
                ++surface.wrongSize;
                Log("FAKE ERROR eye %d is not its half of the pictures: %d,%d %dx%d of %ux%u", eye,
                    image.imageRect.offset.x, image.imageRect.offset.y, image.imageRect.extent.width,
                    image.imageRect.extent.height, surface.codecWidth, surface.codecHeight);
            }
        }
        ++(surfaceProjection ? surface.projectionLayers : surface.quadLayers);
        SurfaceComposition composition;
        composition.refresh = refresh;
        composition.displayNs = info->displayTime - (XrNow() - ClientNs());
        composition.orientation = surfaceProjection ? projection->views[0].pose.orientation : quads[0]->pose.orientation;
        XrVector3f eyes[2];
        for (int eye = 0; eye < 2; ++eye)
        {
            eyes[eye] = projection != nullptr ? projection->views[eye].pose.position : quads[eye]->pose.position;
            if (!surfaceProjection)
            {
                // A quad stands 10 m in front of its eye, its centre at the middle of the eye's field of view.
                const XrPosef& q = quads[eye]->pose;
                const double centre[3] = {-10 * (std::tan(-0.9) + std::tan(0.8)) / 2, -10 * (std::tan(0.8) + std::tan(-0.9)) / 2, 10};
                const lab::Pose at = lab::Compose({{q.position.x, q.position.y, q.position.z},
                                                   {q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w}},
                                                  {{centre[0], centre[1], centre[2]}, {}});
                eyes[eye] = {(float)at.p.x, (float)at.p.y, (float)at.p.z};
            }
        }
        composition.hasPosition = true;
        composition.position = {(eyes[0].x + eyes[1].x) / 2, (eyes[0].y + eyes[1].y) / 2, (eyes[0].z + eyes[1].z) / 2};
        surface.compositions.push_back(composition);
    }
    return XR_SUCCESS;
}
}

void android_main(struct android_app* app);

int main(int count, char** arguments)
{
    folder = arguments[1];
    std::map<std::string, long*> names = {
#define OPTION(name) {#name, &options.name}
        OPTION(refreshes), OPTION(worn), OPTION(move_at), OPTION(turn_at),
        OPTION(move2_at), OPTION(move3_at), OPTION(move_by), OPTION(turn_by), OPTION(creep), OPTION(lift_at), OPTION(shift_at), OPTION(untracked_at),
        OPTION(jump_at), OPTION(jump_by), OPTION(jump_frames), OPTION(jump_count), OPTION(jump_every), OPTION(pickup_at),
        OPTION(pickup_mm), OPTION(pickup_deg), OPTION(pickup_ms), OPTION(recenter_at), OPTION(recenter_pose), OPTION(recenter_mm), OPTION(recenter_deg), OPTION(recenter_event), OPTION(three_dof_at), OPTION(three_dof_for), OPTION(three_dof_hold), OPTION(settle_at), OPTION(settle_mm), OPTION(settle_ms), OPTION(orientation_lost_at), OPTION(orientation_lost_for), OPTION(flap_at), OPTION(flap_for), OPTION(creep_at),
        OPTION(locate_fails_at), OPTION(invalid_at), OPTION(untracked_for), OPTION(point_at),
        OPTION(drop_at), OPTION(drop2_at), OPTION(silent_at),
        OPTION(silent_until), OPTION(boot_follows), OPTION(rates), OPTION(rate_after_ms), OPTION(mac_from_ms), OPTION(real_time), OPTION(stop_at), OPTION(pause_at), OPTION(destroy_ms), OPTION(xr_is_steady),
        OPTION(boot_jump_at), OPTION(no_render_at), OPTION(no_pose_every), OPTION(no_id_every), OPTION(lose_every), OPTION(keyframe_every),
        OPTION(hold_at), OPTION(hands), OPTION(session), OPTION(resume), OPTION(timespec), OPTION(offset_jump_at), OPTION(boot_jump_s), OPTION(boot_jump_pass), OPTION(low_latency),
        OPTION(codec_error_at), OPTION(codec_stuck_at), OPTION(codec_stuck_takes), OPTION(strict_parameters), OPTION(first_input_after_us),
        OPTION(no_render_for), OPTION(codec_start_ms), OPTION(codec_limit), OPTION(cut_first_keyframe),
        OPTION(codec_stop_ms), OPTION(h264_from), OPTION(switch_codec_on_rebuild), OPTION(rebuild_mid_keyframe),
        OPTION(answer_keyframes), OPTION(start_mid_gop), OPTION(codec_start_fails), OPTION(mac_late_us), OPTION(mac_sample_phase_us), OPTION(hz), OPTION(period_jitter_ns),
        OPTION(xr_lead_us), OPTION(mac_reads_v1),
        OPTION(perf_ext), OPTION(thread_ext), OPTION(perf_notice_at), OPTION(buffers), OPTION(native_fence), OPTION(fence_fails), OPTION(image_fails),
        OPTION(surface_ext), OPTION(surface_projection), OPTION(surface_quads), OPTION(end_error_at), OPTION(resize_at), OPTION(surface_slots), OPTION(late_output_us), OPTION(id_ahead_us), OPTION(latch_lead_us),
        OPTION(meta_metrics),
        OPTION(audio), OPTION(audio_reverse), OPTION(audio_silent), OPTION(audio_ends_ms), OPTION(audio_bad_ms), OPTION(audio_lost_ms), OPTION(audio_lost_all), OPTION(audio_dead), OPTION(audio_stops_ms),
        OPTION(audio_open_fails), OPTION(audio_xruns), OPTION(off_at), OPTION(on_at),
        OPTION(colour_ext), OPTION(colour_709), OPTION(colour_result), OPTION(colour_list_fails), OPTION(colour_own), OPTION(yuv_ext), OPTION(yuv_matrix), OPTION(yuv_grey), OPTION(yuv_error), OPTION(focus_at), OPTION(wake_at)};
    for (int i = 2; i < count; ++i)
    {
        const std::string text = arguments[i];
        const size_t equals = text.find('=');
        *names.at(text.substr(0, equals)) = std::stol(text.substr(equals + 1));
    }
    basePeriodNs = periodNs = (int64_t)std::llround(1e9 / (double)options.hz);
    logFile = fopen((folder + "/log.txt").c_str(), "w");
    packetFile = fopen((folder + "/packets.csv").c_str(), "w");
    timingFile = fopen((folder + "/timing.csv").c_str(), "w");
    waitFile = fopen((folder + "/waits.csv").c_str(), "w");
    callFile = fopen((folder + "/calls.csv").c_str(), "w");
    endFile = fopen((folder + "/ends.csv").c_str(), "w");

    const std::string files = folder + "/files";
    ANativeActivity activity = {};
    activity.externalDataPath = files.c_str();
    activity.vm = &fakeVm;
    app.activity = &activity;
    if (options.resume) commands.push_back(APP_CMD_RESUME);
    android_main(&app);
    fake_audio::Summary();
    Log("FAKE android_main returned");
    FlushFiles();
    _exit(0);
}
