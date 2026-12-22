// SPDX-License-Identifier: MPL-2.0

#include "QuestAudioPlayer.h"

#include <android/log.h>

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <ctime>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>

#include "QuestAudioRetry.h"
#if OXRSYS_LAB
#include "LabPerf.h"
#endif

#define LOG_TAG "OXRSys-Android"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)

namespace oxr::quest_audio
{

namespace
{

constexpr int kReceivePollMs = 50; // how soon a lost stream is replaced when no sound comes
constexpr std::chrono::milliseconds kWatchEvery{500};
constexpr int kWatchesPerLog = 20;
constexpr std::chrono::milliseconds kFadeOut{20};
// An output that asks for no sound for so long, while so much comes from the Mac, is dead. The runtime takes a new
// connection for one that plays after a second of sound (kFramesBeforeMute).
constexpr std::chrono::milliseconds kLongestStandstill{750};
constexpr std::chrono::milliseconds kEarlyLoss{5000};
constexpr int64_t kStopTimeoutNs = 200'000'000;
constexpr int32_t kBurstsAtStart = 2;
constexpr int32_t kMostBursts = 6;

} // namespace

// ─── Any thread ──────────────────────────────────────────────────────────────

void AudioPlayer::Start(uint16_t port)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Change(port, audible_);
}

void AudioPlayer::Stop()
{
    std::lock_guard<std::mutex> lock(mutex_);
    Change(0, audible_);
}

void AudioPlayer::SetAudible(bool audible)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Change(port_, audible);
}

// With mutex_ held.
void AudioPlayer::Change(uint16_t port, bool audible)
{
    if (port == port_ && audible == audible_)
    {
        return;
    }
    port_ = port;
    audible_ = audible;
    ++change_;
    if (socket_ >= 0)
    {
        shutdown(socket_, SHUT_RDWR); // wakes the thread if it waits for sound
    }
    if (port_ != 0 && !thread_.joinable() && !exit_)
    {
        thread_ = std::thread(&AudioPlayer::Loop, this);
    }
    changed_.notify_all();
}

void AudioPlayer::Shutdown()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        exit_ = true;
        Change(0, false);
        changed_.notify_all();
    }
    if (thread_.joinable())
    {
        thread_.join();
    }
}

void AudioPlayer::NotePicture(int64_t drawnNs, int64_t shownNs)
{
    const int64_t ageNs = shownNs - drawnNs; // contains the difference between the two clocks, as the sound's does
    const int64_t before = pictureAgeNs_.load(std::memory_order_relaxed);
    pictureAgeNs_.store(before == 0 ? ageNs : before + (ageNs - before) / 16, std::memory_order_relaxed);
}

// ─── The player's thread ─────────────────────────────────────────────────────

void AudioPlayer::Loop()
{
    reader_ = std::make_unique<audio::RecordReader>();
    buffer_ = std::make_unique<JitterBuffer>();
    std::chrono::milliseconds retry{0};
    std::unique_lock<std::mutex> lock(mutex_);
    while (!exit_)
    {
        if (port_ == 0 || !audible_)
        {
            retry = std::chrono::milliseconds(0);
            changed_.wait(lock);
            continue;
        }
        const uint16_t port = port_;
        const uint64_t change = change_;
        lock.unlock();
        const Outcome outcome = Play(port, change);
        lock.lock();
        if (change != change_)
        {
            retry = std::chrono::milliseconds(0);
            continue;
        }
        // The Mac ended the connection, or there is none. adb reverse accepts one also when nothing listens on the Mac.
        if (outcome == Outcome::NoSound && retry.count() == 0)
        {
            LOGW("Headset audio: no sound from the Mac (adb reverse tcp:%u missing?), trying again", port);
        }
        retry = NextRetry(outcome == Outcome::Heard ? std::chrono::milliseconds(0) : retry);
        changed_.wait_for(lock, retry, [&] { return exit_ || change != change_; });
    }
}

// One connection.
AudioPlayer::Outcome AudioPlayer::Play(uint16_t port, uint64_t change)
{
    const int socket = Connect(port, change);
    if (socket < 0)
    {
        return Outcome::NoSound;
    }
    reader_->Reset();
    pollfd readable = {socket, POLLIN, 0};
    bool heard = false;
    bool outputFailed = false;
    for (;;)
    {
        const int ready = poll(&readable, 1, kReceivePollMs);
        if ((ready < 0 && errno != EINTR) || (ready > 0 && !Receive(socket, heard)))
        {
            break;
        }
        // Without an output the connection ends, so that the Mac plays its sound itself, and the next try waits.
        outputFailed = !OutputWorks(Clock::now()) || (heard && stream_ == nullptr && !OpenStream());
        if (outputFailed)
        {
            break;
        }
        Watch(Clock::now());
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        socket_ = -1;
        close(socket);
    }
    if (stream_ != nullptr)
    {
        LogState();
        buffer_->SetMuted(true);
        std::this_thread::sleep_for(kFadeOut);
        CloseStream();
    }
    return outputFailed ? Outcome::NoOutput : heard ? Outcome::Heard : Outcome::NoSound;
}

// False when the output is of no use: it does not run, or it went away soon after the one before did. One that worked
// is replaced at once, e.g. when headphones are plugged in: the next one goes there.
bool AudioPlayer::OutputWorks(Clock::time_point now)
{
    if (stream_ == nullptr)
    {
        return true;
    }
    const bool early = now - openedAt_ < kEarlyLoss;
    if (streamLost_.load(std::memory_order_acquire))
    {
        CloseStream();
        const bool again = early && lostEarly_;
        lostEarly_ = early;
        if (again)
        {
            LOGW("Headset audio: the headset's output goes away again and again");
        }
        return !again;
    }
    lostEarly_ = lostEarly_ && early;
    const int64_t given = givenFrames_.load(std::memory_order_acquire);
    if (given != givenSeen_)
    {
        givenSeen_ = given;
        ranAt_ = now;
        writtenSinceRun_ = 0;
    }
    // Also counted in sound, because the time alone goes on while the whole app is suspended.
    if (now - ranAt_ > kLongestStandstill && writtenSinceRun_ >= FramesFromMs(kLongestStandstill.count()))
    {
        LOGW("Headset audio: the headset's output %s", given == 0 ? "opened, but does not run" : "stopped without an error");
        return false;
    }
    return true;
}

int AudioPlayer::Connect(uint16_t port, uint64_t change)
{
    const int socket = ::socket(AF_INET, SOCK_STREAM, 0);
    if (socket < 0)
    {
        return -1;
    }
    fcntl(socket, F_SETFD, FD_CLOEXEC);
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(socket, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0)
    {
        close(socket);
        return -1;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (change != change_)
    {
        close(socket);
        return -1;
    }
    socket_ = socket;
    return socket;
}

// Takes what is there. False when the connection is over.
bool AudioPlayer::Receive(int socket, bool& heard)
{
    uint8_t bytes[16 * 1024];
    const ssize_t received = recv(socket, bytes, sizeof(bytes), MSG_DONTWAIT);
    if (received <= 0)
    {
        return received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR);
    }
    const bool good = reader_->Feed(bytes, static_cast<size_t>(received),
                                    [&](const float* samples, uint32_t frames, int64_t captureNs) {
                                        heard = true; // the stream is opened then, and gets the next record
                                        if (stream_ != nullptr)
                                        {
                                            buffer_->Write(samples, frames, captureNs);
                                            writtenSinceRun_ += frames;
                                        }
                                    });
    if (!good)
    {
        LOGW("Headset audio: the Mac sent something that is not 48 kHz stereo sound");
        heard = false; // the next try waits longer
    }
    return good;
}

bool AudioPlayer::OpenStream()
{
    AAudioStreamBuilder* builder = nullptr;
    aaudio_result_t result = AAudio_createStreamBuilder(&builder);
    if (result != AAUDIO_OK)
    {
        LOGW("Headset audio: no AAudio: %s", AAudio_convertResultToText(result));
        return false;
    }
    AAudioStreamBuilder_setDirection(builder, AAUDIO_DIRECTION_OUTPUT);
    AAudioStreamBuilder_setPerformanceMode(builder, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
    // Shared: exclusive may be a few ms faster (not measured), but takes the output from the system's own sounds.
    aaudio_sharing_mode_t sharing = AAUDIO_SHARING_MODE_SHARED;
#if OXRSYS_LAB
    sharing = lab::Perf().audioExclusive ? AAUDIO_SHARING_MODE_EXCLUSIVE : sharing;
#endif
    AAudioStreamBuilder_setSharingMode(builder, sharing);
    AAudioStreamBuilder_setUsage(builder, AAUDIO_USAGE_GAME);
    AAudioStreamBuilder_setFormat(builder, AAUDIO_FORMAT_PCM_FLOAT);
    AAudioStreamBuilder_setChannelCount(builder, audio::kChannels);
    AAudioStreamBuilder_setSampleRate(builder, audio::kSampleRateHz);
    AAudioStreamBuilder_setDataCallback(builder, OnData, this);
    AAudioStreamBuilder_setErrorCallback(builder, OnError, this);

    // Neither callback runs now: there is no stream.
    buffer_->Reset();
    givenFrames_.store(0, std::memory_order_relaxed);
    streamLost_.store(false, std::memory_order_relaxed);
    result = AAudioStreamBuilder_openStream(builder, &stream_);
    AAudioStreamBuilder_delete(builder);
    if (result != AAUDIO_OK)
    {
        stream_ = nullptr;
        LOGW("Headset audio: the headset's output did not open: %s", AAudio_convertResultToText(result));
        return false;
    }
    openedAt_ = Clock::now();
    ranAt_ = openedAt_;
    givenSeen_ = 0;
    writtenSinceRun_ = 0;
    burstFrames_ = AAudioStream_getFramesPerBurst(stream_);
    AAudioStream_setBufferSizeInFrames(stream_, kBurstsAtStart * burstFrames_);
    xruns_ = 0;
    watches_ = 0;
    nextWatch_ = Clock::now() + kWatchEvery;
    soundMinusPictureSumMs_ = 0.0;
    soundMinusPictureCount_ = 0;
    capturedAtLastLookNs_ = 0;
    result = AAudioStream_requestStart(stream_);
    if (result != AAUDIO_OK)
    {
        LOGW("Headset audio: the headset's output did not start: %s", AAudio_convertResultToText(result));
        CloseStream();
        return false;
    }
    LOGI("Headset audio: playing, burst=%d frames buffer=%d of %d low_latency=%d exclusive=%d", burstFrames_,
         AAudioStream_getBufferSizeInFrames(stream_), AAudioStream_getBufferCapacityInFrames(stream_),
         AAudioStream_getPerformanceMode(stream_) == AAUDIO_PERFORMANCE_MODE_LOW_LATENCY ? 1 : 0,
         AAudioStream_getSharingMode(stream_) == AAUDIO_SHARING_MODE_EXCLUSIVE ? 1 : 0);
    return true;
}

void AudioPlayer::CloseStream()
{
    // Stopped first: a close alone may come back while a callback still runs.
    if (AAudioStream_requestStop(stream_) == AAUDIO_OK)
    {
        aaudio_stream_state_t state = AAUDIO_STREAM_STATE_STOPPING;
        AAudioStream_waitForStateChange(stream_, AAUDIO_STREAM_STATE_STOPPING, &state, kStopTimeoutNs);
    }
    AAudioStream_close(stream_);
    stream_ = nullptr;
    streamLost_.store(false, std::memory_order_relaxed);
}

void AudioPlayer::Watch(Clock::time_point now)
{
    if (stream_ == nullptr || now < nextWatch_)
    {
        return;
    }
    nextWatch_ = now + kWatchEvery;

    // The device ran dry since the last look: one burst more from now on.
    const int32_t xruns = AAudioStream_getXRunCount(stream_);
    const int32_t bufferFrames = AAudioStream_getBufferSizeInFrames(stream_);
    if (xruns > xruns_ && bufferFrames < kMostBursts * burstFrames_)
    {
        AAudioStream_setBufferSizeInFrames(stream_, bufferFrames + burstFrames_);
    }
    xruns_ = xruns;

    float ms = 0.0f;
    if (SoundMinusPictureMs(ms, deviceLatencyMs_))
    {
        soundMinusPictureSumMs_ += ms;
        ++soundMinusPictureCount_;
    }
    if (++watches_ % kWatchesPerLog == 0)
    {
        LogState();
    }
}

void AudioPlayer::LogState()
{
    const BufferStats stats = buffer_->Stats();
    char offset[32] = "unknown";
    if (soundMinusPictureCount_ > 0)
    {
        snprintf(offset, sizeof(offset), "%+.1f", soundMinusPictureSumMs_ / soundMinusPictureCount_);
    }
    soundMinusPictureSumMs_ = 0.0;
    soundMinusPictureCount_ = 0;
    constexpr double kFramesPerMs = audio::kSampleRateHz / 1000.0;
    LOGI("Headset audio: low_ms=%.1f margin_ms=%.1f speed_ppm=%+.0f drift_ppm=%+.0f underruns=%u silent_ms=%.0f "
         "skips=%u skipped_ms=%.0f dropped_ms=%.0f xruns=%d device_buffer_ms=%.1f device_latency_ms=%.1f "
         "sound_minus_picture_ms=%s",
         stats.lowMs, stats.marginMs, stats.speedPpm, stats.driftPpm, stats.underruns,
         static_cast<double>(stats.silentFrames) / kFramesPerMs, stats.backlogSkips,
         static_cast<double>(stats.skippedFrames) / kFramesPerMs,
         static_cast<double>(stats.droppedFrames) / kFramesPerMs, xruns_,
         AAudioStream_getBufferSizeInFrames(stream_) / kFramesPerMs, deviceLatencyMs_, offset);
}

// How much later the sound of a moment is heard than its picture is seen. Both ages are on the headset's clock less the
// Mac's, so the difference between the clocks drops out.
bool AudioPlayer::SoundMinusPictureMs(float& ms, float& deviceLatencyMs)
{
    int64_t presentedFrames = 0;
    int64_t presentedNs = 0;
    const int64_t capturedNs = buffer_->LastPlayedCaptureNs();
    const int64_t givenFrames = givenFrames_.load(std::memory_order_acquire);
    const bool playing = capturedNs != capturedAtLastLookNs_;
    capturedAtLastLookNs_ = capturedNs;
    if (!playing || capturedNs != buffer_->LastPlayedCaptureNs() ||
        AAudioStream_getTimestamp(stream_, CLOCK_MONOTONIC, &presentedFrames, &presentedNs) != AAUDIO_OK)
    {
        return false; // silence, a callback in between, or not enough played yet: the next look will do
    }
    const int64_t heardNs = presentedNs + (givenFrames - presentedFrames) * 1'000'000'000 / audio::kSampleRateHz;
    const int64_t nowNs =
        std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
    deviceLatencyMs = static_cast<float>(heardNs - nowNs) * 1.0e-6f;
    const int64_t pictureAgeNs = pictureAgeNs_.load(std::memory_order_relaxed);
    ms = static_cast<float>(heardNs - capturedNs - pictureAgeNs) * 1.0e-6f;
    return pictureAgeNs != 0;
}

// ─── AAudio's threads ────────────────────────────────────────────────────────

aaudio_data_callback_result_t AudioPlayer::OnData(AAudioStream*, void* self, void* data, int32_t frames)
{
    auto* player = static_cast<AudioPlayer*>(self);
    player->buffer_->Read(static_cast<float*>(data), static_cast<size_t>(frames));
    player->givenFrames_.fetch_add(frames, std::memory_order_release);
    return AAUDIO_CALLBACK_RESULT_CONTINUE;
}

void AudioPlayer::OnError(AAudioStream*, void* self, aaudio_result_t)
{
    // The stream must not be closed from here.
    static_cast<AudioPlayer*>(self)->streamLost_.store(true, std::memory_order_release);
}

} // namespace oxr::quest_audio
