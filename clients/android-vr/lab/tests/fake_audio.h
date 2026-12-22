// SPDX-License-Identifier: MPL-2.0
// The sound part of fake_headset.cpp: the Mac's end of the audio connection, and AAudio. Both run in real time, on
// threads of their own, as on the headset. The fake Mac plays a constant (left +0.25, right -0.25), so that the fake
// output can tell sound, silence and swapped or torn samples apart.
#pragma once

#include <AudioFraming.h>
#include <aaudio/AAudio.h>

namespace fake_audio
{

constexpr float kLevel = 0.25f;
constexpr uint32_t kBlockFrames = 512;
constexpr int32_t kBurstFrames = 96;
constexpr int32_t kCapacityFrames = 1920;
constexpr int64_t kHardwareFrames = 480; // 10 ms behind the buffer
static std::atomic<long> connections{0};

// Since the start of the program. A run lasts longer than its refreshes say when the Mac is busy.
static long NowMs() { return (long)((SteadyNs() - startNs) / 1000000); }

// ─── The Mac ─────────────────────────────────────────────────────────────────

static void SendSound(int socket, long number)
{
    std::vector<float> samples(kBlockFrames * 2);
    for (size_t i = 0; i < samples.size(); ++i) samples[i] = i % 2 == 0 ? kLevel : -kLevel;
    const int64_t start = SteadyNs();
    long blocks = 0;
    const auto put = [&](const void* data, size_t size) { return write(socket, data, size) == (ssize_t)size; };
    for (;; ++blocks)
    {
        const int64_t mixed = start + blocks * (int64_t)kBlockFrames * 1000000000 / 48000;
        while (SteadyNs() < mixed) usleep(500);
        const long ms = (long)((SteadyNs() - start) / 1000000);
        if (number == 1 && options.audio_ends_ms != 0 && ms >= options.audio_ends_ms)
        {
            Log("FAKE the Mac ends the audio connection");
            break;
        }
        auto header = oxr::audio::MakeRecordHeader(kBlockFrames, mixed);
        if (number == 1 && options.audio_bad_ms != 0 && ms >= options.audio_bad_ms) header[0] ^= 1;
        if (options.audio_silent == 0 &&
            (!put(header.data(), header.size()) || !put(samples.data(), samples.size() * sizeof(float))))
        {
            break;
        }
        uint8_t byte;
        if (recv(socket, &byte, 1, MSG_DONTWAIT) == 0) break;
    }
    Log("FAKE audio connection %ld over after %ld ms, at %ld ms", number, (long)((SteadyNs() - start) / 1000000), NowMs());
    close(socket);
}

// connect() for the audio port. The client calls it from its audio thread.
static int Connect(int client)
{
    const long number = ++connections;
    Log("FAKE audio connection %ld asked for at %ld ms", number, NowMs());
    if (options.audio_reverse == 0)
    {
        errno = ECONNREFUSED; // no adb reverse for this port
        return -1;
    }
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, pair) != 0) return -1;
    const int on = 1;
    for (const int end : pair) setsockopt(end, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on));
    dup2(pair[0], client);
    close(pair[0]);
    if (options.audio_reverse == 2)
    {
        close(pair[1]); // adb takes the connection, and nothing listens on the Mac
        return 0;
    }
    std::thread(SendSound, pair[1], number).detach();
    return 0;
}

} // namespace fake_audio

// ─── AAudio ──────────────────────────────────────────────────────────────────

struct AAudioStreamStruct
{
    AAudioStream_dataCallback onData = nullptr;
    AAudioStream_errorCallback onError = nullptr;
    void* context = nullptr;
    int32_t channels = 0, rate = 0;
    aaudio_format_t format = 0;
    aaudio_performance_mode_t mode = 0;
    aaudio_sharing_mode_t sharing = 0;
    std::atomic<int32_t> buffer{fake_audio::kCapacityFrames};
    std::atomic<bool> stop{false};
    std::atomic<int64_t> given{0};
    std::atomic<int64_t> givenNs{0};
    std::thread thread;
};
struct AAudioStreamBuilderStruct
{
    AAudioStreamStruct stream;
};

namespace fake_audio
{

static std::atomic<long> opened{0}, open{0}, sounding{0}, silent{0}, wrong{0};

static void Output(AAudioStream* stream, long number)
{
    std::vector<float> out(kBurstFrames * 2);
    const int64_t start = SteadyNs();
    while (options.audio_dead != 0 && !stream->stop) usleep(1000);
    for (int64_t burst = 0; !stream->stop; ++burst)
    {
        while (SteadyNs() < start + burst * kBurstFrames * 1000000000 / 48000) usleep(300);
        if ((number == 1 || options.audio_lost_all != 0) && options.audio_lost_ms != 0 && SteadyNs() - start > options.audio_lost_ms * 1000000)
        {
            Log("FAKE the audio output is gone");
            stream->onError(stream, stream->context, AAUDIO_ERROR_DISCONNECTED);
            return;
        }
        if (number == 1 && options.audio_stops_ms != 0 && SteadyNs() - start > options.audio_stops_ms * 1000000)
        {
            Log("FAKE the audio output stands still at %ld ms", NowMs());
            while (!stream->stop) usleep(1000);
            return;
        }
        std::fill(out.begin(), out.end(), 9.0f); // the callback has to fill it all
        if (stream->onData(stream, stream->context, out.data(), kBurstFrames) != AAUDIO_CALLBACK_RESULT_CONTINUE) return;
        for (int32_t frame = 0; frame < kBurstFrames; ++frame)
        {
            const float left = out[2 * frame];
            wrong += left != -out[2 * frame + 1] || left < -0.001f || left > kLevel + 0.001f;
            ++(left > 0.9f * kLevel ? sounding : silent);
        }
        stream->given += kBurstFrames;
        stream->givenNs = SteadyNs();
    }
}

static void Summary()
{
    if (connections == 0 && opened == 0) return;
    Log("FAKE audio: connections=%ld streams=%ld open=%ld sounding_ms=%ld silent_ms=%ld wrong=%ld", connections.load(),
        opened.load(), open.load(), sounding / 48, silent / 48, wrong.load());
}

} // namespace fake_audio

extern "C"
{
const char* AAudio_convertResultToText(aaudio_result_t result) { return result == AAUDIO_OK ? "AAUDIO_OK" : "AAUDIO_ERROR"; }
aaudio_result_t AAudio_createStreamBuilder(AAudioStreamBuilder** builder)
{
    *builder = new AAudioStreamBuilder;
    return AAUDIO_OK;
}
void AAudioStreamBuilder_setDirection(AAudioStreamBuilder*, aaudio_direction_t direction)
{
    if (direction != AAUDIO_DIRECTION_OUTPUT) Log("FAKE ERROR audio input: the client must not record");
}
void AAudioStreamBuilder_setUsage(AAudioStreamBuilder*, aaudio_usage_t) {}
void AAudioStreamBuilder_setPerformanceMode(AAudioStreamBuilder* b, aaudio_performance_mode_t mode) { b->stream.mode = mode; }
void AAudioStreamBuilder_setSharingMode(AAudioStreamBuilder* b, aaudio_sharing_mode_t sharing) { b->stream.sharing = sharing; }
void AAudioStreamBuilder_setFormat(AAudioStreamBuilder* b, aaudio_format_t format) { b->stream.format = format; }
void AAudioStreamBuilder_setChannelCount(AAudioStreamBuilder* b, int32_t channels) { b->stream.channels = channels; }
void AAudioStreamBuilder_setSampleRate(AAudioStreamBuilder* b, int32_t rate) { b->stream.rate = rate; }
void AAudioStreamBuilder_setDataCallback(AAudioStreamBuilder* b, AAudioStream_dataCallback callback, void* context)
{
    b->stream.onData = callback;
    b->stream.context = context;
}
void AAudioStreamBuilder_setErrorCallback(AAudioStreamBuilder* b, AAudioStream_errorCallback callback, void*) { b->stream.onError = callback; }
aaudio_result_t AAudioStreamBuilder_delete(AAudioStreamBuilder* builder)
{
    delete builder;
    return AAUDIO_OK;
}
aaudio_result_t AAudioStreamBuilder_openStream(AAudioStreamBuilder* builder, AAudioStream** stream)
{
    if (options.audio_open_fails != 0) return AAUDIO_ERROR_UNAVAILABLE;
    const AAudioStream& wanted = builder->stream;
    auto* made = new AAudioStream;
    made->onData = wanted.onData;
    made->onError = wanted.onError;
    made->context = wanted.context;
    made->mode = wanted.mode;
    made->sharing = wanted.sharing;
    Log("FAKE audio output opened rate=%d channels=%d float=%d", wanted.rate, wanted.channels,
        wanted.format == AAUDIO_FORMAT_PCM_FLOAT);
    *stream = made;
    ++fake_audio::opened;
    if (++fake_audio::open > 1) Log("FAKE ERROR two audio outputs are open");
    return AAUDIO_OK;
}
aaudio_result_t AAudioStream_requestStart(AAudioStream* stream)
{
    stream->thread = std::thread(fake_audio::Output, stream, fake_audio::opened.load());
    return AAUDIO_OK;
}
aaudio_result_t AAudioStream_requestStop(AAudioStream* stream)
{
    stream->stop = true;
    return AAUDIO_OK;
}
aaudio_result_t AAudioStream_waitForStateChange(AAudioStream* stream, aaudio_stream_state_t, aaudio_stream_state_t* next, int64_t)
{
    if (stream->thread.joinable()) stream->thread.join();
    *next = AAUDIO_STREAM_STATE_STOPPED;
    return AAUDIO_OK;
}
aaudio_result_t AAudioStream_close(AAudioStream* stream)
{
    if (stream->thread.joinable())
    {
        if (stream->thread.get_id() == std::this_thread::get_id()) Log("FAKE ERROR the output is closed from its own callback");
        stream->thread.join();
    }
    --fake_audio::open;
    delete stream;
    return AAUDIO_OK;
}
int32_t AAudioStream_getFramesPerBurst(AAudioStream*) { return fake_audio::kBurstFrames; }
int32_t AAudioStream_getBufferCapacityInFrames(AAudioStream*) { return fake_audio::kCapacityFrames; }
int32_t AAudioStream_getBufferSizeInFrames(AAudioStream* stream) { return stream->buffer; }
aaudio_result_t AAudioStream_setBufferSizeInFrames(AAudioStream* stream, int32_t frames)
{
    stream->buffer = std::min(frames, fake_audio::kCapacityFrames);
    return stream->buffer;
}
aaudio_performance_mode_t AAudioStream_getPerformanceMode(AAudioStream* stream) { return stream->mode; }
aaudio_sharing_mode_t AAudioStream_getSharingMode(AAudioStream* stream) { return stream->sharing; }
int32_t AAudioStream_getXRunCount(AAudioStream* stream)
{
    // With audio_xruns the device runs dry until its buffer holds so many bursts.
    return stream->buffer < options.audio_xruns * fake_audio::kBurstFrames ? stream->buffer / fake_audio::kBurstFrames : 0;
}
aaudio_result_t AAudioStream_getTimestamp(AAudioStream* stream, clockid_t, int64_t* frames, int64_t* ns)
{
    const int64_t given = stream->given;
    const int64_t behind = stream->buffer + fake_audio::kHardwareFrames;
    if (given < behind) return AAUDIO_ERROR_INVALID_STATE;
    *frames = given - behind;
    *ns = stream->givenNs;
    return AAUDIO_OK;
}
}
