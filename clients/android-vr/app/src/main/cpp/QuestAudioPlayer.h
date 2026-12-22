// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <aaudio/AAudio.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>

#include <AudioFraming.h>

#include "QuestAudioBuffer.h"

namespace oxr::quest_audio
{

// Plays the Mac's sound: a connection of its own through adb reverse, a jitter buffer, and a low-latency AAudio stream.
// All of it runs on a thread of its own and in AAudio's callback; the functions here only tell that thread what is
// wanted and never wait for it, except Shutdown.
//
// The connection exists only while the headset can be heard: the Mac silences its own output when the connection has
// taken sound for a second. So it has to end at once when there is no output that plays.
class AudioPlayer
{
public:
    AudioPlayer() = default;
    ~AudioPlayer() { Shutdown(); }
    AudioPlayer(const AudioPlayer&) = delete;
    AudioPlayer& operator=(const AudioPlayer&) = delete;

    void Start(uint16_t port); // the Mac has announced audio on this port of adb reverse
    void Stop();
    void SetAudible(bool audible); // the headset is worn and shows this app
    void Shutdown();

    // For the log: the Mac's application submitted a picture at drawnNs on the Mac's clock, the one of the sound's stamps
    // too, and it shows at shownNs on this headset's.
    void NotePicture(int64_t drawnNs, int64_t shownNs);

private:
    using Clock = std::chrono::steady_clock;

    void Change(uint16_t port, bool audible);
    void Loop();
    enum class Outcome
    {
        Heard,
        NoSound,  // no connection, or nothing readable came through it
        NoOutput, // the headset's output does not open, or does not run
    };
    Outcome Play(uint16_t port, uint64_t change);
    int Connect(uint16_t port, uint64_t change);
    bool Receive(int socket, bool& heard);
    bool OpenStream();
    void CloseStream();
    bool OutputWorks(Clock::time_point now);
    void Watch(Clock::time_point now);
    void LogState();
    bool SoundMinusPictureMs(float& ms, float& deviceLatencyMs);

    static aaudio_data_callback_result_t OnData(AAudioStream* stream, void* self, void* data, int32_t frames);
    static void OnError(AAudioStream* stream, void* self, aaudio_result_t error);

    std::mutex mutex_; // held for a few instructions only, by the frame loop too
    std::condition_variable changed_;
    uint16_t port_ = 0; // 0: nothing to play
    bool audible_ = false;
    bool exit_ = false;
    uint64_t change_ = 0; // counts every change of the above: what runs for an older one ends
    int socket_ = -1;
    std::thread thread_;

    // The thread's own.
    AAudioStream* stream_ = nullptr;
    std::unique_ptr<audio::RecordReader> reader_;
    std::unique_ptr<JitterBuffer> buffer_;
    int32_t burstFrames_ = 0;
    int32_t xruns_ = 0;
    Clock::time_point openedAt_ = {};
    bool lostEarly_ = false; // the last output went away soon after it was opened
    int64_t givenSeen_ = 0;  // givenFrames_ at the last look
    Clock::time_point ranAt_ = {};
    int64_t writtenSinceRun_ = 0; // frames from the Mac since the output has asked for sound
    Clock::time_point nextWatch_ = {};
    int watches_ = 0;
    double soundMinusPictureSumMs_ = 0.0;
    int soundMinusPictureCount_ = 0;
    float deviceLatencyMs_ = 0.0f;
    int64_t capturedAtLastLookNs_ = 0;

    // Between the callback and the thread.
    std::atomic<bool> streamLost_{false};
    std::atomic<int64_t> givenFrames_{0}; // to the current stream
    std::atomic<int64_t> pictureAgeNs_{0}; // shown minus drawn, smoothed; 0: no picture yet
};

} // namespace oxr::quest_audio
