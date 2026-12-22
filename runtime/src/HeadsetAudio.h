// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include <dispatch/dispatch.h>

#include <AudioFraming.h>
#include <AudioResampler.h>

#include "RuntimeSockets.h"

// headset_audio: the application's sound in the headset, over the USB ADB link. The application hands over what it has
// mixed (the C functions at the end; Unity does it from an AudioListener filter), so nothing is captured from the
// system: no permission prompt and no virtual audio device. One thread of its own sends it on a socket of its own. When
// that link does not keep up, sound is dropped: nothing here can wait for, or hold up, video, tracking or control.
namespace oxrsys::headset_audio
{

enum StateFlags : uint32_t
{
    kEnabled = 1u << 0,        // headset_audio is on and streaming runs
    kHeadsetListens = 1u << 1, // blocks handed over now go to a headset
    kMuteMac = 1u << 2,        // the application should silence its own output, because the headset plays it: the
                               // connection has taken a second of sound, and without an output that runs the
                               // headset ends it sooner
};

// From the application's audio thread to the sending thread. Submit neither locks, allocates nor waits.
class CaptureQueue
{
public:
    static constexpr uint32_t kBlockFrames = 2048;
    static constexpr size_t kBlocks = 16; // 85 ms with the smallest usual mix block (256 frames), 340 ms with 1024
    static constexpr uint32_t kLowestRateHz = 16000;
    static constexpr uint32_t kHighestRateHz = 192000;

    struct Block
    {
        int64_t captureNs = 0; // steady clock, when the application handed over the first frame
        uint32_t frames = 0;
        uint32_t sampleRateHz = 0;
        bool afterGap = false; // the application gave sound before it that found no room
        std::array<float, 2 * kBlockFrames> samples;
    };

    CaptureQueue();
    ~CaptureQueue();
    CaptureQueue(const CaptureQueue&) = delete;
    CaptureQueue& operator=(const CaptureQueue&) = delete;

    // Application's audio thread. Interleaved samples with 1 or 2 channels. Returns the state. Without kMuteMac for a
    // format that cannot be sent, which the headset never plays. With it for a block that is dropped because the queue
    // is full or because another thread is submitting at the same time: such a gap is short, and the Mac's speakers
    // would only add to it.
    uint32_t Submit(const float* samples, uint32_t frames, uint32_t channels, uint32_t sampleRateHz,
                    int64_t captureNs);
    uint32_t State() const { return state_.load(std::memory_order_acquire); }

    // Sending thread.
    void SetState(uint32_t state) { state_.store(state, std::memory_order_release); }
    void WaitForBlock(std::chrono::milliseconds timeout);
    const Block* Front() const; // null when empty
    void Pop();
    void Clear();

    uint64_t DroppedFrames() const { return droppedFrames_.load(std::memory_order_relaxed); }
    // Blocks in a format that is not supported, e.g. surround sound.
    uint64_t RefusedBlocks() const { return refusedBlocks_.load(std::memory_order_relaxed); }

private:
    std::array<Block, kBlocks> blocks_;
    std::atomic<uint64_t> written_{0};
    std::atomic<uint64_t> read_{0};
    std::atomic<uint32_t> state_{0};
    std::atomic<bool> submitting_{false};
    std::atomic<bool> gap_{false}; // the next block comes after a gap
    std::atomic<uint64_t> droppedFrames_{0};
    std::atomic<uint64_t> refusedBlocks_{0};
    dispatch_semaphore_t arrived_;
};

// The queue behind the C functions. It lives as long as the process: the application's audio thread may still call when
// a session ends.
CaptureQueue& ApplicationQueue();

// Sends the queue to one headset at a time.
class Server
{
public:
    explicit Server(CaptureQueue& queue) : queue_(queue) {}
    ~Server() { Stop(); }
    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    // While a headset is connected the log says this often how much sound went to it, and how loud it was.
    static constexpr std::chrono::milliseconds kLogEvery{10'000};

    // listenSocket: bound to 127.0.0.1; the server owns it from now on.
    void Start(runtime_socket::SocketHandle listenSocket, bool muteMac,
               std::chrono::milliseconds logEvery = kLogEvery);
    void Stop();
    bool Running() const { return running_.load(std::memory_order_acquire); }
    bool HeadsetListens() const { return (queue_.State() & kHeadsetListens) != 0; }

    struct Totals
    {
        uint64_t sentFrames = 0;    // 48 kHz
        uint64_t droppedBlocks = 0; // the link took no more, or they had become old
    };
    Totals GetTotals() const;

private:
    void Loop(bool muteMac, std::chrono::milliseconds logEvery);
    void Serve(runtime_socket::SocketHandle client, bool muteMac, std::chrono::milliseconds logEvery);
    bool ClientIsThere(runtime_socket::SocketHandle client) const;
    bool SendBlock(runtime_socket::SocketHandle client, const CaptureQueue::Block& block);
    bool SendRecord(runtime_socket::SocketHandle client, size_t size, uint32_t frames);
    void NoteGap();
    void JoinAfterGap(float* samples, uint32_t frames);

    CaptureQueue& queue_;
    runtime_socket::SocketHandle listenSocket_ = runtime_socket::InvalidSocket;
    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};
    std::atomic<uint64_t> sentFrames_{0};
    std::atomic<uint64_t> droppedBlocks_{0};

    // Sending thread only.
    std::vector<uint8_t> record_;
    std::unique_ptr<oxr::audio::StereoResampler> resampler_;
    uint32_t resamplerRateHz_ = 0;
    int64_t blockedSinceNs_ = 0;
    float peak_ = 0.0f;           // the largest sample that the headset got since the last line in the log
    float connectionPeak_ = 0.0f; // and on this connection, up to that line
    std::array<float, oxr::audio::kChannels> lastSent_ = {}; // the last frame that the headset got
    std::array<float, oxr::audio::kChannels> joinFrom_ = {};
    uint32_t joinLeft_ = 0; // frames that still go over from joinFrom_ into the sound after a gap
};

} // namespace oxrsys::headset_audio

// For the application, looked up with dlsym in the loaded runtime library. Both return the StateFlags.
extern "C"
{
    __attribute__((visibility("default"))) uint32_t oxrsysAudioState(void);
    // Any thread, one at a time; safe in a real-time audio callback. Interleaved Float32, 1 or 2 channels.
    __attribute__((visibility("default"))) uint32_t oxrsysAudioSubmit(const float* samples, uint32_t frames,
                                                                      uint32_t channels, uint32_t sampleRateHz);
}
