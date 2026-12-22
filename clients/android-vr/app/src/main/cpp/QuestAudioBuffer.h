// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include <AudioFraming.h>
#include <AudioResampler.h>

namespace oxr::quest_audio
{

// Frames of 48 kHz, 48 per millisecond.
constexpr int64_t FramesFromMs(int64_t ms)
{
    return ms * audio::kSampleRateHz / 1000;
}

struct BufferSettings
{
    // What must still be in the buffer when it is at its emptiest, just before a block arrives. It absorbs how late
    // a block may come: the Mac's and the Quest's threads, and the pauses of the adb link (a few ms). An underrun
    // raises it by as much as was missing. Not if that needs more than the maximum, or if most of the last ones did:
    // such pauses make a gap anyway, and the raise would only delay the sound.
    int64_t marginFrames = FramesFromMs(10);
    int64_t maxMarginFrames = FramesFromMs(30);
    // It comes down again by a step each time that so much was played without a block that needed it: one that came
    // when the level had fallen below the reserve. Slowly, so that it still covers pauses that come once in a minute or
    // two: with 30 s nearly each of them would make a gap again.
    int64_t quietFrames = FramesFromMs(300'000);
    int64_t lowerStepFrames = FramesFromMs(1);
    int64_t reserveFrames = FramesFromMs(5);
    // More than this above the margin, for a whole window, is a backlog after a stall. It is skipped at once: the speed
    // correction would need more than 4 s for it.
    int64_t backlogFrames = FramesFromMs(20);
};

struct BufferStats
{
    float lowMs = 0.0f;    // emptiest point of the last second
    float marginMs = 0.0f; // where the control holds it
    float speedPpm = 0.0f; // how much faster than 48 kHz the buffer is read now
    float driftPpm = 0.0f; // the lasting part of it: the Mac's audio clock against the Quest's
    uint32_t underruns = 0;
    uint64_t silentFrames = 0;  // played as silence, before the first block too
    uint32_t backlogSkips = 0;
    uint64_t skippedFrames = 0; // left out by those, and at each start to begin at the right level
    uint64_t droppedFrames = 0; // did not fit in when they arrived
};

// Between the network thread, which writes the blocks as they arrive, and the audio callback, which reads at the pace of
// the Quest's audio clock. Neither side locks, allocates or waits.
//
// The control looks at the lowest level of the last second and not at the mean: that is what keeps underruns away, and it
// needs no knowledge of the Mac's block size. It reads up to 0.5 % faster or slower, which nobody hears.
class JitterBuffer
{
public:
    explicit JitterBuffer(const BufferSettings& settings = {});

    // Network thread. captureNs: the Mac's clock when the app had mixed the first frame.
    void Write(const float* samples, size_t frames, int64_t captureNs);
    // Audio callback. Always fills out: with silence when there is nothing to play.
    void Read(float* out, size_t frames);
    // Fades out in 2.5 ms and then plays silence, or back. Any thread.
    void SetMuted(bool muted) { muted_.store(muted, std::memory_order_relaxed); }

    // For a new connection, which begins with a slow ramp. Neither Write nor Read may run.
    void Reset();

    BufferStats Stats() const;
    // When the app mixed what the last Read gave out last, on the Mac's clock. 0: nothing played yet.
    int64_t LastPlayedCaptureNs() const { return lastPlayedCaptureNs_.load(std::memory_order_relaxed); }

private:
    static constexpr size_t kCapacityFrames = 16384; // 341 ms
    static constexpr size_t kChunkFrames = 256;
    static constexpr size_t kBuckets = 10; // of 100 ms: the last second

    void ReadChunk(float* out, size_t frames);
    bool TryStart(size_t frames);
    void CopyFromRing(uint64_t position, size_t frames, float* out) const;
    void Play(float* out, size_t frames, double step);
    void PlayTail(float* out, size_t frames);
    void ApplyGain(float* out, size_t frames, bool fadeOut);
    void Control(size_t frames);
    void NoteArrivals(uint64_t written);
    void RaiseMargin(int64_t lateFrames);
    void LowerMargin(size_t frames);
    void ForgetLevels();
    void SkipTo(uint64_t position);
    // Where the network thread had to leave frames out, if that is still ahead: nothing is played across it.
    bool BreakAhead(uint64_t written, uint64_t& position) const
    {
        position = brokenAt_.load(std::memory_order_relaxed); // stored before the written_ that the caller has loaded
        return position > read_ && position <= written;
    }
    void JumpToBreak(uint64_t position);
    int64_t LevelFrames() const
    {
        return static_cast<int64_t>(written_.load(std::memory_order_acquire) - read_);
    }

    const BufferSettings settings_;
    std::array<float, kCapacityFrames * audio::kChannels> ring_;
    std::atomic<uint64_t> written_{0};  // frames since Reset; the network thread's
    std::atomic<uint64_t> readUpTo_{0}; // read_ for the network thread
    std::atomic<uint64_t> brokenAt_{0}; // frames that did not fit in are missing before this one. 0: none
    std::atomic<int64_t> lastBlockFrames_{0};
    std::atomic<int64_t> captureNsAtZero_{0}; // the capture time of frame 0, going by the newest block
    std::atomic<bool> muted_{false};

    // Audio callback only.
    audio::StereoResampler resampler_;
    uint64_t read_ = 0;
    int64_t marginFrames_ = 0;
    bool playing_ = false;
    float gain_ = 0.0f; // 2.5 ms from 0 to 1, for every gap
    float ramp_ = 0.0f; // 0.5 s from 0 to 1, at the start of a connection and after a long stop
    int64_t backlogToSkip_ = 0; // skipped once the gain is at 0
    // While not playing: the last sound fades to 0, and the buffer waits for enough to start.
    std::array<float, audio::kChannels> lastFrame_ = {};
    size_t tailFrames_ = 0;
    bool ranDry_ = false; // an underrun whose missing block has not come yet
    int64_t waitedFrames_ = 0;
    uint64_t writtenSeen_ = 0;
    int64_t sinceBlockFrames_ = 0; // since the last block came, also while playing
    // The lowest level of each of the last buckets, and of the one that is not over yet.
    std::array<int64_t, kBuckets> bucketLows_ = {};
    size_t bucketsFilled_ = 0;
    size_t nextBucket_ = 0;
    int64_t bucketLow_ = 0;
    size_t bucketFrames_ = 0;
    int marginHelps_ = 0;       // of the last late blocks: how many more could the margin cover than not
    int64_t quietFrames_ = 0;   // played since the margin was needed last, or changed
    bool belowReserve_ = false; // the next block decides: it comes, or there is an underrun
    double drift_ = 0.0; // the part of the speed that the control has learnt
    double speed_ = 0.0; // read at 1 + speed_

    // Written by the callback, read by Stats.
    std::atomic<float> lowMs_{0.0f};
    std::atomic<float> marginMs_{0.0f};
    std::atomic<float> speedPpm_{0.0f};
    std::atomic<float> driftPpm_{0.0f};
    std::atomic<uint32_t> underruns_{0};
    std::atomic<uint64_t> silentFrames_{0};
    std::atomic<uint32_t> backlogSkips_{0};
    std::atomic<uint64_t> skippedFrames_{0};
    std::atomic<uint64_t> droppedFrames_{0}; // written by the network thread
    std::atomic<int64_t> lastPlayedCaptureNs_{0};
};

} // namespace oxr::quest_audio
