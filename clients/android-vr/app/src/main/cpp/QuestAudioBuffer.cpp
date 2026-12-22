// SPDX-License-Identifier: MPL-2.0

#include "QuestAudioBuffer.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace oxr::quest_audio
{

namespace
{

constexpr size_t kFadeFrames = 120; // 2.5 ms: short, but no click
constexpr size_t kRampFrames = audio::kSampleRateHz / 2;
constexpr int64_t kLongStop = FramesFromMs(1000);
// A block up to this late is a pause of the link. Later, it was a stall, or the app was silent.
constexpr int64_t kLongestPause = FramesFromMs(100);
constexpr int kMostHelps = 3;
constexpr size_t kBucketFrames = audio::kSampleRateHz / 10;
constexpr size_t kBucketsToControl = 5; // half a second has several blocks of any size
constexpr int64_t kStaleFrames = FramesFromMs(200);
constexpr int64_t kSmallestRaise = FramesFromMs(2);

// The level answers to the speed as an integrator of 48000 frames/s: this gain gives a time constant of 5 s, and the
// integral part critical damping. Slower than the noise of the level, faster than any clock changes its drift.
constexpr double kGain = 1.0 / (5.0 * audio::kSampleRateHz);
constexpr double kIntegralGain = kGain * kGain * audio::kSampleRateHz / 4.0;
constexpr double kMaxSpeed = 0.005;  // 9 cents
constexpr double kMaxDrift = 0.001;  // audio clocks are within +/-100 ppm, two of them within +/-200

int64_t NsFromFrames(uint64_t frames)
{
    return static_cast<int64_t>(frames * 62500 / 3); // 1e9 / 48000, without an overflow
}

float MsFromFrames(int64_t frames)
{
    return static_cast<float>(frames) * 1000.0f / audio::kSampleRateHz;
}

} // namespace

JitterBuffer::JitterBuffer(const BufferSettings& settings) : settings_(settings)
{
    Reset();
}

void JitterBuffer::Reset()
{
    written_.store(0);
    readUpTo_.store(0);
    brokenAt_.store(0);
    lastBlockFrames_.store(0);
    captureNsAtZero_.store(0);
    muted_.store(false);
    resampler_.Reset();
    read_ = 0;
    marginFrames_ = settings_.marginFrames;
    playing_ = false;
    gain_ = 0.0f;
    ramp_ = 0.0f;
    backlogToSkip_ = 0;
    lastFrame_ = {};
    tailFrames_ = 0;
    ranDry_ = false;
    waitedFrames_ = 0;
    writtenSeen_ = 0;
    sinceBlockFrames_ = 0;
    ForgetLevels();
    marginHelps_ = 0;
    quietFrames_ = 0;
    belowReserve_ = false;
    drift_ = 0.0;
    speed_ = 0.0;
    lowMs_.store(0.0f);
    marginMs_.store(MsFromFrames(marginFrames_));
    speedPpm_.store(0.0f);
    driftPpm_.store(0.0f);
    underruns_.store(0);
    silentFrames_.store(0);
    backlogSkips_.store(0);
    skippedFrames_.store(0);
    droppedFrames_.store(0);
    lastPlayedCaptureNs_.store(0);
}

BufferStats JitterBuffer::Stats() const
{
    BufferStats stats;
    stats.lowMs = lowMs_.load(std::memory_order_relaxed);
    stats.marginMs = marginMs_.load(std::memory_order_relaxed);
    stats.speedPpm = speedPpm_.load(std::memory_order_relaxed);
    stats.driftPpm = driftPpm_.load(std::memory_order_relaxed);
    stats.underruns = underruns_.load(std::memory_order_relaxed);
    stats.silentFrames = silentFrames_.load(std::memory_order_relaxed);
    stats.backlogSkips = backlogSkips_.load(std::memory_order_relaxed);
    stats.skippedFrames = skippedFrames_.load(std::memory_order_relaxed);
    stats.droppedFrames = droppedFrames_.load(std::memory_order_relaxed);
    return stats;
}

// ─── Network thread ──────────────────────────────────────────────────────────

void JitterBuffer::Write(const float* samples, size_t frames, int64_t captureNs)
{
    const uint64_t written = written_.load(std::memory_order_relaxed);
    const size_t space = kCapacityFrames - static_cast<size_t>(written - readUpTo_.load(std::memory_order_acquire));
    const size_t taken = std::min(frames, space);
    for (size_t frame = 0; frame < taken; ++frame)
    {
        const size_t slot = static_cast<size_t>((written + frame) % kCapacityFrames) * audio::kChannels;
        for (size_t channel = 0; channel < audio::kChannels; ++channel)
        {
            const float sample = samples[frame * audio::kChannels + channel];
            ring_[slot + channel] = std::isfinite(sample) ? sample : 0.0f;
        }
    }
    if (taken < frames)
    {
        droppedFrames_.fetch_add(frames - taken, std::memory_order_relaxed);
        brokenAt_.store(written + taken, std::memory_order_relaxed); // the next frame does not follow on this one
    }
    captureNsAtZero_.store(captureNs - NsFromFrames(written), std::memory_order_relaxed);
    lastBlockFrames_.store(static_cast<int64_t>(frames), std::memory_order_relaxed);
    written_.store(written + taken, std::memory_order_release);
}

// ─── Audio callback ──────────────────────────────────────────────────────────

void JitterBuffer::Read(float* out, size_t frames)
{
    while (frames > 0)
    {
        const size_t chunk = std::min(frames, kChunkFrames);
        ReadChunk(out, chunk);
        out += chunk * audio::kChannels;
        frames -= chunk;
    }
    readUpTo_.store(read_, std::memory_order_release);
}

void JitterBuffer::NoteArrivals(uint64_t written)
{
    if (written == writtenSeen_)
    {
        return;
    }
    if (ranDry_)
    {
        RaiseMargin(sinceBlockFrames_ - lastBlockFrames_.load(std::memory_order_relaxed));
        ranDry_ = false;
    }
    writtenSeen_ = written;
    sinceBlockFrames_ = 0;
}

void JitterBuffer::ReadChunk(float* out, size_t frames)
{
    NoteArrivals(written_.load(std::memory_order_acquire));
    sinceBlockFrames_ += static_cast<int64_t>(frames);
    if (!playing_ && !TryStart(frames))
    {
        PlayTail(out, frames);
        return;
    }

    const double step = 1.0 + speed_;
    const uint64_t written = written_.load(std::memory_order_acquire);
    uint64_t broken = 0;
    const bool breakAhead = BreakAhead(written, broken);
    const auto level = static_cast<size_t>((breakAhead ? broken : written) - read_);
    if (resampler_.InputFramesFor(frames, step) <= level)
    {
        Play(out, frames, step);
        ApplyGain(out, frames, breakAhead);
        if (!breakAhead)
        {
            Control(frames);
        }
        else if (gain_ == 0.0f)
        {
            JumpToBreak(broken); // all before it is old: a whole ring full
        }
        return;
    }

    // Underrun: what is left, and its last sample fades out.
    const size_t rest = std::min(frames, resampler_.OutputFramesFrom(level, step));
    Play(out, rest, step);
    ApplyGain(out, rest, breakAhead);
    playing_ = false;
    ranDry_ = true;
    belowReserve_ = false;
    waitedFrames_ = 0;
    tailFrames_ = kFadeFrames;
    underruns_.fetch_add(1, std::memory_order_relaxed);
    PlayTail(out + rest * audio::kChannels, frames - rest);
}

// True when playing (again) starts with this chunk.
bool JitterBuffer::TryStart(size_t frames)
{
    const uint64_t written = written_.load(std::memory_order_acquire);
    if (uint64_t broken = 0; BreakAhead(written, broken))
    {
        JumpToBreak(broken);
    }
    waitedFrames_ += static_cast<int64_t>(frames);
    if (sinceBlockFrames_ > kStaleFrames)
    {
        read_ = written; // the end of a sound that stopped: not to be heard when the next one starts
    }

    // A block has just arrived: with this level the next one finds the margin in the buffer.
    const int64_t wanted = marginFrames_ + lastBlockFrames_.load(std::memory_order_relaxed);
    const auto level = static_cast<int64_t>(written - read_);
    if (level == 0 || level < wanted || tailFrames_ > 0) // the last sound still fades: a start now would cut it off
    {
        return false;
    }
    SkipTo(written - static_cast<uint64_t>(wanted));
    if (waitedFrames_ > kLongStop)
    {
        ramp_ = 0.0f;
    }
    playing_ = true;
    tailFrames_ = 0;
    return true;
}

void JitterBuffer::CopyFromRing(uint64_t position, size_t frames, float* out) const
{
    const auto from = static_cast<size_t>(position % kCapacityFrames);
    const size_t beforeEnd = std::min(frames, kCapacityFrames - from);
    std::memcpy(out, ring_.data() + from * audio::kChannels, beforeEnd * audio::kBytesPerFrame);
    std::memcpy(out + beforeEnd * audio::kChannels, ring_.data(), (frames - beforeEnd) * audio::kBytesPerFrame);
}

void JitterBuffer::Play(float* out, size_t frames, double step)
{
    if (frames == 0)
    {
        return;
    }
    std::array<float, (kChunkFrames + 8) * audio::kChannels> input;
    const size_t needed = resampler_.InputFramesFor(frames, step);
    CopyFromRing(read_, needed, input.data());
    resampler_.Process(input.data(), needed, out, frames, step);
    read_ += needed;
    for (size_t sample = 0; sample < frames * audio::kChannels; ++sample)
    {
        out[sample] = std::clamp(out[sample], -1.0f, 1.0f);
    }
    lastPlayedCaptureNs_.store(captureNsAtZero_.load(std::memory_order_relaxed) + NsFromFrames(read_) -
                                   NsFromFrames(audio::StereoResampler::kDelayFrames),
                               std::memory_order_relaxed);
}

void JitterBuffer::PlayTail(float* out, size_t frames)
{
    for (size_t frame = 0; frame < frames; ++frame)
    {
        const float gain = static_cast<float>(tailFrames_) / kFadeFrames;
        tailFrames_ -= tailFrames_ > 0 ? 1 : 0;
        for (size_t channel = 0; channel < audio::kChannels; ++channel)
        {
            out[frame * audio::kChannels + channel] = lastFrame_[channel] * gain;
        }
    }
    silentFrames_.fetch_add(frames, std::memory_order_relaxed);
}

void JitterBuffer::ApplyGain(float* out, size_t frames, bool fadeOut)
{
    const float target = fadeOut || backlogToSkip_ > 0 || muted_.load(std::memory_order_relaxed) ? 0.0f : 1.0f;
    if (gain_ != 1.0f || target != 1.0f || ramp_ != 1.0f)
    {
        for (size_t frame = 0; frame < frames; ++frame)
        {
            gain_ = target > gain_ ? std::min(target, gain_ + 1.0f / kFadeFrames)
                                   : std::max(target, gain_ - 1.0f / kFadeFrames);
            ramp_ = std::min(1.0f, ramp_ + 1.0f / kRampFrames);
            for (size_t channel = 0; channel < audio::kChannels; ++channel)
            {
                out[frame * audio::kChannels + channel] *= gain_ * ramp_;
            }
        }
    }
    if (frames > 0)
    {
        std::copy_n(out + (frames - 1) * audio::kChannels, audio::kChannels, lastFrame_.begin());
    }
    if (backlogToSkip_ > 0 && gain_ == 0.0f && !fadeOut)
    {
        if (const int64_t excess = LevelFrames() - marginFrames_; excess > 0)
        {
            SkipTo(read_ + static_cast<uint64_t>(std::min(backlogToSkip_, excess)));
            backlogSkips_.fetch_add(1, std::memory_order_relaxed);
        }
        backlogToSkip_ = 0;
    }
}

// After an underrun, when the late block has come. A margin of this size would have covered it.
void JitterBuffer::RaiseMargin(int64_t lateFrames)
{
    if (lateFrames > kLongestPause)
    {
        return;
    }
    const bool helps = lateFrames <= settings_.maxMarginFrames;
    marginHelps_ = std::clamp(marginHelps_ + (helps ? 1 : -1), -kMostHelps, kMostHelps);
    if (!helps || marginHelps_ <= 0)
    {
        return;
    }
    marginFrames_ = std::min(settings_.maxMarginFrames, std::max(lateFrames, marginFrames_ + kSmallestRaise));
    marginMs_.store(MsFromFrames(marginFrames_), std::memory_order_relaxed);
    quietFrames_ = 0;
}

void JitterBuffer::LowerMargin(size_t frames)
{
    if (marginFrames_ <= settings_.marginFrames)
    {
        return;
    }
    if (LevelFrames() < settings_.reserveFrames)
    {
        belowReserve_ = true;
        return;
    }
    if (belowReserve_)
    {
        belowReserve_ = false;
        quietFrames_ = 0; // a late block came in time only because of the margin
    }
    quietFrames_ += static_cast<int64_t>(frames);
    if (quietFrames_ >= settings_.quietFrames)
    {
        quietFrames_ = 0;
        marginFrames_ = std::max(settings_.marginFrames, marginFrames_ - settings_.lowerStepFrames);
        marginMs_.store(MsFromFrames(marginFrames_), std::memory_order_relaxed);
    }
}

void JitterBuffer::Control(size_t frames)
{
    LowerMargin(frames);
    bucketLow_ = std::min(bucketLow_, LevelFrames());
    bucketFrames_ += frames;
    if (bucketFrames_ < kBucketFrames)
    {
        return;
    }
    bucketLows_[nextBucket_] = bucketLow_;
    nextBucket_ = (nextBucket_ + 1) % kBuckets;
    bucketsFilled_ = std::min(bucketsFilled_ + 1, kBuckets);
    bucketLow_ = std::numeric_limits<int64_t>::max();
    const double bucketSeconds = static_cast<double>(bucketFrames_) / audio::kSampleRateHz;
    bucketFrames_ = 0;

    const int64_t low = *std::min_element(bucketLows_.begin(), bucketLows_.begin() + bucketsFilled_);
    lowMs_.store(MsFromFrames(low), std::memory_order_relaxed);
    if (bucketsFilled_ < kBucketsToControl)
    {
        return;
    }
    const int64_t excess = low - marginFrames_;
    if (excess > settings_.backlogFrames)
    {
        if (bucketsFilled_ == kBuckets)
        {
            backlogToSkip_ = excess;
        }
        return;
    }
    drift_ = std::clamp(drift_ + kIntegralGain * static_cast<double>(excess) * bucketSeconds, -kMaxDrift, kMaxDrift);
    speed_ = std::clamp(kGain * static_cast<double>(excess) + drift_, -kMaxSpeed, kMaxSpeed);
    driftPpm_.store(static_cast<float>(drift_ * 1.0e6), std::memory_order_relaxed);
    speedPpm_.store(static_cast<float>(speed_ * 1.0e6), std::memory_order_relaxed);
}

void JitterBuffer::ForgetLevels()
{
    bucketsFilled_ = 0;
    nextBucket_ = 0;
    bucketLow_ = std::numeric_limits<int64_t>::max();
    bucketFrames_ = 0;
}

// Leaves out all before it. TryStart goes on when enough has come after it, faded in.
void JitterBuffer::JumpToBreak(uint64_t position)
{
    skippedFrames_.fetch_add(position - read_, std::memory_order_relaxed);
    read_ = position;
    if (playing_)
    {
        playing_ = false;
        ranDry_ = false;
        waitedFrames_ = 0;
        tailFrames_ = 0;
    }
    backlogToSkip_ = 0;
}

// Goes on from there, faded in. At least the margin must be left after it.
void JitterBuffer::SkipTo(uint64_t position)
{
    // The filter starts with what came just before, not with silence: that would be a step in the middle of the fade.
    constexpr size_t kBefore = audio::StereoResampler::kTaps;
    const uint64_t before = position - read_ >= kBefore ? position - kBefore : read_;
    std::array<float, kBefore * audio::kChannels> history;
    CopyFromRing(before, kBefore, history.data());
    resampler_.Reset(history.data());
    skippedFrames_.fetch_add(before - read_, std::memory_order_relaxed);
    read_ = before + kBefore;
    gain_ = 0.0f;
    ForgetLevels();
    speed_ = drift_;
}

} // namespace oxr::quest_audio
