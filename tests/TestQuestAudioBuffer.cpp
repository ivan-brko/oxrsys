// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "QuestAudioBuffer.h"
#include "QuestAudioRetry.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <thread>
#include <vector>

using oxr::audio::StereoResampler;
using oxr::quest_audio::BufferSettings;
using oxr::quest_audio::BufferStats;
using oxr::quest_audio::FramesFromMs;
using oxr::quest_audio::JitterBuffer;

namespace
{

constexpr double kRate = 48000.0;

float Tone(double frame, double hz)
{
    return static_cast<float>(0.5 * std::sin(2.0 * std::numbers::pi * hz * frame / kRate));
}

// The Mac mixes blocks at its audio clock, they come late by some time, and the Quest reads bursts at its own clock.
// Time is the Quest's, in seconds.
class Link
{
public:
    double driftPpm = 0.0;       // the Mac's clock runs so much faster than the Quest's
    size_t blockFrames = 1024;
    size_t burstFrames = 96;
    double transportS = 0.0015;
    double jitterS = 0.002;      // each block comes up to so much later
    double toneHz = 0.0;         // 0: a constant 0.25, so that every gap shows
    double latencySumS = 0.0;
    uint64_t latencyReads = 0;
    double latencyMaxS = 0.0;
    std::vector<float> played;   // left channel
    bool keepPlayed = false;
    uint64_t gapFrames = 0;      // played below 0.2 with the constant, once playing has begun
    float largestStep = 0.0f;    // between two played frames
    std::unique_ptr<JitterBuffer> buffer = std::make_unique<JitterBuffer>();

    // The next block that the Mac mixes comes so much later than it would.
    void DelayNextBlock(double seconds) { delayNextS_ = seconds; }

    // stallAt: the blocks mixed from then on, for stallS, all come at its end.
    void Run(double seconds, double stallAtS = -1.0, double stallS = 0.0)
    {
        const double end = now_ + seconds;
        const double stallStart = now_ + stallAtS;
        std::vector<float> out(burstFrames * 2);
        while (now_ < end)
        {
            while (nextBlockS_ <= now_ + 0.5)
            {
                std::uniform_real_distribution<double> late(0.0, jitterS);
                double arrival = nextBlockS_ + transportS + late(random_) + delayNextS_;
                delayNextS_ = 0.0;
                if (stallAtS >= 0.0 && nextBlockS_ >= stallStart && nextBlockS_ < stallStart + stallS)
                {
                    arrival = stallStart + stallS;
                }
                if (!macSilent)
                {
                    onTheWay_.push_back({std::max(arrival, lastArrivalS_), nextBlockS_, mixedFrames_});
                    lastArrivalS_ = onTheWay_.back().arrivalS;
                }
                mixedFrames_ += blockFrames;
                nextBlockS_ += static_cast<double>(blockFrames) / (kRate * (1.0 + driftPpm * 1.0e-6));
            }
            while (!onTheWay_.empty() && onTheWay_.front().arrivalS <= now_)
            {
                Deliver(onTheWay_.front());
                onTheWay_.pop_front();
            }
            buffer->Read(out.data(), burstFrames);
            NotePlayed(out);
            now_ += static_cast<double>(burstFrames) / kRate;
        }
        CHECK(wrongRight_ == 0); // the right channel is the negative left one
    }

    double MeanLatencyMs() const { return latencySumS / static_cast<double>(latencyReads) * 1000.0; }
    void ForgetLatency()
    {
        latencySumS = 0.0;
        latencyReads = 0;
        latencyMaxS = 0.0;
        gapFrames = 0;
        largestStep = 0.0f;
    }
    bool macSilent = false; // the Mac sends nothing that it mixes from now + 0.5 s on

private:
    struct Block
    {
        double arrivalS;
        double mixedS;
        uint64_t firstFrame;
    };

    void Deliver(const Block& block)
    {
        std::vector<float> samples(blockFrames * 2);
        for (size_t frame = 0; frame < blockFrames; ++frame)
        {
            const float value =
                toneHz > 0.0 ? Tone(static_cast<double>(block.firstFrame + frame), toneHz) : 0.25f;
            samples[2 * frame] = value;
            samples[2 * frame + 1] = -value;
        }
        buffer->Write(samples.data(), blockFrames, static_cast<int64_t>((block.mixedS + 10.0) * 1.0e9));
    }

    void NotePlayed(const std::vector<float>& out)
    {
        for (size_t frame = 0; frame < burstFrames; ++frame)
        {
            const float left = out[2 * frame];
            wrongRight_ += out[2 * frame + 1] == -left ? 0 : 1;
            begun_ = begun_ || left > 0.2f;
            gapFrames += toneHz == 0.0 && begun_ && left < 0.2f ? 1 : 0;
            largestStep = std::max(largestStep, std::abs(left - previous_));
            previous_ = left;
            if (keepPlayed)
            {
                played.push_back(left);
            }
        }
        if (const int64_t captureNs = buffer->LastPlayedCaptureNs(); captureNs != 0)
        {
            const double latencyS = now_ + static_cast<double>(burstFrames) / kRate -
                                    (static_cast<double>(captureNs) * 1.0e-9 - 10.0);
            latencySumS += latencyS;
            latencyMaxS = std::max(latencyMaxS, latencyS);
            ++latencyReads;
        }
    }

    std::mt19937 random_{1};
    std::deque<Block> onTheWay_;
    double now_ = 0.0;
    double nextBlockS_ = 0.0;
    double lastArrivalS_ = 0.0;
    double delayNextS_ = 0.0;
    uint64_t mixedFrames_ = 0;
    uint64_t wrongRight_ = 0;
    bool begun_ = false;
    float previous_ = 0.0f;
};

double SineError(const std::vector<float>& played, size_t from, size_t frames, double radiansPerFrame)
{
    // Least-squares fit of a sine of that frequency: what is left over is what the playing added.
    double ss = 0.0, cc = 0.0, sc = 0.0, sy = 0.0, cy = 0.0, yy = 0.0;
    for (size_t i = 0; i < frames; ++i)
    {
        const double s = std::sin(radiansPerFrame * static_cast<double>(i));
        const double c = std::cos(radiansPerFrame * static_cast<double>(i));
        const double y = played[from + i];
        ss += s * s; cc += c * c; sc += s * c; sy += s * y; cy += c * y; yy += y * y;
    }
    const double det = ss * cc - sc * sc;
    const double a = (sy * cc - cy * sc) / det;
    const double b = (cy * ss - sy * sc) / det;
    return std::sqrt(std::max(0.0, yy - a * sy - b * cy) / yy);
}

} // namespace

// ─── Resampler ───────────────────────────────────────────────────────────────

TEST_CASE("The resampler keeps a constant, a delay and the number of frames", "[audio]")
{
    auto resampler = std::make_unique<StereoResampler>();
    std::vector<float> in(2 * 1000, 0.5f);
    std::vector<float> out(2 * 1000);
    REQUIRE(resampler->InputFramesFor(1000, 1.0) == 1000);
    resampler->Process(in.data(), 1000, out.data(), 1000, 1.0);
    CHECK(std::abs(out[2 * 999] - 0.5f) < 1.0e-5f);

    // One sample comes out kDelayFrames later, whole at step 1.
    resampler->Reset();
    std::fill(in.begin(), in.end(), 0.0f);
    in[2 * 10] = 1.0f;
    in[2 * 20 + 1] = -1.0f;
    resampler->Process(in.data(), 1000, out.data(), 1000, 1.0);
    for (size_t frame = 0; frame < 1000; ++frame)
    {
        CHECK(std::abs(out[2 * frame] - (frame == 10 + StereoResampler::kDelayFrames ? 1.0f : 0.0f)) < 1.0e-5f);
        CHECK(std::abs(out[2 * frame + 1] + (frame == 20 + StereoResampler::kDelayFrames ? 1.0f : 0.0f)) < 1.0e-5f);
    }
}

TEST_CASE("The resampler goes on after given frames without a step", "[audio]")
{
    auto resampler = std::make_unique<StereoResampler>();
    const std::vector<float> before(2 * StereoResampler::kTaps, 0.5f);
    const std::vector<float> in(2 * 10, 0.5f);
    std::vector<float> out(2 * 10);
    resampler->Reset(before.data());
    resampler->Process(in.data(), 10, out.data(), 10, 1.0);
    for (const float sample : out)
    {
        CHECK(std::abs(sample - 0.5f) < 1.0e-5f);
    }
}

TEST_CASE("The resampler takes exactly the input it announces, at any speed", "[audio]")
{
    std::mt19937 random(3);
    for (const double step : {1.0, 0.995, 1.005, 1.0002, 0.91875, 2.0})
    {
        auto resampler = std::make_unique<StereoResampler>(step);
        std::vector<float> in(2 * StereoResampler::kMaxInputFrames, 0.25f);
        std::vector<float> out(2 * 1000);
        uint64_t taken = 0;
        uint64_t given = 0;
        for (int call = 0; call < 5000; ++call)
        {
            const size_t frames = 1 + random() % 256;
            const size_t needed = resampler->InputFramesFor(frames, step);
            // The opposite question: that input is enough for these frames, and one less is not.
            CHECK(resampler->OutputFramesFrom(needed, step) >= frames);
            if (needed > 0)
            {
                CHECK(resampler->OutputFramesFrom(needed - 1, step) < frames);
            }
            resampler->Process(in.data(), needed, out.data(), frames, step);
            taken += needed;
            given += frames;
        }
        CHECK(std::abs(static_cast<double>(taken) - static_cast<double>(given) * step) < 1.5);
        CHECK(std::abs(out[0] - 0.25f) < 1.0e-5f);
    }
}

TEST_CASE("The resampler passes every input frame on, at any rate", "[audio]")
{
    std::mt19937 random(5);
    for (const double inputHz : {16000.0, 22050.0, 44100.0, 88200.0, 96000.0, 192000.0})
    {
        const double step = inputHz / 48000.0;
        auto resampler = std::make_unique<StereoResampler>(step);
        const std::vector<float> in(2 * StereoResampler::kMaxInputFrames, 0.25f);
        std::vector<float> out(2 * 8192);
        uint64_t taken = 0;
        uint64_t given = 0;
        size_t frames = 0;
        for (int call = 0; call < 3000; ++call)
        {
            const size_t block = 1 + random() % StereoResampler::kMaxInputFrames;
            frames = resampler->OutputFramesUsingUp(block, step);
            REQUIRE(frames <= 8192);
            resampler->Process(in.data(), block, out.data(), frames, step);
            taken += block;
            given += frames;
        }
        CAPTURE(inputHz, taken, given);
        CHECK(std::abs(static_cast<double>(given) * step - static_cast<double>(taken)) < step + 1.0);
        CHECK(std::abs(out[0] - 0.25f) < 1.0e-4f);
    }
}

TEST_CASE("The resampler is clean from bass to 15 kHz, also from 44.1 and 96 kHz", "[audio]")
{
    struct Case
    {
        double inputHz;
        double speed;
    };
    for (const Case test : {Case{48000.0, 1.0}, Case{48000.0, 1.003}, Case{44100.0, 1.0}, Case{96000.0, 1.0}})
    {
        for (const double hz : {100.0, 1000.0, 7000.0, 15000.0})
        {
            const double step = test.inputHz / 48000.0 * test.speed;
            auto resampler = std::make_unique<StereoResampler>(step);
            std::vector<float> in(2 * StereoResampler::kMaxInputFrames);
            std::vector<float> out(2 * 256);
            std::vector<float> all;
            uint64_t inputFrame = 0;
            while (all.size() < 24000)
            {
                const size_t needed = resampler->InputFramesFor(256, step);
                for (size_t frame = 0; frame < needed; ++frame, ++inputFrame)
                {
                    in[2 * frame] = in[2 * frame + 1] = static_cast<float>(
                        0.5 * std::sin(2.0 * std::numbers::pi * hz * static_cast<double>(inputFrame) / test.inputHz));
                }
                resampler->Process(in.data(), needed, out.data(), 256, step);
                for (size_t frame = 0; frame < 256; ++frame)
                {
                    all.push_back(out[2 * frame]);
                }
            }
            const double perFrame = 2.0 * std::numbers::pi * hz * test.speed / 48000.0;
            const double error = SineError(all, 4000, 16000, perFrame);
            const float loudest = *std::max_element(all.begin() + 4000, all.end());
            CAPTURE(test.inputHz, test.speed, hz, error, loudest);
            CHECK(error < 0.002); // -54 dB
            CHECK(loudest > 0.49f);
            CHECK(loudest < 0.51f);
        }
    }
}

// ─── Level and drift ─────────────────────────────────────────────────────────

TEST_CASE("Ten minutes of a drifting clock: no gap, and the level stays", "[audio][drift]")
{
    for (const double driftPpm : {-200.0, 0.0, 200.0})
    {
        for (const size_t block : {size_t{256}, size_t{512}, size_t{1024}})
        {
            Link link;
            link.driftPpm = driftPpm;
            link.blockFrames = block;
            link.Run(30.0);
            const BufferStats early = link.buffer->Stats();
            link.ForgetLatency();
            link.Run(570.0);
            const BufferStats stats = link.buffer->Stats();
            CAPTURE(driftPpm, block, stats.driftPpm, stats.speedPpm, stats.lowMs, link.MeanLatencyMs());
            CHECK(stats.underruns == 0);
            CHECK(stats.backlogSkips == 0);
            CHECK(stats.droppedFrames == 0);
            CHECK(link.gapFrames == 0);
            CHECK(stats.silentFrames == early.silentFrames);
            CHECK(stats.marginMs == 10.0f);
            CHECK(std::abs(stats.driftPpm - driftPpm) < 60.0);
            CHECK(std::abs(stats.lowMs - stats.marginMs) < 4.0f);
            // From mixing to the end of the burst that has it, whatever the block size: the way (1.5 ms), the largest
            // jitter (2 ms), the margin (10 ms) and the burst (2 ms).
            CHECK(std::abs(link.MeanLatencyMs() - 15.5) < 1.0);
            CHECK(link.latencyMaxS * 1000.0 < 18.0);
        }
    }
}

TEST_CASE("Without the drift control the same ten minutes would run dry", "[audio][drift]")
{
    // The control for the test above: 200 ppm are 120 ms in ten minutes, more than the buffer holds at rest.
    const double lost = 200.0e-6 * 600.0 * kRate;
    CHECK(lost > static_cast<double>(FramesFromMs(100)));
}

TEST_CASE("A tone comes through with a drift, without clicks", "[audio][drift]")
{
    Link link;
    link.driftPpm = 150.0;
    link.toneHz = 1000.0;
    link.Run(60.0);
    link.ForgetLatency();
    link.keepPlayed = true;
    link.Run(20.0);
    // The steepest step of a 1 kHz tone of 0.5 is 0.065 per frame.
    CHECK(link.largestStep < 0.067f);
    // In 100 ms the speed hardly changes: what is played is a sine near 1 kHz.
    double best = 1.0;
    for (double hz = 999.0; hz <= 1001.5; hz += 0.05)
    {
        best = std::min(best, SineError(link.played, 480000, 4800, 2.0 * std::numbers::pi * hz / kRate));
    }
    CHECK(best < 0.01);
}

// ─── Underrun, stall, pause ──────────────────────────────────────────────────

TEST_CASE("A late block is one short gap, and the next as late one is none", "[audio][underrun]")
{
    Link link;
    link.Run(20.0);
    REQUIRE(link.buffer->Stats().underruns == 0);

    link.DelayNextBlock(0.025);
    link.Run(10.0);
    const BufferStats once = link.buffer->Stats();
    CHECK(once.underruns == 1);
    CHECK(once.marginMs > 20.0f); // 25 ms late, less the up to 2 ms of jitter that other blocks have
    CHECK(once.marginMs <= 30.0f);
    CHECK(link.gapFrames > 0);
    CHECK(link.gapFrames < static_cast<uint64_t>(FramesFromMs(40)));

    link.ForgetLatency();
    link.DelayNextBlock(0.022);
    link.Run(10.0);
    CHECK(link.buffer->Stats().underruns == 1);
    CHECK(link.gapFrames == 0);
    // With the largest margin too the sound stays within its bound.
    CHECK(link.latencyMaxS < 0.030 + 0.0055 + 0.004);
}

TEST_CASE("Pauses that no allowed margin covers do not raise it", "[audio][underrun]")
{
    // 50 ms every 2 s for ten minutes. Each makes a gap anyway; the sound in between must not be 20 ms later for it.
    Link link;
    link.Run(10.0);
    REQUIRE(link.buffer->Stats().underruns == 0);
    link.ForgetLatency();
    float highestMarginMs = 0.0f;
    for (int pause = 0; pause < 300; ++pause)
    {
        link.Run(2.0, 1.0, 0.050);
        highestMarginMs = std::max(highestMarginMs, link.buffer->Stats().marginMs);
    }
    CAPTURE(link.MeanLatencyMs());
    CHECK(link.buffer->Stats().underruns >= 250);
    CHECK(highestMarginMs == 10.0f);
    // The newest block at the end of a pause is itself up to a block late (21.3 ms, 10.7 on average), and the control
    // needs longer than 2 s to take that back.
    CHECK(link.MeanLatencyMs() < 15.5 + 10.7 + 0.5);
}

TEST_CASE("Pauses that the margin does cover raise it, and it stays", "[audio][underrun]")
{
    // 25 ms every 2 s for ten minutes.
    Link link;
    link.Run(10.0);
    for (int pause = 0; pause < 30; ++pause)
    {
        link.Run(2.0, 1.0, 0.025);
    }
    const BufferStats early = link.buffer->Stats();
    CHECK(early.underruns >= 1);
    CHECK(early.underruns <= 6);
    link.ForgetLatency();
    for (int pause = 0; pause < 270; ++pause)
    {
        link.Run(2.0, 1.0, 0.025);
    }
    const BufferStats stats = link.buffer->Stats();
    CAPTURE(early.underruns, stats.underruns, stats.marginMs);
    CHECK(stats.marginMs > 15.0f);
    CHECK(stats.marginMs <= 30.0f);
    CHECK(stats.underruns <= early.underruns + 2);
}

TEST_CASE("One late block: the margin comes down again, a millisecond in five minutes", "[audio][underrun]")
{
    Link link;
    link.burstFrames = 240; // for the speed of the test
    link.Run(10.0);
    link.DelayNextBlock(0.025);
    link.Run(20.0);
    const float raisedMs = link.buffer->Stats().marginMs;
    REQUIRE(raisedMs > 20.0f);
    REQUIRE(raisedMs < 26.0f);
    link.Run(600.0);
    CHECK(link.buffer->Stats().marginMs <= raisedMs - 1.9f);
    CHECK(link.buffer->Stats().marginMs >= raisedMs - 2.1f);
    link.Run(15 * 300.0);
    CHECK(link.buffer->Stats().marginMs == 10.0f);
    CHECK(link.buffer->Stats().underruns == 1);
    link.ForgetLatency();
    link.Run(10.0);
    // As without a late block, and the burst is 3 ms longer.
    CHECK(std::abs(link.MeanLatencyMs() - 18.5) < 1.0);
}

TEST_CASE("Rare pauses that the margin covers make a gap only once or twice in an hour", "[audio][underrun]")
{
    // 25 ms, at random times, on average every 100 s.
    for (const uint32_t seed : {1u, 2u, 3u})
    {
        std::mt19937 random(seed);
        std::exponential_distribution<double> wait(1.0 / 100.0);
        Link link;
        link.burstFrames = 240;
        link.Run(10.0);
        link.ForgetLatency();
        int pauses = 0;
        for (double left = 3600.0; left > 0.0; ++pauses)
        {
            const double next = std::min(left, 0.5 + wait(random));
            link.Run(next);
            link.DelayNextBlock(0.025);
            left -= next;
        }
        const BufferStats stats = link.buffer->Stats();
        CAPTURE(seed, pauses, stats.underruns, stats.marginMs, link.MeanLatencyMs());
        CHECK(pauses > 20);
        CHECK(stats.underruns >= 1);
        CHECK(stats.underruns <= 3);
    }
}

TEST_CASE("The gap of an underrun fades: no click", "[audio][underrun]")
{
    Link link;
    link.Run(5.0);
    link.ForgetLatency();
    link.Run(5.0, 2.0, 0.080);
    CHECK(link.buffer->Stats().underruns >= 1);
    CHECK(link.gapFrames > 0);
    // From 0.25 to 0 in 120 frames.
    CHECK(link.largestStep < 0.25f / 100.0f);
}

TEST_CASE("After a long stall the backlog is skipped, not played late", "[audio][underrun]")
{
    Link link;
    link.Run(10.0);
    link.Run(5.0, 1.0, 0.400); // more than the buffer holds comes at once
    const BufferStats stats = link.buffer->Stats();
    CHECK(stats.marginMs == 10.0f); // no margin helps against this: it stays small
    link.ForgetLatency();
    link.Run(5.0);
    CAPTURE(link.MeanLatencyMs());
    CHECK(link.MeanLatencyMs() < 21.4 + 10.0 + 3.0 + 6.0);
    CHECK(link.gapFrames == 0);
    CHECK(link.buffer->Stats().underruns == stats.underruns);
}

TEST_CASE("Sound that was left out for a full buffer makes no click", "[audio][underrun]")
{
    // After a stall more comes at once than the buffer holds (341 ms), so frames are missing in the middle of the tone.
    for (const double stallS : {0.4, 0.6, 1.0, 3.0})
    {
        for (const double toneHz : {440.0, 0.0})
        {
            Link link;
            link.toneHz = toneHz;
            link.Run(5.0);
            link.ForgetLatency();
            link.Run(1.0 + stallS + 1.0, 1.0, stallS);
            const BufferStats stats = link.buffer->Stats();
            CAPTURE(stallS, toneHz, stats.droppedFrames, link.largestStep);
            CHECK(stats.droppedFrames > 0);
            // The steepest step of the tone (0.029) and that of a fade (0.5 in 120 frames).
            CHECK(link.largestStep < (toneHz > 0.0 ? 0.029f + 0.0045f : 0.0025f));
            // A second later nothing old is heard: at most the 18 ms without a stall, and the up to 21.3 ms by which
            // the newest block at its end was late.
            link.ForgetLatency();
            link.Run(2.0);
            CHECK(link.latencyMaxS * 1000.0 < 18.0 + 21.4);
        }
    }
}

TEST_CASE("Sound that comes back while the last one still fades cuts nothing off", "[audio][underrun]")
{
    // The late blocks come at each time within the 2.5 ms fade, and some before and after it.
    const std::vector<float> block(2 * 512, 0.25f);
    std::vector<float> out(2 * 24);
    int within = 0;
    for (int wait = 0; wait < 10; ++wait)
    {
        auto buffer = std::make_unique<JitterBuffer>();
        float previous = 0.0f;
        float largestStep = 0.0f;
        const auto read = [&] {
            buffer->Read(out.data(), 24); // half a millisecond
            for (size_t frame = 0; frame < 24; ++frame)
            {
                largestStep = std::max(largestStep, std::abs(out[2 * frame] - previous));
                previous = out[2 * frame];
            }
        };
        const auto write = [&](int blocks) {
            for (int number = 0; number < blocks; ++number)
            {
                buffer->Write(block.data(), 512, 1);
            }
        };
        write(2);
        for (int round = 0; round < 1000; ++round)
        {
            read();
            write((round + 1) * 24 / 512 - round * 24 / 512);
        }
        REQUIRE(previous > 0.24f);
        while (buffer->Stats().underruns == 0)
        {
            read();
        }
        for (int more = 0; more < wait; ++more)
        {
            read();
        }
        within += previous > 0.0f ? 1 : 0;
        write(4);
        for (int more = 0; more < 40; ++more)
        {
            read();
        }
        CAPTURE(wait, largestStep);
        CHECK(previous > 0.24f);
        CHECK(largestStep < 0.25f / 100.0f);
    }
    CHECK(within >= 3);
}

TEST_CASE("When sound is missing further on, what is left before it fades out and is not played", "[audio][underrun]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    const std::vector<float> block(2 * 1024, 0.25f);
    std::vector<float> out(2 * 256);
    for (int round = 0; round < 100; ++round)
    {
        buffer->Write(block.data(), 1024, 1);
        for (int read = 0; read < 4; ++read)
        {
            buffer->Read(out.data(), 256);
        }
    }
    REQUIRE(out[2 * 255] > 0.24f);
    // The device stands still for a second, and the ring overflows.
    for (int number = 0; number < 47; ++number)
    {
        buffer->Write(block.data(), 1024, 1);
    }
    REQUIRE(buffer->Stats().droppedFrames > 0);
    buffer->Read(out.data(), 256);
    float previous = 0.25f;
    for (size_t frame = 0; frame < 256; ++frame)
    {
        CHECK(std::abs(out[2 * frame] - previous) < 0.25f / 100.0f);
        previous = out[2 * frame];
    }
    CHECK(previous == 0.0f); // 5 ms, not the third of a second that the ring holds
    CHECK(buffer->Stats().skippedFrames > 14 * 1024);
}

TEST_CASE("The sound comes up slowly at a connection and after a long stop, and at once after a gap", "[audio]")
{
    // From silence to 90 % of full volume, in ms.
    const auto rise = [](Link& link, double seconds) {
        link.played.clear();
        link.keepPlayed = true;
        link.Run(seconds);
        link.keepPlayed = false;
        const auto loud = std::find_if(link.played.rbegin(), link.played.rend(), [](float s) { return s < 0.225f; });
        const auto quiet = std::find_if(loud, link.played.rend(), [](float s) { return s == 0.0f; });
        return static_cast<double>(quiet - loud) / 48.0;
    };
    Link link;
    CHECK(std::abs(rise(link, 3.0) - 450.0) < 25.0);
    // Of the ramp, and of the 2.5 ms fade that runs at its foot.
    CHECK(link.largestStep < 2.1f * 0.25f / 24000.0f);

    link.DelayNextBlock(0.025);
    CHECK(rise(link, 3.0) < 5.0);

    link.macSilent = true;
    link.Run(0.8);
    link.macSilent = false;
    CHECK(rise(link, 3.0) < 5.0);

    link.macSilent = true;
    link.Run(1.6);
    link.macSilent = false;
    CHECK(std::abs(rise(link, 3.0) - 450.0) < 25.0);

    // A new connection, with the same buffer.
    link.buffer->Reset();
    CHECK(std::abs(rise(link, 3.0) - 450.0) < 25.0);
}

TEST_CASE("A backlog without an underrun is skipped within two seconds", "[audio][underrun]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    const std::vector<float> block(2 * 1024, 0.25f);
    std::vector<float> out(2 * 256);
    const auto run = [&](int rounds) {
        for (int round = 0; round < rounds; ++round)
        {
            buffer->Write(block.data(), 1024, 1);
            for (int read = 0; read < 4; ++read)
            {
                buffer->Read(out.data(), 256);
            }
        }
    };
    run(100);
    REQUIRE(buffer->Stats().backlogSkips == 0);
    for (int extra = 0; extra < 4; ++extra)
    {
        buffer->Write(block.data(), 1024, 1); // 85 ms too much
    }
    run(94); // 2 s
    const BufferStats stats = buffer->Stats();
    CHECK(stats.backlogSkips == 1);
    CHECK(stats.underruns == 0);
    CHECK(std::abs(stats.lowMs - 10.0f) < 3.0f);
}

TEST_CASE("The app pauses its sound: silence, and no old sound when it goes on", "[audio][underrun]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    const std::vector<float> old(2 * 512, 0.25f);
    const std::vector<float> fresh(2 * 512, 0.5f);
    std::vector<float> out(2 * 512);
    // Too little to start with stays in the buffer.
    buffer->Write(old.data(), 512, 1);
    for (int read = 0; read < 100; ++read)
    {
        buffer->Read(out.data(), 512);
        CHECK(*std::max_element(out.begin(), out.end()) == 0.0f);
    }
    bool heard = false;
    for (int read = 0; read < 100; ++read)
    {
        buffer->Write(fresh.data(), 512, 1);
        buffer->Read(out.data(), 512);
        for (size_t frame = 1; frame < 512; ++frame)
        {
            heard = heard || out[2 * frame] > 0.49f;
            // Fading in, or at 0.5: never a plateau at the old 0.25.
            CHECK_FALSE((std::abs(out[2 * frame] - 0.25f) < 0.001f && out[2 * frame] == out[2 * frame - 2]));
        }
    }
    CHECK(heard);
    CHECK(buffer->Stats().marginMs == 10.0f);
}

TEST_CASE("A pause of a second is silence and does not raise the margin", "[audio][underrun]")
{
    Link link;
    link.Run(10.0);
    link.macSilent = true;
    link.Run(3.0);
    link.macSilent = false;
    link.Run(10.0);
    const BufferStats stats = link.buffer->Stats();
    CHECK(stats.underruns == 1);
    CHECK(stats.marginMs == 10.0f);
    link.ForgetLatency();
    link.Run(5.0);
    CHECK(link.gapFrames == 0);
    CHECK(link.MeanLatencyMs() < 21.4 + 10.0 + 3.0 + 6.0);
}

TEST_CASE("Muting fades out and back in", "[audio]")
{
    Link link;
    link.Run(5.0);
    link.ForgetLatency();
    link.buffer->SetMuted(true);
    link.keepPlayed = true;
    link.Run(1.0);
    CHECK(link.played.back() == 0.0f);
    link.buffer->SetMuted(false);
    link.Run(1.0);
    CHECK(link.played.back() == 0.25f);
    CHECK(link.largestStep < 0.25f / 100.0f);
    CHECK(link.buffer->Stats().underruns == 0);
}

TEST_CASE("Nothing in the samples can reach the ear louder than full scale", "[audio]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    std::vector<float> bad(2 * 1024);
    for (size_t i = 0; i < bad.size(); ++i)
    {
        const float values[] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                                -std::numeric_limits<float>::infinity(), 1.0e30f, -1.0e30f, 3.0f};
        bad[i] = values[(i * 7) % 6];
    }
    std::vector<float> out(2 * 1024);
    for (int round = 0; round < 50; ++round)
    {
        buffer->Write(bad.data(), 1024, 1);
        buffer->Read(out.data(), 1024);
        for (const float sample : out)
        {
            REQUIRE(std::isfinite(sample));
            REQUIRE(std::abs(sample) <= 1.0f);
        }
    }
}

TEST_CASE("The buffer takes no more than it holds, and starts anew after Reset", "[audio]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    const std::vector<float> block(2 * 1024, 0.25f);
    for (int round = 0; round < 40; ++round)
    {
        buffer->Write(block.data(), 1024, 1);
    }
    CHECK(buffer->Stats().droppedFrames == 24 * 1024);
    // What it holds is old, and the sound that would follow on it is missing: silence until new sound comes.
    std::vector<float> out(2 * 256);
    float loudest = 0.0f;
    for (int read = 0; read < 1000; ++read)
    {
        buffer->Read(out.data(), 256);
        loudest = std::max(loudest, *std::max_element(out.begin(), out.end()));
    }
    CHECK(loudest == 0.0f);
    CHECK(buffer->Stats().skippedFrames == 16 * 1024);
    CHECK(buffer->Stats().underruns == 0);

    buffer->Reset();
    const BufferStats stats = buffer->Stats();
    CHECK(stats.underruns == 0);
    CHECK(stats.droppedFrames == 0);
    CHECK(buffer->LastPlayedCaptureNs() == 0);
    buffer->Write(block.data(), 1024, 1);
    for (int round = 0; round < 25; ++round) // 0.53 s: the ramp, and the first block's wait
    {
        buffer->Write(block.data(), 1024, 1);
        for (int read = 0; read < 4; ++read)
        {
            buffer->Read(out.data(), 256);
        }
    }
    CHECK(out[2 * 255] == 0.25f);
}

TEST_CASE("The waits between tries are 1, 2, 4 and then always 5 s", "[audio]")
{
    using namespace std::chrono_literals;
    std::chrono::milliseconds wait{0};
    for (const std::chrono::milliseconds expected : {1000ms, 2000ms, 4000ms, 5000ms, 5000ms, 5000ms})
    {
        wait = oxr::quest_audio::NextRetry(wait);
        CHECK(wait == expected);
    }
}

TEST_CASE("Writing and reading at the same time from two threads", "[audio]")
{
    auto buffer = std::make_unique<JitterBuffer>();
    constexpr int kBlocks = 20000;
    std::atomic<bool> done{false};
    std::thread network([&] {
        std::vector<float> block(2 * 256);
        for (int number = 0; number < kBlocks; ++number)
        {
            std::fill(block.begin(), block.end(), 0.25f);
            buffer->Write(block.data(), 256, number);
            if (number % 8 == 0)
            {
                std::this_thread::yield();
            }
        }
        done.store(true);
    });
    std::vector<float> out(2 * 96);
    uint64_t wrong = 0;
    while (!done.load())
    {
        buffer->Read(out.data(), 96);
        for (const float sample : out)
        {
            wrong += sample < -1.0e-5f || sample > 0.2501f ? 1 : 0;
        }
    }
    network.join();
    CHECK(wrong == 0);
}
