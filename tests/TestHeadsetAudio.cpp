// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "HeadsetAudio.h"

#include <AudioFraming.h>

#include <spdlog/sinks/base_sink.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

using namespace oxrsys::headset_audio;
namespace runtime_socket = oxrsys::runtime_socket;

namespace
{

int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

bool Eventually(const std::function<bool()>& condition, std::chrono::seconds timeout = std::chrono::seconds(10))
{
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!condition())
    {
        if (std::chrono::steady_clock::now() > end)
        {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

// A listener on 127.0.0.1 with a free port, never the real one: a runtime may be streaming on this Mac.
runtime_socket::SocketHandle Listen(sockaddr_in& address)
{
    const runtime_socket::SocketHandle socket = runtime_socket::Create(AF_INET, SOCK_STREAM, 0);
    REQUIRE(runtime_socket::IsValid(socket));
    address = {};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(address);
    REQUIRE(bind(socket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    REQUIRE(listen(socket, 1) == 0);
    REQUIRE(getsockname(socket, reinterpret_cast<sockaddr*>(&address), &size) == 0);
    REQUIRE(address.sin_addr.s_addr == htonl(INADDR_LOOPBACK));
    return socket;
}

class Headset
{
public:
    explicit Headset(const sockaddr_in& address, int receiveBuffer = 0)
        : socket_(runtime_socket::Create(AF_INET, SOCK_STREAM, 0)), reader_(std::make_unique<oxr::audio::RecordReader>())
    {
        if (receiveBuffer > 0)
        {
            setsockopt(socket_, SOL_SOCKET, SO_RCVBUF, &receiveBuffer, sizeof(receiveBuffer));
        }
        REQUIRE(connect(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
        runtime_socket::SetNonBlocking(socket_, true);
    }
    ~Headset() { Close(); }

    void Close() { runtime_socket::Close(socket_); }

    struct Record
    {
        std::vector<float> samples;
        int64_t timeNs = 0;
    };

    // Takes what is there. False when the server has closed the connection.
    bool Receive()
    {
        uint8_t bytes[4096];
        for (;;)
        {
            const int received = runtime_socket::Receive(socket_, bytes, sizeof(bytes), 0);
            if (received <= 0)
            {
                return received < 0 && runtime_socket::IsInterruptedOrWouldBlock();
            }
            REQUIRE(reader_->Feed(bytes, static_cast<size_t>(received),
                                  [&](const float* samples, uint32_t frames, int64_t timeNs) {
                                      records.push_back({{samples, samples + 2 * frames}, timeNs});
                                  }));
        }
    }

    std::vector<Record> records;

private:
    runtime_socket::SocketHandle socket_;
    std::unique_ptr<oxr::audio::RecordReader> reader_;
};

struct Fixture
{
    explicit Fixture(bool muteMac = true, std::chrono::milliseconds logEvery = Server::kLogEvery)
    {
        const runtime_socket::SocketHandle listenSocket = Listen(address);
        server.Start(listenSocket, muteMac, logEvery);
    }

    // Hands over blocks as an audio thread would, until the condition holds.
    bool SubmitUntil(const std::function<bool()>& condition, uint32_t frames = 256, uint32_t rateHz = 48000)
    {
        const std::vector<float> block(2 * frames, 0.25f);
        return Eventually([&] {
            queue->Submit(block.data(), frames, 2, rateHz, NowNs());
            return condition();
        });
    }

    std::unique_ptr<CaptureQueue> queue = std::make_unique<CaptureQueue>();
    sockaddr_in address = {};
    Server server{*queue};
};

// The runtime's log, as long as this lives. Made before the server and gone after it, because its thread writes there.
class LogLines
{
public:
    LogLines() { spdlog::set_default_logger(std::make_shared<spdlog::logger>("test", sink_)); }
    ~LogLines() { spdlog::set_default_logger(before_); }

    // The lines that contain the text, in their order.
    std::vector<std::string> With(const std::string& text) const
    {
        std::vector<std::string> found = sink_->Lines();
        std::erase_if(found, [&](const std::string& line) { return line.find(text) == std::string::npos; });
        return found;
    }

private:
    class Sink : public spdlog::sinks::base_sink<std::mutex>
    {
    public:
        std::vector<std::string> Lines()
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            return lines_;
        }

    private:
        void sink_it_(const spdlog::details::log_msg& message) override
        {
            lines_.emplace_back(message.payload.data(), message.payload.size());
        }
        void flush_() override {}

        std::vector<std::string> lines_;
    };

    std::shared_ptr<spdlog::logger> before_ = spdlog::default_logger();
    std::shared_ptr<Sink> sink_ = std::make_shared<Sink>();
};

// A tone of 440 Hz that goes on from block to block, so that every block that is left out makes a jump.
struct Tone
{
    std::vector<float> Next(uint32_t frames)
    {
        std::vector<float> block(2 * frames);
        for (uint32_t frame = 0; frame < frames; ++frame, ++played)
        {
            block[2 * frame] = static_cast<float>(0.5 * std::sin(2.0 * std::numbers::pi * 440.0 * played / 48000.0));
            block[2 * frame + 1] = -block[2 * frame];
        }
        return block;
    }

    double played = 0.0;
};

void CheckNoClick(const std::vector<Headset::Record>& records)
{
    float largestStep = 0.0f;
    float previous = 0.0f;
    size_t changed = 0;
    for (const Headset::Record& record : records)
    {
        for (size_t frame = 0; frame < record.samples.size() / 2; ++frame)
        {
            const float left = record.samples[2 * frame];
            changed += record.samples[2 * frame + 1] == -left ? 0 : 1;
            largestStep = std::max(largestStep, std::abs(left - previous));
            previous = left;
        }
    }
    CHECK(changed == 0);
    // The steepest step of the tone (0.029) and that of going over from one end of it to the other in 120 frames.
    CHECK(largestStep < 0.029f + 1.0f / 120.0f);
    CHECK(largestStep > 0.028f);
}

} // namespace

// ─── Queue ───────────────────────────────────────────────────────────────────

TEST_CASE("Without headset_audio the application's functions do nothing", "[audio]")
{
    const std::vector<float> block(2 * 256, 0.25f);
    CHECK(oxrsysAudioState() == 0);
    CHECK(oxrsysAudioSubmit(block.data(), 256, 2, 48000) == 0);
    CHECK(ApplicationQueue().Front() == nullptr);
    CHECK(ApplicationQueue().DroppedFrames() == 0);
}

TEST_CASE("Sound is only taken while a headset listens", "[audio]")
{
    auto queue = std::make_unique<CaptureQueue>();
    const std::vector<float> block(2 * 256, 0.25f);
    queue->SetState(kEnabled);
    CHECK(queue->Submit(block.data(), 256, 2, 48000, 1) == kEnabled);
    CHECK(queue->Front() == nullptr);
    queue->SetState(kEnabled | kHeadsetListens | kMuteMac);
    CHECK(queue->Submit(block.data(), 256, 2, 48000, 1) == (kEnabled | kHeadsetListens | kMuteMac));
    CHECK(queue->Front() != nullptr);
}

TEST_CASE("Blocks keep their samples, rate and time", "[audio]")
{
    auto queue = std::make_unique<CaptureQueue>();
    queue->SetState(kEnabled | kHeadsetListens);
    std::vector<float> stereo(2 * 5000);
    for (size_t i = 0; i < stereo.size(); ++i)
    {
        stereo[i] = static_cast<float>(i);
    }
    queue->Submit(stereo.data(), 5000, 2, 48000, 1'000'000'000); // longer than a block
    uint32_t frames = 0;
    for (const uint32_t expected : {2048u, 2048u, 904u})
    {
        const CaptureQueue::Block* block = queue->Front();
        REQUIRE(block != nullptr);
        CHECK(block->frames == expected);
        CHECK(block->sampleRateHz == 48000);
        CHECK(block->captureNs == 1'000'000'000 + static_cast<int64_t>(frames) * 1'000'000'000 / 48000);
        CHECK(std::equal(block->samples.begin(), block->samples.begin() + 2 * expected, stereo.begin() + 2 * frames));
        frames += expected;
        queue->Pop();
    }
    CHECK(queue->Front() == nullptr);

    queue->Submit(stereo.data(), 3, 1, 44100, 5); // mono plays on both sides
    REQUIRE(queue->Front() != nullptr);
    CHECK(queue->Front()->frames == 3);
    CHECK(queue->Front()->sampleRateHz == 44100);
    const std::vector<float> both(queue->Front()->samples.begin(), queue->Front()->samples.begin() + 6);
    CHECK(both == std::vector<float>{0, 0, 1, 1, 2, 2});
}

TEST_CASE("A format that cannot be sent is refused, and the Mac keeps playing it", "[audio]")
{
    auto queue = std::make_unique<CaptureQueue>();
    queue->SetState(kEnabled | kHeadsetListens | kMuteMac);
    const std::vector<float> block(8 * 256, 0.25f);
    CHECK(queue->Submit(block.data(), 256, 6, 48000, 1) == (kEnabled | kHeadsetListens));
    CHECK(queue->Submit(block.data(), 256, 0, 48000, 1) == (kEnabled | kHeadsetListens));
    CHECK(queue->Submit(block.data(), 256, 2, 8000, 1) == (kEnabled | kHeadsetListens));
    CHECK(queue->Submit(block.data(), 256, 2, 384000, 1) == (kEnabled | kHeadsetListens));
    CHECK(queue->RefusedBlocks() == 4);
    queue->Submit(nullptr, 256, 2, 48000, 1);
    queue->Submit(block.data(), 0, 2, 48000, 1);
    CHECK(queue->Front() == nullptr);
}

TEST_CASE("A full queue drops the newest sound and never waits", "[audio]")
{
    auto queue = std::make_unique<CaptureQueue>();
    queue->SetState(kEnabled | kHeadsetListens);
    std::vector<float> block(2 * 256);
    for (int number = 0; number < 100; ++number)
    {
        std::fill(block.begin(), block.end(), static_cast<float>(number));
        queue->Submit(block.data(), 256, 2, 48000, number);
    }
    CHECK(queue->DroppedFrames() == (100 - CaptureQueue::kBlocks) * 256);
    for (size_t number = 0; number < CaptureQueue::kBlocks; ++number)
    {
        REQUIRE(queue->Front() != nullptr);
        CHECK(queue->Front()->captureNs == static_cast<int64_t>(number));
        CHECK(queue->Front()->samples[511] == static_cast<float>(number));
        queue->Pop();
    }
    CHECK(queue->Front() == nullptr);
}

TEST_CASE("The first block after sound that found no room says so", "[audio]")
{
    auto queue = std::make_unique<CaptureQueue>();
    queue->SetState(kEnabled | kHeadsetListens);
    const std::vector<float> block(2 * 256, 0.25f);
    for (size_t number = 0; number < CaptureQueue::kBlocks + 1; ++number)
    {
        queue->Submit(block.data(), 256, 2, 48000, 1);
    }
    REQUIRE(queue->DroppedFrames() == 256);
    while (const CaptureQueue::Block* waiting = queue->Front())
    {
        CHECK_FALSE(waiting->afterGap);
        queue->Pop();
    }
    for (const bool afterGap : {true, false})
    {
        queue->Submit(block.data(), 256, 2, 48000, 1);
        REQUIRE(queue->Front() != nullptr);
        CHECK(queue->Front()->afterGap == afterGap);
        queue->Pop();
    }
}

// ─── Server ──────────────────────────────────────────────────────────────────

TEST_CASE("The headset gets the application's blocks with their times", "[audio]")
{
    Fixture fixture;
    CHECK(fixture.server.Running());
    CHECK(fixture.queue->State() == kEnabled);
    CHECK_FALSE(fixture.server.HeadsetListens());

    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));

    std::map<int64_t, float> submitted;
    std::vector<float> block(2 * 512);
    REQUIRE(Eventually([&] {
        const float value = static_cast<float>(submitted.size()) / 4096.0f;
        for (size_t frame = 0; frame < 512; ++frame)
        {
            block[2 * frame] = value;
            block[2 * frame + 1] = -value;
        }
        const int64_t nowNs = NowNs();
        submitted[nowNs] = value;
        fixture.queue->Submit(block.data(), 512, 2, 48000, nowNs);
        REQUIRE(headset.Receive());
        return headset.records.size() >= 50;
    }));
    int64_t last = 0;
    for (const Headset::Record& record : headset.records)
    {
        REQUIRE(submitted.count(record.timeNs) == 1);
        CHECK(record.timeNs > last);
        last = record.timeNs;
        REQUIRE(record.samples.size() == 2 * 512);
        if (fixture.queue->DroppedFrames() == 0 && fixture.server.GetTotals().droppedBlocks == 0)
        {
            CHECK(record.samples[0] == submitted[record.timeNs]); // else the block after a gap begins with a fade
        }
        CHECK(record.samples[1023] == -submitted[record.timeNs]);
    }
    CHECK(fixture.server.GetTotals().sentFrames >= 50 * 512);
}

TEST_CASE("The Mac falls silent when the headset has taken a second of sound, not before", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    CHECK(fixture.queue->State() == (kEnabled | kHeadsetListens));

    uint64_t longestWithout = 0;
    REQUIRE(fixture.SubmitUntil([&] {
        REQUIRE(headset.Receive());
        const uint32_t state = fixture.queue->State();
        const uint64_t sent = fixture.server.GetTotals().sentFrames;
        longestWithout = std::max(longestWithout, sent);
        CHECK((sent >= 48000 || (state & kMuteMac) == 0)); // the state is the older one of the two
        return (state & kMuteMac) != 0;
    }));
    CHECK(longestWithout >= 48000);
    CHECK(fixture.queue->State() == (kEnabled | kHeadsetListens | kMuteMac));

    // The next connection has to show it again.
    headset.Close();
    REQUIRE(Eventually([&] { return fixture.queue->State() == kEnabled; }));
    Headset next(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    CHECK(fixture.queue->State() == (kEnabled | kHeadsetListens));
}

TEST_CASE("Muting the Mac is an option", "[audio]")
{
    Fixture fixture(false);
    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    REQUIRE(fixture.SubmitUntil([&] {
        REQUIRE(headset.Receive());
        return fixture.server.GetTotals().sentFrames > 60000;
    }));
    CHECK(fixture.queue->State() == (kEnabled | kHeadsetListens));
}

TEST_CASE("The Mac plays its sound again when the headset has gone, and it can come back", "[audio]")
{
    Fixture fixture;
    for (int round = 0; round < 3; ++round)
    {
        Headset headset(fixture.address);
        REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
        REQUIRE(fixture.SubmitUntil([&] {
            REQUIRE(headset.Receive());
            return !headset.records.empty();
        }));
        headset.Close();
        // Noticed even when the application is silent.
        REQUIRE(Eventually([&] { return fixture.queue->State() == kEnabled; }));
    }
}

TEST_CASE("A new headset connection takes over from one that hangs", "[audio]")
{
    Fixture fixture;
    Headset hanging(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    Headset fresh(fixture.address);
    CHECK(fixture.SubmitUntil([&] {
        REQUIRE(fresh.Receive());
        return !fresh.records.empty();
    }));
    CHECK(Eventually([&] { return !hanging.Receive(); }));
}

TEST_CASE("Sound from before the headset connected is not sent", "[audio]")
{
    Fixture fixture;
    const std::vector<float> block(2 * 256, 0.25f);
    fixture.queue->Submit(block.data(), 256, 2, 48000, NowNs());
    const int64_t connectNs = NowNs();
    Headset headset(fixture.address);
    REQUIRE(fixture.SubmitUntil([&] {
        REQUIRE(headset.Receive());
        return !headset.records.empty();
    }));
    CHECK(headset.records[0].timeNs >= connectNs);
}

TEST_CASE("A headset that reads nothing costs sound, not time", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address, 4096);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    // Submit never waits for the link: a thousand calls with a standing link take less than the sound that they hold.
    const std::vector<float> block(2 * 1024, 0.25f);
    const int64_t startNs = NowNs();
    for (int i = 0; i < 1000; ++i)
    {
        fixture.queue->Submit(block.data(), 1024, 2, 48000, NowNs());
    }
    CHECK(NowNs() - startNs < 5'000'000'000);
    CHECK(fixture.queue->DroppedFrames() > 0);
    // The connection ends, so that what has piled up in the link is not played late.
    CHECK(fixture.SubmitUntil([&] { return fixture.server.GetTotals().droppedBlocks > 0 ||
                                           !fixture.server.HeadsetListens(); }));
    CHECK(fixture.SubmitUntil([&] { return !fixture.server.HeadsetListens(); }));

    // The next connection works at once.
    Headset fresh(fixture.address);
    CHECK(fixture.SubmitUntil([&] {
        REQUIRE(fresh.Receive());
        return !fresh.records.empty();
    }));
}

TEST_CASE("Sound that the Mac leaves out makes no click", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    // Each third block has become too old and is left out: 256 frames are 2.3 periods of the tone.
    Tone tone;
    size_t sent = 0;
    for (int number = 0; number < 300; ++number)
    {
        const bool old = number % 3 == 2;
        const uint64_t droppedBefore = fixture.server.GetTotals().droppedBlocks;
        fixture.queue->Submit(tone.Next(256).data(), 256, 2, 48000, NowNs() - (old ? 1'000'000'000 : 0));
        sent += old ? 0 : 1;
        REQUIRE(Eventually([&] {
            REQUIRE(headset.Receive());
            return old ? fixture.server.GetTotals().droppedBlocks > droppedBefore : headset.records.size() == sent;
        }));
    }
    CheckNoClick(headset.records);
}

TEST_CASE("Sound that finds the queue full makes no click", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    Tone tone;
    for (int round = 0; round < 20; ++round)
    {
        // Faster than the server takes it: more than the queue holds, less than the link does.
        const uint64_t droppedBefore = fixture.queue->DroppedFrames();
        REQUIRE(Eventually([&] {
            std::vector<std::vector<float>> burst;
            for (size_t number = 0; number < 3 * CaptureQueue::kBlocks; ++number)
            {
                burst.push_back(tone.Next(128));
            }
            for (const std::vector<float>& block : burst)
            {
                fixture.queue->Submit(block.data(), 128, 2, 48000, NowNs());
            }
            REQUIRE(headset.Receive());
            return fixture.queue->DroppedFrames() > droppedBefore;
        }));
        // The sound after the gap.
        const uint64_t sentBefore = fixture.server.GetTotals().sentFrames;
        REQUIRE(Eventually([&] {
            fixture.queue->Submit(tone.Next(128).data(), 128, 2, 48000, NowNs());
            REQUIRE(headset.Receive());
            return fixture.server.GetTotals().sentFrames > sentBefore + CaptureQueue::kBlocks * 128;
        }));
    }
    REQUIRE(Eventually([&] {
        REQUIRE(headset.Receive());
        return headset.records.size() * 128 == fixture.server.GetTotals().sentFrames;
    }));
    CHECK(fixture.server.GetTotals().droppedBlocks == 0); // only the queue left sound out
    CheckNoClick(headset.records);
}

TEST_CASE("Sound that a standing link does not take makes no click", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address, 4096);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    Tone tone;
    for (int round = 0; round < 20; ++round)
    {
        // The headset reads nothing until some blocks have been left out. (Of so small a record macOS takes all or
        // nothing, so the connection stays.)
        const uint64_t droppedBefore = fixture.server.GetTotals().droppedBlocks;
        REQUIRE(Eventually([&] {
            fixture.queue->Submit(tone.Next(128).data(), 128, 2, 48000, NowNs());
            return fixture.server.GetTotals().droppedBlocks > droppedBefore + 2;
        }));
        const uint64_t sentBefore = fixture.server.GetTotals().sentFrames;
        REQUIRE(Eventually([&] {
            REQUIRE(headset.Receive());
            fixture.queue->Submit(tone.Next(128).data(), 128, 2, 48000, NowNs());
            return fixture.server.GetTotals().sentFrames > sentBefore + 10 * 128;
        }));
    }
    REQUIRE(Eventually([&] {
        REQUIRE(headset.Receive());
        return headset.records.size() * 128 == fixture.server.GetTotals().sentFrames;
    }));
    CHECK(fixture.queue->DroppedFrames() == 0); // only the link left sound out
    CheckNoClick(headset.records);
}

TEST_CASE("The log says how loud the sound was that the headset got", "[audio]")
{
    const LogLines log;
    Fixture fixture(true, std::chrono::milliseconds(50));
    // Silence with one sample in each block, the last one of all, on the right and below zero: half of full scale.
    std::vector<float> loud(2 * 256, 0.0f);
    loud.back() = -0.5f;
    const std::vector<float> silence(2 * 256, 0.0f);
    const std::string half = " s sent, peak -6.0 dBFS since the last line";
    const std::string none = " s sent, peak -inf dBFS since the last line";
    std::unique_ptr<Headset> headset;
    const auto submitUntil = [&](const std::vector<float>& block, const std::function<bool()>& condition) {
        return Eventually([&] {
            fixture.queue->Submit(block.data(), 256, 2, 48000, NowNs());
            REQUIRE(headset->Receive());
            return condition();
        });
    };
    const auto connect = [&] {
        headset = std::make_unique<Headset>(fixture.address);
        REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    };
    const auto closingLine = [&](size_t number) {
        headset->Close();
        REQUIRE(Eventually([&] { return log.With("headset disconnected").size() == number; }));
        return log.With("headset disconnected").back();
    };
    const auto endsWith = [](const std::string& line, const std::string& end) {
        INFO(line);
        CHECK(line.ends_with(end));
    };

    connect();
    REQUIRE(submitUntil(loud, [&] { return log.With(half).size() >= 2; }));
    // From here on only silence: the next line but one says so, for the loud sound is over.
    const size_t quiet = log.With(none).size();
    REQUIRE(submitUntil(silence, [&] { return log.With(none).size() >= quiet + 2; }));
    endsWith(closingLine(1), "peak -inf dBFS since the last line, -6.0 dBFS in all)");

    // Loud to its very end. The connection after it starts anew.
    connect();
    const uint64_t sentBefore = fixture.server.GetTotals().sentFrames;
    REQUIRE(submitUntil(loud, [&] { return fixture.server.GetTotals().sentFrames > sentBefore + 10 * 256; }));
    endsWith(closingLine(2), " -6.0 dBFS in all)");
    const size_t loudLines = log.With(half).size();
    const size_t quietAgain = log.With(none).size();
    connect();
    REQUIRE(submitUntil(silence, [&] { return log.With(none).size() >= quietAgain + 2; }));
    CHECK(log.With(half).size() == loudLines);
    endsWith(closingLine(3), "peak -inf dBFS since the last line, -inf dBFS in all)");
}

TEST_CASE("The loudness in the log leaves out what the headset did not get", "[audio]")
{
    const LogLines log;
    Fixture fixture(true, std::chrono::hours(1)); // so that only the closing line comes
    Headset headset(fixture.address, 4096);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    // Each block is 1 dB louder than the one before. So the last ones, which are left out, are louder than all that the
    // headset gets.
    float level = 1e-30f;
    const auto leftOut = [&](int64_t ageNs) {
        level *= 1.122f;
        const std::vector<float> block(2 * 128, level);
        const Server::Totals before = fixture.server.GetTotals();
        fixture.queue->Submit(block.data(), 128, 2, 48000, NowNs() - ageNs);
        REQUIRE(Eventually([&] {
            const Server::Totals now = fixture.server.GetTotals();
            return now.droppedBlocks + now.sentFrames > before.droppedBlocks + before.sentFrames;
        }));
        return fixture.server.GetTotals().droppedBlocks > before.droppedBlocks;
    };
    // The headset reads nothing until the link has not taken three in a row. (It can take one again in between.)
    for (int inARow = 0; inARow < 3;)
    {
        inARow = leftOut(0) ? inARow + 1 : 0;
        REQUIRE(level < 1e30f);
    }
    REQUIRE(leftOut(1'000'000'000)); // too old

    REQUIRE(Eventually([&] {
        REQUIRE(headset.Receive());
        return headset.records.size() * 128 == fixture.server.GetTotals().sentFrames;
    }));
    float loudest = 0.0f;
    for (const Headset::Record& record : headset.records)
    {
        loudest = std::max(loudest, *std::ranges::max_element(record.samples));
    }
    REQUIRE(loudest > 0.0f);
    REQUIRE(loudest < level / 1.5f); // four blocks louder
    headset.Close();
    REQUIRE(Eventually([&] { return !log.With("headset disconnected").empty(); }));
    const std::string line = log.With("headset disconnected").back();
    INFO(line);
    CHECK(line.ends_with(fmt::format("peak {0:.1f} dBFS since the last line, {0:.1f} dBFS in all)",
                                     20.0f * std::log10(loudest))));
    STATIC_CHECK(Server::kLogEvery == std::chrono::seconds(10));
}

TEST_CASE("Stopping ends at once, also with a headset that reads nothing", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address, 4096);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    const std::vector<float> block(2 * 1024, 0.25f);
    for (int i = 0; i < 64; ++i)
    {
        fixture.queue->Submit(block.data(), 1024, 2, 48000, NowNs());
    }
    const int64_t startNs = NowNs();
    fixture.server.Stop();
    CHECK(NowNs() - startNs < 2'000'000'000);
    CHECK_FALSE(fixture.server.Running());
    CHECK(fixture.queue->State() == 0);
    CHECK(Eventually([&] { return !headset.Receive(); }));
    // The port is closed, and stopping twice is harmless.
    fixture.server.Stop();
    const runtime_socket::SocketHandle late = runtime_socket::Create(AF_INET, SOCK_STREAM, 0);
    CHECK(connect(late, reinterpret_cast<const sockaddr*>(&fixture.address), sizeof(fixture.address)) != 0);
    close(late);
}

TEST_CASE("44.1 kHz arrives as 48 kHz without gaps", "[audio]")
{
    Fixture fixture;
    Headset headset(fixture.address);
    REQUIRE(Eventually([&] { return fixture.server.HeadsetListens(); }));
    std::vector<float> block(2 * 441);
    uint64_t frame = 0;
    size_t sent = 0;
    size_t got = 0;
    for (int number = 0; number < 100; ++number)
    {
        for (size_t i = 0; i < 441; ++i, ++frame)
        {
            const double phase = 2.0 * std::numbers::pi * 441.0 * static_cast<double>(frame) / 44100.0;
            block[2 * i] = block[2 * i + 1] = static_cast<float>(0.5 * std::sin(phase));
        }
        fixture.queue->Submit(block.data(), 441, 2, 44100, NowNs());
        ++sent;
        // One at a time: a late machine must not make this test drop old blocks.
        REQUIRE(Eventually([&] {
            REQUIRE(headset.Receive());
            return headset.records.size() == sent || fixture.server.GetTotals().droppedBlocks > 0;
        }));
    }
    if (fixture.server.GetTotals().droppedBlocks > 0)
    {
        SKIP("this Mac was too busy: a block became old before it was sent");
    }
    std::vector<float> left;
    for (const Headset::Record& record : headset.records)
    {
        got += record.samples.size() / 2;
        for (size_t i = 0; i < record.samples.size(); i += 2)
        {
            left.push_back(record.samples[i]);
        }
    }
    CHECK(got >= 47999);
    CHECK(got <= 48001);
    float largestStep = 0.0f;
    float loudest = 0.0f;
    for (size_t i = 200; i < left.size(); ++i)
    {
        largestStep = std::max(largestStep, std::abs(left[i] - left[i - 1]));
        loudest = std::max(loudest, std::abs(left[i]));
    }
    CHECK(largestStep < 0.0291f); // 0.5 * 2 pi * 441 / 48000 = 0.0289
    CHECK(loudest > 0.498f);
    CHECK(loudest < 0.502f);
}
