// SPDX-License-Identifier: MPL-2.0
// headset_audio in real time, for the tests of the sound together with something else: the runtime's sending side, an
// application's audio thread that hands over sound, and a headset that takes it, all on 127.0.0.1 at a free port. The
// tests of the sound alone are in TestHeadsetAudio.cpp.

#pragma once

#include <catch2/catch_test_macros.hpp>

#include "HeadsetAudio.h"

#include <AudioFraming.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

namespace sound_test
{

using Clock = std::chrono::steady_clock;
namespace runtime_socket = oxrsys::runtime_socket;

inline int64_t Ns(Clock::time_point time)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
}

struct Result
{
    uint64_t handedOver = 0; // frames that the application gave
    uint64_t received = 0;   // frames that the headset got
    uint64_t wrong = 0;      // of them, frames that are not the application's next one
    uint64_t dropped = 0;    // blocks that the runtime left out, and frames that found no room
    bool readable = true;    // the headset could read every record
    std::vector<int64_t> times; // when the application handed over each record's first frame

    // Frames that the headset got and that were handed over in this time.
    uint64_t Between(Clock::time_point from, Clock::time_point to) const
    {
        uint64_t frames = 0;
        for (const int64_t time : times)
        {
            frames += time >= Ns(from) && time < Ns(to) ? kBlockFrames : 0;
        }
        return frames;
    }

    static constexpr uint32_t kBlockFrames = 512; // 10.7 ms, one record each
};

class Sound
{
public:
    // Returns when the headset listens and the application plays.
    Sound()
    {
        const runtime_socket::SocketHandle listenSocket = runtime_socket::Create(AF_INET, SOCK_STREAM, 0);
        REQUIRE(runtime_socket::IsValid(listenSocket));
        sockaddr_in address = {};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t size = sizeof(address);
        REQUIRE(bind(listenSocket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
        REQUIRE(listen(listenSocket, 1) == 0);
        REQUIRE(getsockname(listenSocket, reinterpret_cast<sockaddr*>(&address), &size) == 0);
        server_.Start(listenSocket, true);

        headsetSocket_ = runtime_socket::Create(AF_INET, SOCK_STREAM, 0);
        REQUIRE(connect(headsetSocket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
        const auto end = Clock::now() + std::chrono::seconds(10);
        while (!server_.HeadsetListens() && Clock::now() < end)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        REQUIRE(server_.HeadsetListens());
        headset_ = std::thread([this] { Take(); });
        application_ = std::thread([this] { Play(); });
    }
    ~Sound() { End(); }
    Sound(const Sound&) = delete;
    Sound& operator=(const Sound&) = delete;

    // The application's audio thread stands still, and goes on later with its next sample.
    void Hold(bool on) { held_.store(on); }

    // The application stops, the headset takes what is left, and everything ends.
    Result End()
    {
        if (application_.joinable())
        {
            stop_.store(true);
            application_.join();
            const auto end = Clock::now() + std::chrono::seconds(2);
            while (received_.load() < result_.handedOver && Clock::now() < end)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            result_.dropped = server_.GetTotals().droppedBlocks + queue_->DroppedFrames();
        }
        server_.Stop(); // closes the connection, which ends the headset's thread
        if (headset_.joinable())
        {
            headset_.join();
        }
        runtime_socket::Close(headsetSocket_);
        result_.received = received_.load();
        return result_;
    }

private:
    // The sound says which frame it is: a sawtooth, the right channel the left one's opposite. Not 0 for any frame.
    static float Sample(uint64_t frame) { return static_cast<float>(frame % 4096 + 1) / 8192.0f; }

    void Play()
    {
        std::vector<float> block(2 * Result::kBlockFrames);
        constexpr std::chrono::nanoseconds kBlockTime(Result::kBlockFrames * 1'000'000'000ll / 48'000);
        auto next = Clock::now();
        uint64_t frame = 0;
        while (!stop_.load())
        {
            if (held_.load())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                next = Clock::now();
                continue;
            }
            for (uint32_t i = 0; i < Result::kBlockFrames; ++i, ++frame)
            {
                block[2 * i] = Sample(frame);
                block[2 * i + 1] = -block[2 * i];
            }
            queue_->Submit(block.data(), Result::kBlockFrames, 2, 48'000, Ns(Clock::now()));
            result_.handedOver = frame;
            next += kBlockTime;
            std::this_thread::sleep_until(next);
        }
    }

    void Take()
    {
        oxr::audio::RecordReader reader;
        uint8_t bytes[4096];
        uint64_t expected = 0;
        for (;;)
        {
            const int size = runtime_socket::Receive(headsetSocket_, bytes, sizeof(bytes), 0);
            if (size < 0 && runtime_socket::IsInterruptedOrWouldBlock())
            {
                continue;
            }
            if (size <= 0)
            {
                return;
            }
            result_.readable = reader.Feed(bytes, static_cast<size_t>(size),
                                           [&](const float* samples, uint32_t frames, int64_t timeNs) {
                                               result_.times.push_back(timeNs);
                                               for (uint32_t i = 0; i < frames; ++i, ++expected)
                                               {
                                                   result_.wrong += samples[2 * i] != Sample(expected) ||
                                                                    samples[2 * i + 1] != -samples[2 * i];
                                               }
                                               received_.fetch_add(frames);
                                           }) &&
                               result_.readable;
        }
    }

    std::unique_ptr<oxrsys::headset_audio::CaptureQueue> queue_ = std::make_unique<oxrsys::headset_audio::CaptureQueue>();
    oxrsys::headset_audio::Server server_{*queue_};
    runtime_socket::SocketHandle headsetSocket_ = runtime_socket::InvalidSocket;
    std::atomic<bool> stop_{false};
    std::atomic<bool> held_{false};
    std::atomic<uint64_t> received_{0};
    Result result_; // handedOver: the application's thread; readable, wrong and times: the headset's; the rest: End
    std::thread headset_;
    std::thread application_;
};

inline void CheckWhole(const Result& sound)
{
    CHECK(sound.readable);
    CHECK(sound.dropped == 0);
    CHECK(sound.handedOver > 0);
    CHECK(sound.received == sound.handedOver);
    CHECK(sound.wrong == 0);
}

} // namespace sound_test
