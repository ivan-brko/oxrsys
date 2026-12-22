// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <AudioFraming.h>

#include <algorithm>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <vector>

using namespace oxr;

namespace
{

struct Received
{
    std::vector<float> samples;
    uint32_t frames = 0;
    int64_t timeNs = 0;
};

using Bytes = std::vector<uint8_t>;

Bytes AudioRecord(uint32_t frames, int64_t timeNs, float first)
{
    std::vector<float> samples(frames * audio::kChannels);
    for (size_t i = 0; i < samples.size(); ++i)
    {
        samples[i] = first + static_cast<float>(i);
    }
    const auto header = audio::MakeRecordHeader(frames, timeNs);
    Bytes bytes(header.begin(), header.end());
    const auto* payload = reinterpret_cast<const uint8_t*>(samples.data());
    bytes.insert(bytes.end(), payload, payload + samples.size() * sizeof(float));
    return bytes;
}

Bytes OtherRecord(protocol::TcpRecordType type, uint32_t payload)
{
    protocol::TcpRecordHeader record = {};
    record.type = type;
    record.payloadSize = payload;
    Bytes bytes(sizeof(record) + payload, 0xA5);
    std::memcpy(bytes.data(), &record, sizeof(record));
    return bytes;
}

bool Feed(audio::RecordReader& reader, const Bytes& bytes, size_t piece, std::vector<Received>& received)
{
    for (size_t at = 0; at < bytes.size(); at += piece)
    {
        // A copy of exactly these bytes, so that a sanitizer sees any read beyond them.
        const Bytes part(bytes.begin() + at, bytes.begin() + std::min(bytes.size(), at + piece));
        if (!reader.Feed(part.data(), part.size(), [&](const float* samples, uint32_t frames, int64_t timeNs) {
                received.push_back({{samples, samples + frames * audio::kChannels}, frames, timeNs});
            }))
        {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE("Audio records have the documented header", "[audio]")
{
    const Bytes bytes = AudioRecord(256, 1234567890123, 0.0f);
    REQUIRE(bytes.size() == 12 + 24 + 256 * 8);
    protocol::TcpRecordHeader record;
    std::memcpy(&record, bytes.data(), sizeof(record));
    CHECK(record.magic == protocol::TCP_RECORD_MAGIC);
    CHECK(record.version == protocol::TCP_RECORD_VERSION);
    CHECK(record.type == protocol::TcpRecordType::Audio);
    CHECK(record.payloadSize == 24 + 256 * 8);
    protocol::TcpAudioHeader header;
    std::memcpy(&header, bytes.data() + sizeof(record), sizeof(header));
    CHECK(header.format == static_cast<uint16_t>(protocol::AudioSampleFormat::Float32));
    CHECK(header.channels == 2);
    CHECK(header.sampleRateHz == 48000);
    CHECK(header.presentationTimeNs == 1234567890123);
    CHECK(header.frameCount == 256);
    CHECK(header.payloadSize == 256 * 8);
}

TEST_CASE("Audio records are read however the socket splits them", "[audio]")
{
    Bytes stream;
    const auto append = [&](const Bytes& bytes) { stream.insert(stream.end(), bytes.begin(), bytes.end()); };
    append(AudioRecord(3, 100, 1.0f));
    append(OtherRecord(protocol::TcpRecordType::Spatial, 50)); // not ours: skipped
    append(OtherRecord(protocol::TcpRecordType::Disconnect, 0));
    append(AudioRecord(1, 200, 50.0f));
    append(AudioRecord(16, 300, 100.0f));

    for (size_t piece = 1; piece <= stream.size(); ++piece)
    {
        auto reader = std::make_unique<audio::RecordReader>();
        std::vector<Received> received;
        REQUIRE(Feed(*reader, stream, piece, received));
        REQUIRE(received.size() == 3);
        CHECK(received[0].timeNs == 100);
        CHECK(received[0].samples == std::vector<float>{1, 2, 3, 4, 5, 6});
        CHECK(received[1].timeNs == 200);
        CHECK(received[1].samples == std::vector<float>{50, 51});
        CHECK(received[2].frames == 16);
        CHECK(received[2].samples.back() == 131.0f);
    }
}

TEST_CASE("The longest audio record fits, a longer one is refused", "[audio]")
{
    auto reader = std::make_unique<audio::RecordReader>();
    std::vector<Received> received;
    CHECK(Feed(*reader, AudioRecord(audio::kMaxRecordFrames, 1, 0.0f), 4096, received));
    REQUIRE(received.size() == 1);
    CHECK(received[0].frames == audio::kMaxRecordFrames);
    CHECK_FALSE(Feed(*reader, AudioRecord(audio::kMaxRecordFrames + 1, 1, 0.0f), 4096, received));
    CHECK(received.size() == 1);
}

TEST_CASE("Malformed audio records end the stream", "[audio]")
{
    const auto changed = [](const std::function<void(protocol::TcpRecordHeader&, protocol::TcpAudioHeader&)>& change) {
        Bytes bytes = AudioRecord(8, 1, 0.0f);
        protocol::TcpRecordHeader record;
        protocol::TcpAudioHeader header;
        std::memcpy(&record, bytes.data(), sizeof(record));
        std::memcpy(&header, bytes.data() + sizeof(record), sizeof(header));
        change(record, header);
        std::memcpy(bytes.data(), &record, sizeof(record));
        std::memcpy(bytes.data() + sizeof(record), &header, sizeof(header));
        return bytes;
    };
    using R = protocol::TcpRecordHeader&;
    using A = protocol::TcpAudioHeader&;
    const std::vector<Bytes> malformed = {
        changed([](R r, A) { r.magic ^= 1; }),
        changed([](R r, A) { r.version += 1; }),
        changed([](R r, A) { r.payloadSize = 0; }),
        changed([](R r, A) { r.payloadSize = 23; }),
        changed([](R r, A) { r.payloadSize -= 8; }),
        changed([](R r, A) { r.payloadSize = 0xFFFFFFFF; }),
        changed([](R, A a) { a.format = 0; }),
        changed([](R, A a) { a.format = 7; }),
        changed([](R, A a) { a.channels = 1; }),
        changed([](R, A a) { a.channels = 0; }),
        changed([](R, A a) { a.sampleRateHz = 44100; }),
        changed([](R, A a) { a.frameCount = 0; }),
        changed([](R, A a) { a.frameCount = 9; }),
        changed([](R, A a) { a.frameCount = 8 + (1u << 29); }), // the same payload size in 32 bits
        changed([](R, A a) { a.payloadSize = 0; }),
    };
    for (size_t i = 0; i < malformed.size(); ++i)
    {
        CAPTURE(i);
        auto reader = std::make_unique<audio::RecordReader>();
        std::vector<Received> received;
        CHECK_FALSE(Feed(*reader, malformed[i], 7, received));
        CHECK(received.empty());
        // It stays refused, whatever follows, until the next connection.
        CHECK_FALSE(Feed(*reader, AudioRecord(8, 1, 0.0f), 100, received));
        reader->Reset();
        CHECK(Feed(*reader, AudioRecord(8, 1, 0.0f), 100, received));
        CHECK(received.size() == 1);
    }

    // Another type with an impossible size is refused too, instead of skipping for ever.
    Bytes other = OtherRecord(protocol::TcpRecordType::Spatial, 0);
    const uint32_t size = protocol::TCP_MAX_RECORD_PAYLOAD + 1;
    std::memcpy(other.data() + offsetof(protocol::TcpRecordHeader, payloadSize), &size, sizeof(size));
    auto reader = std::make_unique<audio::RecordReader>();
    std::vector<Received> received;
    CHECK_FALSE(Feed(*reader, other, 100, received));
}

TEST_CASE("Random bytes and random damage never get past the header check", "[audio]")
{
    std::mt19937 random(7);
    auto reader = std::make_unique<audio::RecordReader>();
    for (int round = 0; round < 20000; ++round)
    {
        Bytes bytes = AudioRecord(1 + random() % 64, 1, 0.0f);
        const size_t damaged = random() % 4;
        for (size_t i = 0; i < damaged; ++i)
        {
            bytes[random() % audio::kHeaderBytes] = static_cast<uint8_t>(random());
        }
        std::vector<Received> received;
        Feed(*reader, bytes, 1 + random() % 100, received);
        for (const Received& record : received)
        {
            CHECK(record.frames >= 1);
            CHECK(record.frames <= audio::kMaxRecordFrames);
        }
        reader->Reset();
    }
}
