// SPDX-License-Identifier: MPL-2.0

#pragma once

#include "Protocol.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

// The records of the audio stream (docs/protocol.md, Audio Stream): TcpRecordHeader with type Audio, TcpAudioHeader,
// then interleaved samples. The stream has one format only, 48 kHz stereo Float32; the server converts before it sends.
namespace oxr::audio
{

inline constexpr uint32_t kSampleRateHz = 48000;
inline constexpr uint32_t kChannels = 2;
inline constexpr size_t kBytesPerFrame = kChannels * sizeof(float);
// Longest record (171 ms). Unity's usual mix blocks are 256 to 1024 frames.
inline constexpr uint32_t kMaxRecordFrames = 8192;
inline constexpr size_t kHeaderBytes = sizeof(protocol::TcpRecordHeader) + sizeof(protocol::TcpAudioHeader);
inline constexpr size_t kMaxPayloadBytes = sizeof(protocol::TcpAudioHeader) + kMaxRecordFrames * kBytesPerFrame;

inline std::array<uint8_t, kHeaderBytes> MakeRecordHeader(uint32_t frames, int64_t presentationTimeNs)
{
    protocol::TcpAudioHeader audio = {};
    audio.presentationTimeNs = presentationTimeNs;
    audio.frameCount = frames;
    audio.payloadSize = static_cast<uint32_t>(frames * kBytesPerFrame);
    protocol::TcpRecordHeader record = {};
    record.type = protocol::TcpRecordType::Audio;
    record.payloadSize = static_cast<uint32_t>(sizeof(audio)) + audio.payloadSize;

    std::array<uint8_t, kHeaderBytes> bytes;
    std::memcpy(bytes.data(), &record, sizeof(record));
    std::memcpy(bytes.data() + sizeof(record), &audio, sizeof(audio));
    return bytes;
}

// payloadSize is the TcpRecordHeader's: both sizes must agree with the number of frames.
inline bool IsValidAudioHeader(const protocol::TcpAudioHeader& audio, uint32_t payloadSize)
{
    return audio.format == static_cast<uint16_t>(protocol::AudioSampleFormat::Float32) &&
           audio.channels == kChannels && audio.sampleRateHz == kSampleRateHz && audio.frameCount >= 1 &&
           audio.frameCount <= kMaxRecordFrames && audio.payloadSize == audio.frameCount * kBytesPerFrame &&
           payloadSize == sizeof(audio) + audio.payloadSize;
}

// Takes the stream apart, in whatever pieces the socket delivers it.
class RecordReader
{
public:
    // Calls onAudio(samples, frames, presentationTimeNs) for every complete audio record. Records of other types are
    // skipped. False: the bytes are not this framing or not this format. Nothing that follows can be trusted then, so
    // the connection has to be closed; Feed stays false until Reset.
    template <typename OnAudio>
    bool Feed(const uint8_t* data, size_t size, OnAudio&& onAudio)
    {
        while (size > 0 && !broken_)
        {
            const size_t taken = std::min(size, wanted_ - have_);
            if (!skipping_)
            {
                std::memcpy(buffer_.data() + have_, data, taken);
            }
            have_ += taken;
            data += taken;
            size -= taken;
            if (have_ == wanted_)
            {
                EndPart(onAudio);
            }
        }
        return !broken_;
    }

    void Reset()
    {
        ExpectHeader();
        broken_ = false;
    }

private:
    template <typename OnAudio>
    void EndPart(OnAudio&& onAudio)
    {
        if (inPayload_)
        {
            if (!skipping_)
            {
                protocol::TcpAudioHeader audio;
                std::memcpy(&audio, buffer_.data(), sizeof(audio));
                if (!IsValidAudioHeader(audio, static_cast<uint32_t>(wanted_)))
                {
                    broken_ = true;
                    return;
                }
                onAudio(reinterpret_cast<const float*>(buffer_.data() + sizeof(audio)), audio.frameCount,
                        audio.presentationTimeNs);
            }
            ExpectHeader();
            return;
        }

        protocol::TcpRecordHeader record;
        std::memcpy(&record, buffer_.data(), sizeof(record));
        const bool isAudio = record.type == protocol::TcpRecordType::Audio;
        if (record.magic != protocol::TCP_RECORD_MAGIC || record.version != protocol::TCP_RECORD_VERSION ||
            record.payloadSize > (isAudio ? kMaxPayloadBytes : protocol::TCP_MAX_RECORD_PAYLOAD) ||
            (isAudio && record.payloadSize < sizeof(protocol::TcpAudioHeader)))
        {
            broken_ = true;
            return;
        }
        if (record.payloadSize == 0)
        {
            ExpectHeader();
            return;
        }
        inPayload_ = true;
        skipping_ = !isAudio;
        have_ = 0;
        wanted_ = record.payloadSize;
    }

    void ExpectHeader()
    {
        inPayload_ = false;
        skipping_ = false;
        have_ = 0;
        wanted_ = sizeof(protocol::TcpRecordHeader);
    }

    alignas(8) std::array<uint8_t, kMaxPayloadBytes> buffer_;
    size_t have_ = 0;
    size_t wanted_ = sizeof(protocol::TcpRecordHeader);
    bool inPayload_ = false;
    bool skipping_ = false;
    bool broken_ = false;
};

} // namespace oxr::audio
