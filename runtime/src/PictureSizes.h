// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>

// How large the pictures of the last second were, for the end of the log line "StreamingServer: encode ...".
//
// The encoder keeps an average (bitrate_mbps) and lets single pictures be many times larger: a key frame, the first
// pictures of a movement after a still view. A large one takes longer to send and to decode, so it can come too late for
// its refresh although every average looks fine. Counted are the pictures that were sent whole, with all their NAL units,
// without transport headers. 1 KB = 1000 bytes, as in Mbit/s.
namespace oxrsys::picture_sizes
{

struct Summary
{
    size_t pictures = 0;
    size_t keyframes = 0;
    uint32_t minBytes = 0;
    uint32_t medianBytes = 0;
    uint32_t p90Bytes = 0;
    uint32_t maxBytes = 0;
    uint32_t maxOrdinaryBytes = 0; // the largest one that is no key frame
};

// Written by the video send thread, read once a second by the thread that writes the log line. No allocation.
class Window
{
public:
    // More than four seconds at 120 Hz; beyond that the oldest are overwritten.
    static constexpr size_t kCapacity = 512;

    void Add(size_t bytes, bool keyframe)
    {
        const uint32_t size = static_cast<uint32_t>(std::min<size_t>(bytes, UINT32_MAX));
        std::lock_guard<std::mutex> lock(mutex_);
        sizes_[added_ % kCapacity] = size;
        keyframe_[added_ % kCapacity] = keyframe;
        ++added_;
    }

    // The pictures since the last call.
    Summary Consume()
    {
        std::array<uint32_t, kCapacity> sizes;
        Summary summary;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            summary.pictures = std::min(added_, kCapacity);
            for (size_t i = 0; i < summary.pictures; ++i)
            {
                sizes[i] = sizes_[i];
                if (keyframe_[i])
                {
                    ++summary.keyframes;
                }
                else
                {
                    summary.maxOrdinaryBytes = std::max(summary.maxOrdinaryBytes, sizes_[i]);
                }
            }
            added_ = 0;
        }
        if (summary.pictures == 0)
        {
            return summary;
        }
        std::sort(sizes.begin(), sizes.begin() + summary.pictures);
        // Nearest rank: the smallest size that at least this many percent of the pictures do not exceed.
        const auto rank = [&](size_t percent) { return sizes[(summary.pictures * percent + 99) / 100 - 1]; };
        summary.minBytes = sizes[0];
        summary.medianBytes = rank(50);
        summary.p90Bytes = rank(90);
        summary.maxBytes = sizes[summary.pictures - 1];
        return summary;
    }

private:
    std::mutex mutex_;
    std::array<uint32_t, kCapacity> sizes_ = {};
    std::array<bool, kCapacity> keyframe_ = {};
    size_t added_ = 0;
};

// Goes at the very end of the line: scripts read the words before it by their names. It begins with a space and repeats
// none of those names.
inline std::string Describe(const Summary& summary)
{
    char text[160];
    std::snprintf(text, sizeof(text), " pic_kb(min/med/p90/max=%.1f/%.1f/%.1f/%.1f) pics=%zu keys=%zu nokey_max=%.1f",
                  summary.minBytes / 1000.0, summary.medianBytes / 1000.0, summary.p90Bytes / 1000.0,
                  summary.maxBytes / 1000.0, summary.pictures, summary.keyframes, summary.maxOrdinaryBytes / 1000.0);
    return text;
}

} // namespace oxrsys::picture_sizes
