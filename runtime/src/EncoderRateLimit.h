// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <cstdint>

// The rate given to the hardware encoder is at most what makes an average picture a tenth of its raw size (1.5 bytes a pixel).
// The driver reported "CVE/SEB buffer write full!" and then hung on 256x128 pictures at a rate that allowed them more bytes
// than their pixels have. It never acts on a real stream: at 3040x1680 and 90 pictures a second the limit is 551 Mbit/s and the
// highest setting 200. It limits the average, not one picture, and an application that draws slower than fps gets larger ones.
namespace oxrsys::encoder_rate
{
struct Limited
{
    uint32_t bitrateMbps = 0; // for the encoder
    int minQp = 0;            // likewise, encoder_min_qp or more
    bool acts = false;
};

inline constexpr int kMinQpWhenLimited = 18;

inline Limited Limit(uint32_t bitrateMbps, int minQp, uint32_t width, uint32_t height, uint32_t fps)
{
    const uint64_t bitsPerSecond = uint64_t{width} * height * 3 / 2 * std::max(fps, 1u) * 8 / 10;
    const uint64_t mostMbps = std::max<uint64_t>(bitsPerSecond / 1'000'000, 1); // whole Mbit/s, so 1 for very small sizes
    if (bitrateMbps <= mostMbps)
    {
        return {bitrateMbps, minQp, false};
    }
    // Only here a floor of our own: where the limit does not act, the picture stays exactly as it was set up.
    return {static_cast<uint32_t>(mostMbps), std::max(minQp, kMinQpWhenLimited), true};
}
} // namespace oxrsys::encoder_rate
