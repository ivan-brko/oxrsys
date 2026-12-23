// SPDX-License-Identifier: MPL-2.0
//
// keyframe_interval_sec as VideoToolbox's two limits, for the in-process session and the helper's alike.

#pragma once

#include <cstdint>
#include <limits>

namespace oxrsys::encoder_keyframes
{

struct Limits
{
    int32_t pictures = 0;  // kVTCompressionPropertyKey_MaxKeyFrameInterval
    double seconds = 0.0;  // kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration
};

// 0 s: the encoder makes no key picture by itself after the first, only when it is told to. For the seconds 0 means "no
// limit", but for the pictures it means "the encoder chooses" (VTCompressionProperties.h), so that limit is one that no
// session reaches (207 days at 120 Hz). VideoToolbox stays free to add one where it finds that more efficient; the test
// with the real encoder shows whether it does.
inline constexpr Limits LimitsFor(uint32_t intervalSec, uint32_t fps)
{
    if (intervalSec == 0)
    {
        return {std::numeric_limits<int32_t>::max(), 0.0};
    }
    return {static_cast<int32_t>(intervalSec * (fps > 0 ? fps : 1)), static_cast<double>(intervalSec)};
}

} // namespace oxrsys::encoder_keyframes
