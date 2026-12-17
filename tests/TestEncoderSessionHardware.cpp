// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "EncoderSessionHardware.h"

#include <optional>
#include <string>
#include <vector>

using oxrsys::encoder_hardware::IsLowLatencyEncoderId;
using oxrsys::encoder_hardware::SessionIsHardware;

namespace
{
// What VTCopyVideoEncoderList marks IsHardwareAccelerated for HEVC on Apple silicon (macOS 26.6, M3 Pro).
const std::vector<std::string> kHevcHardware = {"com.apple.videotoolbox.videoencoder.ave.hevc"};
const std::vector<std::string> kNone = {};
const std::string kRtvc = "com.apple.videotoolbox.videoencoder.hevc.rtvc";
} // namespace

TEST_CASE("Without low-latency rate control only UsingHardwareAcceleratedVideoEncoder counts", "[encoder][hardware]")
{
    CHECK(SessionIsHardware(true, "com.apple.videotoolbox.videoencoder.ave.hevc", kHevcHardware, false));
    CHECK(SessionIsHardware(true, "", kNone, false));
    // As before: no answer, or no, is software, whatever the ID.
    CHECK_FALSE(SessionIsHardware(std::nullopt, kRtvc, kHevcHardware, false));
    CHECK_FALSE(SessionIsHardware(false, "com.apple.videotoolbox.videoencoder.ave.hevc", kHevcHardware, false));
}

TEST_CASE("A low-latency rtvc session counts as hardware when the list has a hardware encoder", "[encoder][hardware]")
{
    // The case upstream reverted for (03ffbdf): rtvc does not answer the property.
    CHECK(SessionIsHardware(std::nullopt, kRtvc, kHevcHardware, true));
    CHECK(SessionIsHardware(false, kRtvc, kHevcHardware, true));
    CHECK(SessionIsHardware(std::nullopt, "com.apple.videotoolbox.videoencoder.h264.rtvc",
                            {"com.apple.videotoolbox.videoencoder.ave.avc"}, true));
    // A hardware encoder of the list, by its ID.
    CHECK(SessionIsHardware(std::nullopt, "com.apple.videotoolbox.videoencoder.ave.hevc", kHevcHardware, true));
}

TEST_CASE("A low-latency session is software without a listed hardware encoder or with a software ID",
          "[encoder][hardware]")
{
    // Under Rosetta the list has no hardware HEVC encoder: rtvc then is not taken for hardware.
    CHECK_FALSE(SessionIsHardware(std::nullopt, kRtvc, kNone, true));
    CHECK_FALSE(SessionIsHardware(std::nullopt, "com.apple.videotoolbox.videoencoder.hevc.vcp", kHevcHardware, true));
    CHECK_FALSE(SessionIsHardware(false, "com.apple.videotoolbox.videoencoder.h264", kHevcHardware, true));
    CHECK_FALSE(SessionIsHardware(std::nullopt, "", kHevcHardware, true));
}

TEST_CASE("Low-latency encoder IDs end in .rtvc", "[encoder][hardware]")
{
    CHECK(IsLowLatencyEncoderId(kRtvc));
    CHECK(IsLowLatencyEncoderId("com.apple.videotoolbox.videoencoder.h264.rtvc"));
    CHECK_FALSE(IsLowLatencyEncoderId(".rtvc"));
    CHECK_FALSE(IsLowLatencyEncoderId("com.apple.videotoolbox.videoencoder.rtvc.hevc"));
    CHECK_FALSE(IsLowLatencyEncoderId("com.apple.videotoolbox.videoencoder.ave.hevc"));
    CHECK_FALSE(IsLowLatencyEncoderId(""));
}
