// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "QuestVideoPackets.h"

using namespace oxr;

namespace
{

protocol::VideoPacketHeader Packet(uint16_t packetIndex, uint16_t totalPackets, uint8_t flags = 0)
{
    protocol::VideoPacketHeader header = {};
    header.packetIndex = packetIndex;
    header.totalPackets = totalPackets;
    header.flags = static_cast<uint8_t>(protocol::VIDEO_FLAG_STEREO | flags);
    return header;
}

} // namespace

TEST_CASE("Quest video data packets must fit the frame being reassembled", "[quest][video]")
{
    REQUIRE(quest_video::IsPacketInFrame(Packet(0, 1), 1));
    REQUIRE(quest_video::IsPacketInFrame(Packet(0, 12), 12));
    REQUIRE(quest_video::IsPacketInFrame(Packet(11, 12), 12));
    REQUIRE(quest_video::IsPacketInFrame(Packet(65534, 65535), 65535));

    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(12, 12), 12));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 0), 0));

    // The frame was opened with two packets; a later header claims another total.
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(2, 200), 2));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(1, 200), 2));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 1), 2));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 0), 2));
}

TEST_CASE("Quest video FEC packets must name a group of the frame being reassembled",
          "[quest][video]")
{
    constexpr uint8_t fec = protocol::VIDEO_FLAG_FEC;

    // Twelve data packets make two groups.
    REQUIRE(quest_video::IsPacketInFrame(Packet(0, 12, fec), 12));
    REQUIRE(quest_video::IsPacketInFrame(Packet(1, 12, fec), 12));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(2, 12, fec), 12));

    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 200, fec), 12));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(19, 200, fec), 12));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 12, fec), 0));
    REQUIRE_FALSE(quest_video::IsPacketInFrame(Packet(0, 0, fec), 0));
}
