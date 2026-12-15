// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <FecCodec.h>

#include <cstdint>

namespace oxr::quest_video
{

// The reassembly buffers are sized from the packet that opens a frame. Every later data or FEC
// packet must belong to that size, whatever total its own header claims.
inline bool IsPacketInFrame(const protocol::VideoPacketHeader& header, uint32_t frameTotalPackets)
{
    if (header.totalPackets == 0 || header.totalPackets != frameTotalPackets)
    {
        return false;
    }
    const uint32_t packetCount = (header.flags & protocol::VIDEO_FLAG_FEC) != 0
        ? fec::GroupCount(frameTotalPackets)
        : frameTotalPackets;
    return header.packetIndex < packetCount;
}

} // namespace oxr::quest_video
