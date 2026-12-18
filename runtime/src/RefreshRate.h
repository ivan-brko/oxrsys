// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <cstdint>

namespace oxrsys
{

// The display rates the settings accept (Config: refresh_rate).
inline bool IsSupportedRefreshRate(uint32_t value)
{
    return value == 60 || value == 72 || value == 80 || value == 90 || value == 120;
}

// The headset's display rate from ClientConnect: one the settings accept, else the server's own. A peer that reports
// any other number would otherwise set the frame grid's period (and reseed it) to whatever it likes.
inline uint32_t NegotiatedRefreshHz(uint32_t reportedHz, uint32_t serverHz)
{
    return IsSupportedRefreshRate(reportedHz) ? reportedHz : serverHz;
}

} // namespace oxrsys
