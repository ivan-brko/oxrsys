// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace oxr::quest_refresh
{

// xrRequestDisplayRefreshRateFB only starts a change: a Quest 3 still reads back the old rate 2 ms
// later and switches within about 70 ms. The headset may also ignore the request, so the wait for
// the requested rate is bounded and the rate the display really has is reported either way.
constexpr int64_t SettleTimeoutMs = 500;

inline uint32_t RoundToHz(float refreshRate)
{
    return static_cast<uint32_t>(std::max(1.0f, std::round(refreshRate)));
}

// requestedHz is 0 when no rate change was requested.
inline bool IsSettled(uint32_t requestedHz, uint32_t activeHz, int64_t waitedMs)
{
    return requestedHz == 0 || activeHz == requestedHz || waitedMs >= SettleTimeoutMs;
}

// A request for the rate that this session already asked for, pending or reached, is not sent again: it would start
// the wait for the switch anew, and on the server's announce that could push the switch past the end of the wait.
inline bool NeedsRequest(uint32_t alreadyRequestedHz, bool sameSession, uint32_t wantedHz)
{
    return !sameSession || alreadyRequestedHz != wantedHz;
}

} // namespace oxr::quest_refresh
