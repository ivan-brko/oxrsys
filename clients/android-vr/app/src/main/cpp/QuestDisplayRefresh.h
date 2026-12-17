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
constexpr int64_t AppSettleTimeoutMs = 500;
// Lab builds wait longer: a measured run should start at the rate it asked for. The time the switch really takes is
// logged in every build.
constexpr int64_t LabSettleTimeoutMs = 2000;
#if defined(OXRSYS_LAB) && OXRSYS_LAB
constexpr int64_t SettleTimeoutMs = LabSettleTimeoutMs;
#else
constexpr int64_t SettleTimeoutMs = AppSettleTimeoutMs;
#endif

inline uint32_t RoundToHz(float refreshRate)
{
    return static_cast<uint32_t>(std::max(1.0f, std::round(refreshRate)));
}

// requestedHz is 0 when no rate change was requested.
inline bool IsSettled(uint32_t requestedHz, uint32_t activeHz, int64_t waitedMs, int64_t timeoutMs = SettleTimeoutMs)
{
    return requestedHz == 0 || activeHz == requestedHz || waitedMs >= timeoutMs;
}

// A request for the rate that this session already asked for, pending or reached, is not sent again: it would start
// the wait for the switch anew, and on the server's announce that could push the switch past the end of the wait.
inline bool NeedsRequest(uint32_t alreadyRequestedHz, bool sameSession, uint32_t wantedHz)
{
    return !sameSession || alreadyRequestedHz != wantedHz;
}

} // namespace oxr::quest_refresh
