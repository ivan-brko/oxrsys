// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <chrono>

namespace oxr::quest_audio
{

constexpr std::chrono::milliseconds kFirstRetry{1000};
constexpr std::chrono::milliseconds kLongestRetry{5000};

// How long to wait before the next try, for a connection without sound and for an output that fails: 1, 2, 4 and then
// always 5 s. before: the wait before the last try, 0 for none.
constexpr std::chrono::milliseconds NextRetry(std::chrono::milliseconds before)
{
    return std::clamp(before * 2, kFirstRetry, kLongestRetry);
}

} // namespace oxr::quest_audio
