// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "RefreshRate.h"

#include <cstdint>

using oxrsys::IsSupportedRefreshRate;
using oxrsys::NegotiatedRefreshHz;

TEST_CASE("ClientConnect refresh rate is one the settings accept, else the server's", "[refresh]")
{
    for (uint32_t hz : {60u, 72u, 80u, 90u, 120u})
    {
        CHECK(IsSupportedRefreshRate(hz));
        CHECK(NegotiatedRefreshHz(hz, 90) == hz);
        CHECK(NegotiatedRefreshHz(hz, 120) == hz);
    }
    // Anything else, from 0 to rates no Quest has, keeps the server's rate (and so the frame grid's period).
    for (uint32_t hz : {0u, 1u, 59u, 61u, 75u, 89u, 91u, 119u, 121u, 144u, 240u, 1000u, 0xFFFFFFFFu})
    {
        INFO("reported " << hz);
        CHECK_FALSE(IsSupportedRefreshRate(hz));
        CHECK(NegotiatedRefreshHz(hz, 90) == 90);
        CHECK(NegotiatedRefreshHz(hz, 72) == 72);
    }
}
