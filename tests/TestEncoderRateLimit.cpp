// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "EncoderRateLimit.h"

using oxrsys::encoder_rate::Limit;

TEST_CASE("Encoder rate limit: nothing changes at the sizes of a real stream", "[encoder][ratelimit]")
{
    for (const uint32_t width : {3040u, 3024u, 2064u, 1536u})
    {
        for (const uint32_t mbps : {1u, 50u, 100u, 200u})
        {
            for (const uint32_t fps : {72u, 90u, 120u})
            {
                for (const int minQp : {0, 12, 28})
                {
                    const auto limited = Limit(mbps, minQp, width, 1680, fps);
                    INFO(width << "x1680 at " << fps << ", " << mbps << " Mbit/s");
                    CHECK_FALSE(limited.acts);
                    CHECK(limited.bitrateMbps == mbps);
                    CHECK(limited.minQp == minQp); // no floor of our own
                }
            }
        }
    }
}

TEST_CASE("Encoder rate limit: an average picture gets at most a tenth of its raw size", "[encoder][ratelimit]")
{
    CHECK(Limit(200, 0, 768, 432, 90).bitrateMbps == 35);
    CHECK(Limit(200, 0, 256, 128, 90).bitrateMbps == 3); // the size of the hang
    CHECK(Limit(8, 0, 128, 64, 60).bitrateMbps == 1);    // never 0
    CHECK(Limit(1000, 0, 3040, 1680, 90).bitrateMbps == 551);
    CHECK(Limit(35, 0, 768, 432, 90).acts == false);
    CHECK(Limit(36, 0, 768, 432, 90).acts);
    CHECK(Limit(50, 0, 3040, 1680, 0).bitrateMbps == 6); // no rate known: as for one picture a second
}

TEST_CASE("Encoder rate limit: the floor of 18 only where the limit acts, and never below the person's", "[encoder][ratelimit]")
{
    CHECK(Limit(200, 0, 256, 128, 90).minQp == 18);
    CHECK(Limit(200, 12, 256, 128, 90).minQp == 18);
    CHECK(Limit(200, 28, 256, 128, 90).minQp == 28);
    CHECK(Limit(3, 0, 256, 128, 90).minQp == 0);
}
