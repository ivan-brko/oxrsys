// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "EncoderStallWatchdog.h"

#include <cstdint>
#include <functional>

using oxrsys::encoder_watchdog::Settings;
using oxrsys::encoder_watchdog::StallWatchdog;

namespace
{
constexpr int64_t kMs = 1'000'000;
constexpr int64_t kPeriodNs = 11'111'111; // 90 Hz

struct Feed
{
    StallWatchdog watchdog;
    int64_t nowNs = 1'000 * kMs; // any start
    int frames = 0;
    int trips = 0;
    int64_t firstTripNs = -1;

    // Feeds frames one period apart for durationNs, each with callbackMs(time since the first frame).
    void Run(int64_t durationNs, const std::function<double(int64_t)>& callbackMs, int64_t periodNs = kPeriodNs)
    {
        const int64_t end = nowNs + durationNs;
        for (; nowNs < end; nowNs += periodNs)
        {
            if (watchdog.Observe(nowNs, callbackMs(frames * kPeriodNs)))
            {
                ++trips;
                if (firstTripNs < 0)
                {
                    firstTripNs = nowNs;
                }
            }
            ++frames;
        }
    }
};
} // namespace

TEST_CASE("Stall watchdog takes the early level from 0.5 s to 2 s and stays quiet at that level", "[encoder][watchdog]")
{
    Feed feed;
    // A slow first half second (keyframes, warm-up) does not count.
    feed.Run(500 * kMs, [](int64_t) { return 40.0; });
    CHECK_FALSE(feed.watchdog.HasBaseline());
    feed.Run(1500 * kMs, [](int64_t) { return 9.4; });
    feed.Run(60'000 * kMs, [](int64_t) { return 9.4; });
    REQUIRE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineMs() == 9.4);
    CHECK(feed.watchdog.ThresholdMs() == 18.8);
    CHECK(feed.trips == 0);
}

TEST_CASE("Stall watchdog trips once after 2 s above twice the early level", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(10'000 * kMs, [](int64_t) { return 9.4; });
    const int64_t slowFrom = feed.nowNs;
    feed.Run(10'000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1);
    REQUIRE(feed.firstTripNs >= 0);
    // The window of 9 frames turns slow after 5 slow frames; from then on 2 s.
    const int64_t tripAfter = feed.firstTripNs - slowFrom;
    CHECK(tripAfter >= 2000 * kMs);
    CHECK(tripAfter <= 2000 * kMs + 6 * kPeriodNs);
    CHECK(feed.watchdog.Tripped());
}

TEST_CASE("Stall watchdog does not trip on slow spells shorter than 2 s or on single slow frames", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    // 1.5 s slow, 0.2 s normal, 1.5 s slow: never 2 s in a row.
    for (int i = 0; i < 5; ++i)
    {
        feed.Run(1500 * kMs, [](int64_t) { return 35.0; });
        feed.Run(200 * kMs, [](int64_t) { return 9.4; });
    }
    // A keyframe every 2 s at three times the time, and every other frame slow: the median stays below.
    feed.Run(20'000 * kMs, [](int64_t t) { return (t / kPeriodNs) % 180 == 0 ? 30.0 : 9.4; });
    feed.Run(20'000 * kMs, [](int64_t t) { return (t / kPeriodNs) % 2 == 0 ? 35.0 : 9.4; });
    CHECK(feed.trips == 0);
}

TEST_CASE("Stall watchdog: exactly twice the early level is not above it", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 10.0; });
    feed.Run(10'000 * kMs, [](int64_t) { return 20.0; });
    CHECK(feed.trips == 0);
    feed.Run(10'000 * kMs, [](int64_t) { return 20.5; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog keeps a lower bound on its threshold", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 1.0; });
    CHECK(feed.watchdog.ThresholdMs() == 5.0);
    feed.Run(5'000 * kMs, [](int64_t) { return 4.5; });
    CHECK(feed.trips == 0);
    feed.Run(5'000 * kMs, [](int64_t) { return 6.0; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog restarts the 2 s after a pause in the frames", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    feed.Run(1500 * kMs, [](int64_t) { return 35.0; });
    feed.nowNs += 600 * kMs; // the app stopped submitting for 0.6 s
    feed.Run(1500 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 0);
    feed.Run(1000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog stays off without enough early frames", "[encoder][watchdog]")
{
    Feed feed;
    // 10 frames a second: 15 frames between 0.5 s and 2 s, fewer than 30.
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; }, 100 * kMs);
    CHECK(feed.watchdog.Off());
    CHECK_FALSE(feed.watchdog.HasBaseline());
    feed.Run(10'000 * kMs, [](int64_t) { return 100.0; });
    CHECK(feed.trips == 0);
}

TEST_CASE("Stall watchdog trips again only 2 s after a rearm", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    feed.Run(2'200 * kMs, [](int64_t) { return 35.0; });
    REQUIRE(feed.trips == 1);
    feed.Run(5'000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1); // tripped: quiet until rearmed

    feed.watchdog.Rearm();
    CHECK(feed.watchdog.BaselineMs() == 9.4);
    const int64_t rearmedAt = feed.nowNs;
    feed.firstTripNs = -1;
    feed.Run(5'000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 2);
    CHECK(feed.firstTripNs - rearmedAt >= 2000 * kMs);
}
