// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "EncoderStallWatchdog.h"

#include <cstdint>
#include <algorithm>
#include <functional>
#include <random>
#include <utility>
#include <vector>

using oxrsys::encoder_watchdog::BackoffSettings;
using oxrsys::encoder_watchdog::RenewalBackoff;
using oxrsys::encoder_watchdog::Settings;
using oxrsys::encoder_watchdog::StallWatchdog;

namespace
{
constexpr int64_t kMs = 1'000'000;
constexpr int64_t kPeriodNs = 11'111'111; // 90 Hz
constexpr double kFailed = -1.0;            // Feed: the encoder failed this frame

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
            const double ms = callbackMs(frames * kPeriodNs);
            if (ms == kFailed ? watchdog.ObserveFailed(nowNs) : watchdog.Observe(nowNs, ms))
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
    CHECK(feed.watchdog.ThresholdMs() == 9.4 * 1.5);
    CHECK(feed.trips == 0);
}

TEST_CASE("Stall watchdog trips once when 80 % of 2 s are above max(1.5 x early, early + 4 ms)", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(10'000 * kMs, [](int64_t) { return 9.4; });
    const int64_t slowFrom = feed.nowNs;
    feed.Run(10'000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1);
    REQUIRE(feed.firstTripNs >= 0);
    // 80 % of the last 2 s slow: 1.6 s after the slow state began.
    const int64_t tripAfter = feed.firstTripNs - slowFrom;
    CHECK(tripAfter >= 1600 * kMs - kPeriodNs);
    CHECK(tripAfter <= 1600 * kMs + 2 * kPeriodNs);
    CHECK(feed.watchdog.Tripped());
}

TEST_CASE("Stall watchdog: the speed preset's slow state after a rival (12-13 ms from 5.8) trips", "[encoder][watchdog]")
{
    // Early 5.8 ms: threshold max(8.7, 9.8) = 9.8 ms. Levels as measured beside a second encoder (12-13 ms).
    for (const auto& [mean, sd] : std::vector<std::pair<double, double>>{{12.5, 1.0}, {12.5, 2.5}, {12.0, 1.5}, {13.0, 3.0}})
    {
        CAPTURE(mean, sd);
        for (unsigned seed : {1u, 2u, 3u})
        {
            CAPTURE(seed);
            std::mt19937 rng(seed);
            std::normal_distribution<double> early(5.8, 0.4), later(mean, sd);
            Feed feed;
            feed.Run(4'000 * kMs, [&](int64_t) { return early(rng); });
            CHECK(feed.watchdog.ThresholdMs() > 9.5);
            CHECK(feed.watchdog.ThresholdMs() < 10.1);
            feed.Run(10'000 * kMs, [&](int64_t) { return std::max(0.5, later(rng)); });
            CHECK(feed.trips == 1);
        }
    }
}

namespace
{
// CPU-load jitter: about the early level, with a share of frames whose callback comes 3 to 10 ms late (busy
// callback thread). x1 measured 8.7 / p95 10.4 ms in-process and 9.5 / p95 14.2 ms on the helper with 10 busy
// threads, early about 8.8 ms; the spike shares here are higher than that.
double CpuJitter(std::mt19937& rng, double early, double spikeShare)
{
    std::normal_distribution<double> base(early + 0.3, 0.8);
    std::uniform_real_distribution<double> unit(0.0, 1.0), spike(3.0, 10.0);
    const double value = std::max(0.5, base(rng));
    return unit(rng) < spikeShare ? value + spike(rng) : value;
}
} // namespace

TEST_CASE("Stall watchdog: CPU-load jitter does not trip, balanced or speed", "[encoder][watchdog]")
{
    for (const double earlyMs : {9.2, 5.8})
    {
        for (const double spikeShare : {0.1, 0.3, 0.5})
        {
            CAPTURE(earlyMs, spikeShare);
            for (unsigned seed : {1u, 2u, 3u})
            {
                std::mt19937 rng(seed);
                std::normal_distribution<double> early(earlyMs, 0.4);
                Feed feed;
                feed.Run(4'000 * kMs, [&](int64_t) { return early(rng); });
                feed.Run(60'000 * kMs, [&](int64_t) { return CpuJitter(rng, earlyMs, spikeShare); });
                CHECK(feed.trips == 0);
            }
        }
    }
}

TEST_CASE("Stall watchdog does not trip on spells shorter than 80 % of 2 s or on single slow frames", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    // 1.2 s slow, 0.8 s normal: 60 % of any 2 s.
    for (int i = 0; i < 10; ++i)
    {
        feed.Run(1200 * kMs, [](int64_t) { return 35.0; });
        feed.Run(800 * kMs, [](int64_t) { return 9.4; });
    }
    // A keyframe every 2 s at three times the time, and every other frame slow.
    feed.Run(20'000 * kMs, [](int64_t t) { return (t / kPeriodNs) % 180 == 0 ? 30.0 : 9.4; });
    feed.Run(20'000 * kMs, [](int64_t t) { return (t / kPeriodNs) % 2 == 0 ? 35.0 : 9.4; });
    CHECK(feed.trips == 0);
}

TEST_CASE("Stall watchdog: exactly at the threshold is not above it", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 10.0; });
    CHECK(feed.watchdog.ThresholdMs() == 15.0);
    feed.Run(10'000 * kMs, [](int64_t) { return 15.0; });
    CHECK(feed.trips == 0);
    feed.Run(10'000 * kMs, [](int64_t) { return 15.5; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog keeps 4 ms between a fast early level and its threshold", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 2.0; });
    CHECK(feed.watchdog.ThresholdMs() == 6.0);
    feed.Run(5'000 * kMs, [](int64_t) { return 5.5; });
    CHECK(feed.trips == 0);
    feed.Run(5'000 * kMs, [](int64_t) { return 6.5; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog restarts the 2 s after a pause in the frames", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    feed.Run(1500 * kMs, [](int64_t) { return 35.0; });
    feed.nowNs += 600 * kMs; // the app stopped submitting for 0.6 s
    feed.Run(1900 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 0);
    feed.Run(500 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog needs 30 frames in its 2 s", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });
    // 12 frames a second, all slow: 24 in 2 s.
    feed.Run(10'000 * kMs, [](int64_t) { return 35.0; }, 1'000 * kMs / 12);
    CHECK(feed.trips == 0);
    feed.Run(3'000 * kMs, [](int64_t) { return 35.0; }, 1'000 * kMs / 20);
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog measures the early level later when the first 2 s have too few frames", "[encoder][watchdog]")
{
    Feed feed;
    // An app still loading: 10 frames a second, 15 frames between 0.5 s and 2 s (fewer than 30), slow ones.
    feed.Run(5'000 * kMs, [](int64_t) { return 30.0; }, 100 * kMs);
    CHECK_FALSE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineRetries() >= 2);
    CHECK(feed.trips == 0);
    // Then 90 Hz: the next 1.5 s span measures the early level, and a later slow state trips.
    feed.Run(2'000 * kMs, [](int64_t) { return 9.4; });
    REQUIRE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineMs() == 9.4);
    feed.Run(10'000 * kMs, [](int64_t) { return 9.4; });
    CHECK(feed.trips == 0);
    feed.Run(3'000 * kMs, [](int64_t) { return 35.0; });
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog never trips before it has an early level", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(60'000 * kMs, [](int64_t) { return 100.0; }, 100 * kMs);
    CHECK_FALSE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineRetries() == 39); // 2 s, then a new try every 1.5 s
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

namespace
{
constexpr int64_t kS = 1'000'000'000;

// A stall that comes back every periodNs (a rival session that stays open): the times at which it renews.
std::vector<double> RenewalsUnderRepeatedStalls(RenewalBackoff& backoff, int64_t startNs, int64_t periodNs,
                                                int64_t durationNs)
{
    std::vector<double> renewals;
    for (int64_t t = startNs; t < startNs + durationNs; t += periodNs)
    {
        if (backoff.OnTrip(t))
        {
            renewals.push_back(static_cast<double>(t - startNs) / kS);
        }
    }
    return renewals;
}
} // namespace

TEST_CASE("Renewal backoff: the first trip renews at once, each stall that follows doubles the wait", "[encoder][watchdog]")
{
    RenewalBackoff backoff;
    CHECK(backoff.WaitNs() == 0);
    // Trips every 1 s (a watchdog rearmed after each deferral trips again about every 2 s; 1 s is stricter).
    const std::vector<double> renewals = RenewalsUnderRepeatedStalls(backoff, 100 * kS, kS, 160 * kS);
    // 0, then 5, 10, 20, 30, 30 ... s after each previous one.
    CHECK(renewals == std::vector<double>{0, 5, 15, 35, 65, 95, 125, 155});
    CHECK(backoff.Renewals() == 8);
    CHECK(backoff.Deferred() == 160 - 8);
    CHECK(backoff.WaitNs() == 30 * kS);
}

TEST_CASE("Renewal backoff: the wait stops at 30 s", "[encoder][watchdog]")
{
    RenewalBackoff backoff;
    const std::vector<double> renewals = RenewalsUnderRepeatedStalls(backoff, 0, kS, 600 * kS);
    REQUIRE(renewals.size() == 22); // 0, 5, 15, 35, then every 30 s to 575
    // 5, 10, 20, 30, 30 ...
    for (size_t i = 1; i < renewals.size(); ++i)
    {
        const double expected = std::min(5.0 * (1 << (i - 1)), 30.0);
        CHECK(renewals[i] - renewals[i - 1] == expected);
    }
    CHECK(backoff.WaitNs() == 30 * kS);
}

TEST_CASE("Renewal backoff: 60 s without a trip start again from no wait", "[encoder][watchdog]")
{
    RenewalBackoff backoff;
    CHECK(backoff.OnTrip(0));
    CHECK(backoff.OnTrip(6 * kS));   // after 5 s: renew, wait 10 s
    CHECK_FALSE(backoff.OnTrip(9 * kS));
    CHECK(backoff.WaitNs() == 10 * kS);
    // 59 s calm is not enough ...
    CHECK(backoff.OnTrip(68 * kS)); // 62 s after the last renewal: allowed anyway, wait 20 s
    CHECK(backoff.WaitNs() == 20 * kS);
    // ... 60 s is.
    CHECK(backoff.OnTrip(128 * kS));
    CHECK(backoff.WaitNs() == 5 * kS);
    CHECK_FALSE(backoff.OnTrip(130 * kS));
    CHECK(backoff.Renewals() == 4);
    CHECK(backoff.Deferred() == 2);
}

TEST_CASE("Renewal backoff: trips that were waited out keep it from calming down", "[encoder][watchdog]")
{
    RenewalBackoff backoff;
    CHECK(backoff.OnTrip(0));
    CHECK(backoff.OnTrip(5 * kS)); // wait now 10 s
    // A deferred trip every 30 s: never 60 s calm, so the wait keeps doubling.
    CHECK_FALSE(backoff.OnTrip(6 * kS));
    CHECK(backoff.OnTrip(36 * kS)); // wait 20
    CHECK(backoff.OnTrip(66 * kS)); // wait 30 (the cap)
    CHECK_FALSE(backoff.OnTrip(90 * kS));
    CHECK(backoff.OnTrip(126 * kS)); // only 36 s after the deferred trip: still 30
    CHECK(backoff.WaitNs() == 30 * kS);
    CHECK(backoff.OnTrip(186 * kS)); // 60 s since the last trip: calm, wait from the start again
    CHECK(backoff.WaitNs() == 5 * kS);
}

TEST_CASE("Renewal request: only the encoder whose watchdog tripped is renewed", "[encoder][watchdog]")
{
    oxrsys::encoder_watchdog::RenewRequest request;
    CHECK_FALSE(request.Pending());
    CHECK_FALSE(request.Take(7));

    request.Request(7);
    CHECK(request.Take(7));
    CHECK_FALSE(request.Take(7)); // once

    // A late callback of encoder 7 asks after encoder 8 replaced it: 8 is not renewed, and the request is gone.
    request.Request(7);
    CHECK_FALSE(request.Take(8));
    CHECK_FALSE(request.Pending());
}

TEST_CASE("Renewal request: an encoder swap clears a pending request", "[encoder][watchdog]")
{
    oxrsys::encoder_watchdog::RenewRequest request;
    request.Request(3);
    request.Clear(); // what InvalidateCallbackAccess does on every swap
    CHECK_FALSE(request.Pending());
    CHECK(request.TakeAny() == 0);
    request.Request(4);
    CHECK(request.TakeAny() == 4);
    CHECK(request.TakeAny() == 0);
}

namespace
{
struct FakeEncoder
{
    std::mutex* guard = nullptr;
    int drainsLeft = 0;  // Shutdown times out this many times
    int shutdownCalls = 0;
    bool guardHeldDuringShutdown = false;

    bool Shutdown(std::chrono::nanoseconds)
    {
        ++shutdownCalls;
        if (guard->try_lock())
        {
            guard->unlock();
        }
        else
        {
            guardHeldDuringShutdown = true;
        }
        return drainsLeft-- <= 0;
    }
};
} // namespace

TEST_CASE("A retired encoder drains without the encoder mutex held", "[encoder][watchdog]")
{
    std::mutex encoderMutex;
    std::shared_ptr<FakeEncoder> slot;
    CHECK(oxrsys::encoder_watchdog::DrainRetiredEncoder(encoderMutex, slot, std::chrono::milliseconds(1)));

    auto encoder = std::make_shared<FakeEncoder>();
    encoder->guard = &encoderMutex;
    encoder->drainsLeft = 1;
    slot = encoder;
    // Times out: back into the slot.
    CHECK_FALSE(oxrsys::encoder_watchdog::DrainRetiredEncoder(encoderMutex, slot, std::chrono::milliseconds(1)));
    CHECK(slot == encoder);
    // Drains: the slot is empty.
    CHECK(oxrsys::encoder_watchdog::DrainRetiredEncoder(encoderMutex, slot, std::chrono::milliseconds(1)));
    CHECK(slot == nullptr);
    CHECK(encoder->shutdownCalls == 2);
    CHECK_FALSE(encoder->guardHeldDuringShutdown);
}

TEST_CASE("Stall watchdog trips when most frames fail or find no encoder slot (6 4K rivals: 81 of 90)", "[encoder][watchdog]")
{
    std::mt19937 rng(5);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    Feed feed;
    feed.Run(4'000 * kMs, [](int64_t) { return 9.2; });
    const int64_t slowFrom = feed.nowNs;
    // 9 of 10 frames fail; those that finish take 340 ms. Finished frames alone: 18 in 2 s, fewer than 30.
    feed.Run(10'000 * kMs, [&](int64_t) { return unit(rng) < 0.9 ? kFailed : 340.0; });
    CHECK(feed.trips == 1);
    CHECK(feed.firstTripNs - slowFrom <= 2'100 * kMs);
}

TEST_CASE("Stall watchdog: failed frames count as above, a few of them do not trip", "[encoder][watchdog]")
{
    for (unsigned seed : {1u, 2u, 3u})
    {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        std::normal_distribution<double> calm(9.2, 0.8);
        Feed feed;
        feed.Run(4'000 * kMs, [&](int64_t) { return calm(rng); });
        // 10 % failed (rate control at a scene cut, say), the rest at the early level.
        feed.Run(60'000 * kMs, [&](int64_t) { return unit(rng) < 0.1 ? kFailed : calm(rng); });
        CHECK(feed.trips == 0);
        // The balanced slow state beside one rival: a third failed, the rest at 44 ms.
        feed.Run(4'000 * kMs, [&](int64_t) { return unit(rng) < 0.33 ? kFailed : 44.0; });
        CHECK(feed.trips == 1);
    }
}

TEST_CASE("Stall watchdog: failed frames are not part of the early level, but count for the 30 frames of the window",
          "[encoder][watchdog]")
{
    Feed feed;
    // Every other frame fails at the start: the early level is that of the finished ones.
    feed.Run(3'000 * kMs, [](int64_t t) { return (t / kPeriodNs) % 2 == 0 ? kFailed : 9.4; });
    REQUIRE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineMs() == 9.4);
    CHECK(feed.trips == 0); // 50 % above, not 80 %
    feed.Run(3'000 * kMs, [](int64_t) { return 9.4; });

    // 12 frames a second, all failed: 24 submitted in 2 s, fewer than 30.
    feed.Run(10'000 * kMs, [](int64_t) { return kFailed; }, 1'000 * kMs / 12);
    CHECK(feed.trips == 0);
    // 20 a second: 40 submitted, all failed.
    feed.Run(3'000 * kMs, [](int64_t) { return kFailed; }, 1'000 * kMs / 20);
    CHECK(feed.trips == 1);
}

TEST_CASE("Stall watchdog: only failed frames in the early span give no early level", "[encoder][watchdog]")
{
    Feed feed;
    feed.Run(5'000 * kMs, [](int64_t) { return kFailed; });
    CHECK_FALSE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.BaselineRetries() >= 2);
    CHECK(feed.trips == 0);
}

TEST_CASE("A renewed encoder's early level is at most its predecessor's", "[encoder][watchdog]")
{
    // The 3 4K rivals run: after a renewal the first spans had too few finished frames, and the span that had
    // 30 straddled the rivals' end: 146.8 ms. With the predecessor's 9.1 ms as ceiling the threshold stays usable,
    // and the stuck state after the rivals (36 ms, a fifth failed) trips.
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    Feed feed;
    feed.watchdog.SetBaselineCeiling(9.1);
    feed.Run(1'500 * kMs, [&](int64_t) { return unit(rng) < 0.8 ? kFailed : 176.0; });
    feed.Run(1'000 * kMs, [&](int64_t) { return unit(rng) < 0.2 ? kFailed : 36.0; });
    REQUIRE(feed.watchdog.HasBaseline());
    CHECK(feed.watchdog.MeasuredBaselineMs() > 30.0);
    CHECK(feed.watchdog.BaselineMs() == 9.1);
    CHECK(feed.watchdog.BaselineCapped());
    feed.Run(5'000 * kMs, [&](int64_t) { return unit(rng) < 0.2 ? kFailed : 36.0; });
    CHECK(feed.trips == 1);
}

TEST_CASE("A faster early level than the predecessor's is kept", "[encoder][watchdog]")
{
    Feed feed;
    feed.watchdog.SetBaselineCeiling(9.4);
    feed.Run(3'000 * kMs, [](int64_t) { return 8.8; });
    CHECK(feed.watchdog.BaselineMs() == 8.8);
    CHECK_FALSE(feed.watchdog.BaselineCapped());
}

TEST_CASE("No early level above 20 ms", "[encoder][watchdog]")
{
    Feed feed; // first encoder: no predecessor
    feed.Run(3'000 * kMs, [](int64_t) { return 45.0; });
    CHECK(feed.watchdog.MeasuredBaselineMs() == 45.0);
    CHECK(feed.watchdog.BaselineMs() == 20.0);
    CHECK(feed.watchdog.ThresholdMs() == 30.0);
    feed.Run(3'000 * kMs, [](int64_t) { return 45.0; });
    CHECK(feed.trips == 1);
    // At 20 ms and below, as measured.
    Feed calm;
    calm.Run(3'000 * kMs, [](int64_t) { return 19.0; });
    CHECK(calm.watchdog.BaselineMs() == 19.0);
}
