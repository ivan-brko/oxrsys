// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>
#include "KeepWarm.h"
#include <chrono>
#include <thread>

using namespace std::chrono_literals;
namespace kw = oxrsys::keep_warm;

TEST_CASE("Keep-warm uses macload's 10 ms period and pct % of it busy", "[keepwarm]")
{
    // bench/tools/macload: PERIOD_S = 0.010, busy_s = PERIOD_S * duty / 100, inner loop of 2000 multiply-adds.
    STATIC_REQUIRE(kw::kPeriod == 10ms);
    STATIC_REQUIRE(kw::kStepsPerCheck == 2000);
    CHECK(kw::BusyPerPeriod(50) == 5ms);
    CHECK(kw::BusyPerPeriod(1) == 100us);
    CHECK(kw::BusyPerPeriod(25) == 2500us);
    CHECK(kw::BusyPerPeriod(100) == 10ms);
    CHECK(kw::BusyPerPeriod(0) == 0ns);
    CHECK(kw::BusyPerPeriod(101) == 0ns);
    CHECK(kw::BusyPerPeriod(-50) == 0ns);
}

TEST_CASE("Keep-warm starts no thread outside 1-100", "[keepwarm]")
{
    kw::Worker worker;
    CHECK_FALSE(worker.Start(0));
    CHECK_FALSE(worker.Running());
    CHECK_FALSE(worker.Start(101));
    CHECK_FALSE(worker.Start(-1));
    CHECK_FALSE(worker.Running());
    worker.Stop(); // never started: nothing to do, and no hang
    CHECK(worker.GetTotals().periods == 0);
}

TEST_CASE("Keep-warm runs its duty cycle until stopped, and stops promptly", "[keepwarm]")
{
    for (const int pct : {20, 50})
    {
        CAPTURE(pct);
        kw::Worker worker;
        REQUIRE(worker.Start(pct));
        CHECK(worker.Running());
        CHECK(worker.Pct() == pct);
        CHECK_FALSE(worker.Start(pct)); // already running: no second thread
        std::this_thread::sleep_for(400ms);

        const auto stopStart = std::chrono::steady_clock::now();
        worker.Stop();
        const auto stopTook = std::chrono::steady_clock::now() - stopStart;
        CHECK_FALSE(worker.Running());
        // Stop wakes the sleep at once; at most one busy part (pct % of 10 ms) is left to finish.
        CHECK(stopTook < 100ms);

        const kw::Worker::Totals totals = worker.GetTotals();
        REQUIRE(totals.periods >= 10); // about 40 in 400 ms
        const auto meanBusy = totals.busy / totals.periods;
        const auto meanPeriod = totals.elapsed / totals.periods;
        // Every busy part runs until pct % of the period has passed on the clock.
        CHECK(meanBusy >= kw::BusyPerPeriod(pct));
        // A period is never shorter than 10 ms: the sleep covers the rest of it.
        CHECK(meanPeriod >= 9900us);
        // And the thread is asleep for the rest: the busy share is near pct, not 100 %.
        const double share = static_cast<double>(totals.busy.count()) / static_cast<double>(totals.elapsed.count());
        INFO("mean busy " << meanBusy.count() << " ns, mean period " << meanPeriod.count() << " ns, share " << share);
        // (a sleep wakes late now and then, so a period runs a little over 10 ms on average, as in macload)
        CHECK(share >= pct / 100.0 * 0.6);
        CHECK(share <= pct / 100.0 + 0.3);

        // Nothing runs after Stop.
        std::this_thread::sleep_for(50ms);
        CHECK(worker.GetTotals().periods == totals.periods);
    }
}

TEST_CASE("Keep-warm can be started again after a stop, and Stop may repeat", "[keepwarm]")
{
    kw::Worker worker;
    REQUIRE(worker.Start(30));
    std::this_thread::sleep_for(50ms);
    worker.Stop();
    worker.Stop();
    CHECK_FALSE(worker.Running());
    REQUIRE(worker.Start(60));
    CHECK(worker.Pct() == 60);
    std::this_thread::sleep_for(50ms);
    CHECK(worker.GetTotals().periods >= 1);
    worker.Stop();
    CHECK_FALSE(worker.Running());
}

TEST_CASE("Keep-warm at 100 % never sleeps and still stops", "[keepwarm]")
{
    kw::Worker worker;
    REQUIRE(worker.Start(100));
    std::this_thread::sleep_for(100ms);
    worker.Stop();
    const kw::Worker::Totals totals = worker.GetTotals();
    REQUIRE(totals.periods >= 1);
    const double share = static_cast<double>(totals.busy.count()) / static_cast<double>(totals.elapsed.count());
    CHECK(share >= 0.95);
}

TEST_CASE("A keep-warm worker that goes out of scope running ends its thread", "[keepwarm]")
{
    const auto start = std::chrono::steady_clock::now();
    {
        kw::Worker worker;
        REQUIRE(worker.Start(50));
        std::this_thread::sleep_for(30ms);
    }
    CHECK(std::chrono::steady_clock::now() - start < 200ms);
}
