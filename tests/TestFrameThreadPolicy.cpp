// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "FrameThreadPolicy.h"

#include <chrono>
#include <string>

using namespace std::chrono_literals;
namespace ft = oxrsys::frame_threads;

TEST_CASE("Frame threads: period is the display period, computation a quarter, constraint a half", "[rtthreads]")
{
    const ft::Timing t120 = ft::ForRefresh(120);
    CHECK(t120.period == 8333333ns);
    CHECK(t120.computation == 2083333ns);
    CHECK(t120.constraint == 4166666ns);

    const ft::Timing t90 = ft::ForRefresh(90);
    CHECK(t90.period == 11111111ns);
    CHECK(t90.computation == 2777777ns);
    CHECK(t90.constraint == 5555555ns);

    for (const uint32_t hz : {60u, 72u, 80u, 90u, 120u})
    {
        CAPTURE(hz);
        const ft::Timing t = ft::ForRefresh(hz);
        CHECK(t.computation > 0ns);
        CHECK(t.computation <= t.constraint);
        CHECK(t.constraint <= t.period);
        // The kernel refuses a computation over 50 ms; and a frame's work fits well inside the computation.
        CHECK(t.computation < 50ms);
        CHECK(t.computation >= 1ms);
    }
    // A refresh rate of 0 (never negotiated) does not divide by zero.
    CHECK(ft::ForRefresh(0).period == 1s);
}

TEST_CASE("Frame threads: the policy is set once per refresh rate, only when the option is on", "[rtthreads]")
{
    ft::ThreadState state;
    CHECK_FALSE(ft::NeedsApply(state, false, 120)); // off: never
    CHECK_FALSE(ft::NeedsApply(state, true, 0));    // no rate yet
    CHECK(ft::NeedsApply(state, true, 120));        // the thread's first frame

    state.appliedHz = 120;
    CHECK_FALSE(ft::NeedsApply(state, true, 120)); // set: nothing per frame
    CHECK(ft::NeedsApply(state, true, 90));        // the client negotiated another rate
    CHECK_FALSE(ft::NeedsApply(state, false, 90)); // off
}

TEST_CASE("Frame threads: the option covers the encode and video send threads", "[rtthreads]")
{
    STATIC_REQUIRE(ft::kRuntimeThreadCount == 2);
    CHECK(std::string(ft::kRuntimeThreadNames) == "encode,video_send");
}
