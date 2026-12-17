// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "KeyframeRequestPolicy.h"

#include <cstdint>

using oxrsys::KeyframeRequestCoalescer;
using oxrsys::kKeyframeCoalesceWindowNs;
using oxrsys::kKeyframePendingTimeoutNs;

namespace
{
constexpr int64_t kMs = 1'000'000;
} // namespace

TEST_CASE("Keyframe coalescing: the window constants match the documented policy",
          "[keyframe-coalescing]")
{
    CHECK(kKeyframeCoalesceWindowNs == 200 * kMs);
    CHECK(kKeyframePendingTimeoutNs == 300 * kMs);
}

TEST_CASE("Keyframe coalescing: the first request forces an IDR", "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    CHECK(coalescer.OnRequest(1'000 * kMs));
}

TEST_CASE("Keyframe coalescing: requests while an IDR is pending are ignored",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    // The client keeps asking at 10 Hz while the IDR is encoded and sent.
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'200 * kMs));
}

TEST_CASE("Keyframe coalescing: requests shortly after the IDR is sent are ignored",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.OnKeyframeSent(1'030 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'031 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs - 1));
}

TEST_CASE("Keyframe coalescing: a request after the window forces a new IDR",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.OnKeyframeSent(1'030 * kMs);
    // Recovery is not starved: the IDR was lost too, and the client asks again.
    CHECK(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs));
    // That request is pending again.
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs + 50 * kMs));
}

TEST_CASE("Keyframe coalescing: a periodic keyframe also answers requests",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    coalescer.OnKeyframeSent(1'000 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'000 * kMs + kKeyframeCoalesceWindowNs));
}

TEST_CASE("Keyframe coalescing: an IDR that never goes out stops holding requests back",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'000 * kMs + kKeyframePendingTimeoutNs - 1));
    CHECK(coalescer.OnRequest(1'000 * kMs + kKeyframePendingTimeoutNs));
}

TEST_CASE("Keyframe coalescing: requests after a server-forced IDR coalesce into it",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    // A dropped P-frame forced an IDR even right after the last keyframe was sent.
    coalescer.OnKeyframeSent(1'000 * kMs);
    coalescer.OnForced(1'010 * kMs);
    // The client notices the broken chain and asks; the forced IDR answers it.
    CHECK_FALSE(coalescer.OnRequest(1'020 * kMs));
    coalescer.OnKeyframeSent(1'040 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'040 * kMs + kKeyframeCoalesceWindowNs));
}

TEST_CASE("Keyframe coalescing: reset forgets the previous session", "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.Reset();
    CHECK(coalescer.OnRequest(1'001 * kMs));
}

TEST_CASE("Keyframe coalescing: a client whose decoder could not take the keyframe gets a new one at once",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    // A periodic keyframe goes out; the client's decoder has no input buffer for it.
    coalescer.OnKeyframeSent(1'000 * kMs);
    // An ordinary request inside the window is still answered by that keyframe...
    CHECK_FALSE(coalescer.OnRequest(1'010 * kMs));
    // ...but one that says the keyframe failed forces a new IDR.
    CHECK(coalescer.OnRequest(1'015 * kMs, true));
    // While that IDR is pending, further requests coalesce into it, failed keyframe or not.
    CHECK_FALSE(coalescer.OnRequest(1'020 * kMs, true));
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs));
    coalescer.OnKeyframeSent(1'050 * kMs);
    // The usual window holds after it, and a new failure is again served at once.
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'110 * kMs, true));
}
