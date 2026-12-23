// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "ChipTestGate.h"

TEST_CASE("Tests on the hardware encoder run only one at a time and by their exact name", "[encoder][chipgate]")
{
    using chip_test_gate::MayRun;
    for (const char* allowed : {"", "1", "a tes", "a test ", "another test", "*"})
    {
        INFO("allowed: " << allowed);
        CHECK_FALSE(MayRun("a test", allowed));
    }
    CHECK_FALSE(MayRun("a test", nullptr));
    CHECK_FALSE(MayRun("", ""));
    CHECK(MayRun("a test", "a test"));
}

TEST_CASE("The runtime API tests run only with their own permission", "[encoder][chipgate]")
{
    using chip_test_gate::MayRunApiTests;
    CHECK_FALSE(MayRunApiTests(nullptr));
    CHECK_FALSE(MayRunApiTests(""));
    CHECK_FALSE(MayRunApiTests("1"));
    CHECK(MayRunApiTests("encoder and network port"));
}
