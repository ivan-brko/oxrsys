// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "ChipTestGate.h"

using chip_test_gate::MayRun;

TEST_CASE("Tests on the hardware encoder run only one at a time and by their exact name", "[encoder][chipgate]")
{
    for (const char* tag : {"chip", ".chip", "smallchip", ".smallchip"})
    {
        const std::vector<std::string> tags = {".", "encoder", tag, "video"};
        INFO("tag " << tag);
        CHECK_FALSE(MayRun(tags, "a test", nullptr));
        CHECK_FALSE(MayRun(tags, "a test", ""));
        CHECK_FALSE(MayRun(tags, "a test", "1"));
        CHECK_FALSE(MayRun(tags, "a test", "a tes"));
        CHECK_FALSE(MayRun(tags, "a test", "another test"));
        CHECK(MayRun(tags, "a test", "a test"));
    }
    CHECK(MayRun({"graphics", "metal"}, "a test", nullptr));
    CHECK(MayRun({}, "a test", nullptr));
}
