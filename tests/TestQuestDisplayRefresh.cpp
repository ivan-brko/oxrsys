// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "QuestDisplayRefresh.h"

using namespace oxr;

TEST_CASE("Quest waits for the requested display refresh before connecting", "[quest][refresh]")
{
    // 72 Hz is still active right after requesting 90 Hz.
    REQUIRE_FALSE(quest_refresh::IsSettled(90, 72, 0));
    REQUIRE_FALSE(quest_refresh::IsSettled(90, 72, 2));
    REQUIRE(quest_refresh::IsSettled(90, 90, 66));
}

TEST_CASE("Quest connects when the requested display refresh is refused", "[quest][refresh]")
{
    REQUIRE_FALSE(quest_refresh::IsSettled(90, 72, quest_refresh::SettleTimeoutMs - 1));
    REQUIRE(quest_refresh::IsSettled(90, 72, quest_refresh::SettleTimeoutMs));
}

TEST_CASE("Quest app waits 500 ms for the display refresh and lab builds 2000 ms", "[quest][refresh]")
{
    REQUIRE(quest_refresh::AppSettleTimeoutMs == 500);
    REQUIRE(quest_refresh::LabSettleTimeoutMs == 2000);
    // These tests are built without OXRSYS_LAB, as the app.
    REQUIRE(quest_refresh::SettleTimeoutMs == quest_refresh::AppSettleTimeoutMs);
    REQUIRE_FALSE(quest_refresh::IsSettled(90, 72, 1999, quest_refresh::LabSettleTimeoutMs));
    REQUIRE(quest_refresh::IsSettled(90, 72, 2000, quest_refresh::LabSettleTimeoutMs));
}

TEST_CASE("Quest connects at once when no display refresh change is pending", "[quest][refresh]")
{
    REQUIRE(quest_refresh::IsSettled(0, 72, 0));
    REQUIRE(quest_refresh::IsSettled(90, 90, 0));
}

TEST_CASE("Quest display refresh rates are compared as whole hertz", "[quest][refresh]")
{
    REQUIRE(quest_refresh::RoundToHz(72.0f) == 72);
    REQUIRE(quest_refresh::RoundToHz(89.95f) == 90);
    REQUIRE(quest_refresh::RoundToHz(0.0f) == 1);
}

TEST_CASE("Quest does not ask again for a display refresh that it already asked for", "[quest][refresh]")
{
    // The server's announce asks for the rate that the session asked for at its start.
    REQUIRE_FALSE(quest_refresh::NeedsRequest(90, true, 90));
    REQUIRE(quest_refresh::NeedsRequest(72, true, 90));
    REQUIRE(quest_refresh::NeedsRequest(0, true, 90));
    // A new session asks again.
    REQUIRE(quest_refresh::NeedsRequest(90, false, 90));
}
