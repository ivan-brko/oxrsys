// SPDX-License-Identifier: MPL-2.0

#include "ChipTestGate.h"

#include <catch2/catch_test_case_info.hpp>
#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace
{
class ChipTestListener : public Catch::EventListenerBase
{
public:
    using Catch::EventListenerBase::EventListenerBase;

    void testCaseStarting(const Catch::TestCaseInfo& test) override
    {
        std::vector<std::string> tags;
        for (const Catch::Tag& tag : test.tags)
        {
            tags.emplace_back(tag.original.data(), tag.original.size());
        }
        if (!chip_test_gate::MayRun(tags, test.name, std::getenv("OXRSYS_CHIP_TEST")))
        {
            // The whole program ends, before the test's first line: the filter was wrong. No earlier test left a picture in the
            // encoder, because none but the one named here may use it.
            std::fprintf(stderr, "REFUSED: \"%s\" uses the Mac's hardware encoder; see tests/ChipTestGate.h\n", test.name.c_str());
            std::fflush(nullptr);
            _exit(77);
        }
    }
};
} // namespace

CATCH_REGISTER_LISTENER(ChipTestListener)
