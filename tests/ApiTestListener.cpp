// SPDX-License-Identifier: MPL-2.0

#include "ChipTestGate.h"

#include <catch2/reporters/catch_reporter_event_listener.hpp>
#include <catch2/reporters/catch_reporter_registrars.hpp>

#include <unistd.h>

#include <cstdio>
#include <cstdlib>

namespace
{
class ApiTestListener : public Catch::EventListenerBase
{
public:
    using Catch::EventListenerBase::EventListenerBase;

    void testRunStarting(const Catch::TestRunInfo&) override
    {
        if (!chip_test_gate::MayRunApiTests(std::getenv("OXRSYS_RUNTIME_API_TESTS")))
        {
            // Before the first test, so before the runtime is loaded.
            std::fprintf(stderr,
                         "REFUSED: these tests open the Mac's hardware encoder and a network port; see tests/ChipTestGate.h\n");
            std::fflush(nullptr);
            _exit(77);
        }
    }
};
} // namespace

CATCH_REGISTER_LISTENER(ApiTestListener)
