// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <string_view>

// oxrsys_videotoolbox_encoder_tests opens sessions of the Mac's hardware encoder, and a test that hung was followed by a kernel
// panic. Every test of the program is refused, whatever its tags, unless OXRSYS_CHIP_TEST holds exactly its name; so also only
// one runs in a process. A test that needs no encoder belongs into another program, for example oxrsys_graphics_tests.
namespace chip_test_gate
{
inline bool MayRun(std::string_view name, const char* allowed)
{
    return allowed != nullptr && !name.empty() && name == allowed;
}

// oxrsys_runtime_api_tests loads the whole runtime: it opens encoder sessions and listens on the runtime's network port.
inline constexpr const char* kApiTestsPermission = "encoder and network port";
inline bool MayRunApiTests(const char* allowed)
{
    return allowed != nullptr && std::string_view(allowed) == kApiTestsPermission;
}
} // namespace chip_test_gate
