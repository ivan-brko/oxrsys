// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <string>
#include <string_view>
#include <vector>

// Tests with the tags chip or smallchip open sessions of the Mac's hardware encoder, and one that hung was followed by a kernel
// panic. Hiding them is not enough, because a filter such as [encoder] takes hidden tests too. One runs only when
// OXRSYS_CHIP_TEST holds exactly its name, so also only one in a process.
namespace chip_test_gate
{
inline bool MayRun(const std::vector<std::string>& tags, std::string_view name, const char* allowed)
{
    for (std::string_view tag : tags)
    {
        while (!tag.empty() && tag.front() == '.')
        {
            tag.remove_prefix(1);
        }
        if (tag == "chip" || tag == "smallchip")
        {
            return allowed != nullptr && name == allowed;
        }
    }
    return true;
}
} // namespace chip_test_gate
