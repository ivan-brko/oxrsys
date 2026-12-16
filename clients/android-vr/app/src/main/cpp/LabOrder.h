// SPDX-License-Identifier: MPL-2.0
// The order file that starts a lab run. Format and rules: order.md of the lab contracts.

#pragma once

#include <cstdint>
#include <string>

namespace lab
{

struct Order
{
    std::string runId;
    std::string path;       // "none", or the name of the built-in path
    std::string pathSha256; // "none", or its hash
    int64_t createdS = 0;
    int64_t warmupS = 0;
    int64_t endS = 0;
};

enum class OrderResult
{
    None,    // no file: a normal start
    Refused, // the reason says why
    Accepted,
};

// The path that this build can play. A build without path code has none.
struct BuiltInPath
{
    const char* name = nullptr;
    const char* sha256 = nullptr;
};

// Reads the order and deletes it, right or wrong. An order that cannot be deleted is refused: it would count again at
// the next start. nowS is the headset's wall clock in Unix seconds.
OrderResult TakeOrder(const char* file, int64_t nowS, const BuiltInPath& builtIn, Order* order, std::string* reason);

} // namespace lab
