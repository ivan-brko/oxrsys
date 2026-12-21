// SPDX-License-Identifier: MPL-2.0
// The order file that starts a lab run. Format and rules: order.md of the lab contracts.

#pragma once

#include <cstdint>
#include <string>

namespace lab
{

// A fault that a lab run puts into the decoder on purpose, to see the client get over it. Only from an order with the
// optional eighth line decoder_fault=<name>; the bench never writes it. Each happens once per process.
enum class DecoderFault
{
    None,
    RefuseFirstInput,              // refuse_first_input: the first input buffer is refused, as the failed starts saw
    FirstKeyframeWithoutParameters, // first_keyframe_without_parameters: the first keyframe goes in without its first
                                   // parameter set (VPS for H.265), as the slice did in the failed starts
};

struct Order
{
    std::string runId;
    std::string path;       // "none", or the name of the built-in path
    std::string pathSha256; // "none", or its hash
    int64_t createdS = 0;
    int64_t warmupS = 0;
    int64_t endS = 0;
    DecoderFault decoderFault = DecoderFault::None;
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
