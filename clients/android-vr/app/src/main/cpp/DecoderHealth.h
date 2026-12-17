// SPDX-License-Identifier: MPL-2.0
// When the client gives up on its video decoder and builds a new one. Pure rules, no Android: lab/tests/lab_test.cpp.
//
// Two starts on 17 Dec 2026 never showed a picture: the decoder took a keyframe without one of its parameter sets and
// then neither took input nor gave output for 80 s. Packets kept arriving, so the client only asked for keyframes,
// and every one was refused. A decoder in that state is not waited for.

#pragma once

#include <cstdint>

namespace oxr::decoder_health
{

// A whole keyframe (parameter sets and slice in one buffer) went in and nothing came out for this long. A working
// Quest decoder gives its first picture 25 to 37 ms after the first keyframe.
constexpr int64_t kNoPictureAfterKeyframeNs = 500'000'000;
// Input buffers refused without a single one taken in between, from the first refusal to the latest.
constexpr int64_t kInputRefusedNs = 1'000'000'000;
// The app takes pictures out of the decoder's image reader only while it draws. Without that the reader fills up and
// the decoder stops too, so then only an error counts. Drawn within this long counts as drawing.
constexpr int64_t kDrawingNs = 200'000'000;
// At most one new decoder this often, so that a decoder that fails again at once does not cost a rebuild per frame.
constexpr int64_t kRebuildIntervalNs = 1'000'000'000;

// Steady-clock nanoseconds; 0 means "not now".
struct State
{
    bool failed = false;                     // a call returned an error, not "try again later"
    int64_t keyframeWithoutOutputNs = 0;     // the oldest whole keyframe since the last output
    int64_t inputRefusedFirstNs = 0;         // first refused input buffer since the last one taken
    int64_t inputRefusedLastNs = 0;          // latest refused input buffer
};

enum class Rebuild
{
    No,
    Failed,
    NoPictureAfterKeyframe,
    InputRefused,
};

// lastDrawNs: when the app last asked the decoder for a picture to draw. 0: never.
inline Rebuild Evaluate(const State& state, int64_t nowNs, int64_t lastRebuildNs, int64_t lastDrawNs)
{
    if (lastRebuildNs != 0 && nowNs - lastRebuildNs < kRebuildIntervalNs)
    {
        return Rebuild::No;
    }
    if (state.failed)
    {
        return Rebuild::Failed;
    }
    if (lastDrawNs == 0 || nowNs - lastDrawNs > kDrawingNs)
    {
        return Rebuild::No;
    }
    if (state.keyframeWithoutOutputNs != 0 && nowNs - state.keyframeWithoutOutputNs >= kNoPictureAfterKeyframeNs)
    {
        return Rebuild::NoPictureAfterKeyframe;
    }
    if (state.inputRefusedFirstNs != 0 && state.inputRefusedLastNs - state.inputRefusedFirstNs >= kInputRefusedNs)
    {
        return Rebuild::InputRefused;
    }
    return Rebuild::No;
}

inline const char* Text(Rebuild rebuild)
{
    switch (rebuild)
    {
        case Rebuild::Failed:
            return "it reported an error";
        case Rebuild::NoPictureAfterKeyframe:
            return "no picture 500 ms after a whole keyframe";
        case Rebuild::InputRefused:
            return "it refused input for 1 s";
        case Rebuild::No:
        default:
            return "no reason";
    }
}

} // namespace oxr::decoder_health
