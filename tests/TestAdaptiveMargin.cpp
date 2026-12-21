// SPDX-License-Identifier: MPL-2.0
// The adaptive pick-up margin's controller (lab, phase_margin_adaptive) on its own: raise, decay, clamps, the floor, and
// a steady cause (every third frame late, as another app's 30 Hz GPU work does at 120 Hz) without oscillation.

#include <catch2/catch_test_macros.hpp>

#include "AdaptiveMargin.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <functional>
#include <random>
#include <vector>

using oxrsys::phase_lock::MarginController;
using oxrsys::phase_lock::ClassifyMiss;
using oxrsys::phase_lock::MarginSettings;
using oxrsys::phase_lock::MissKind;
using oxrsys::phase_lock::Sanitized;

namespace
{

constexpr int64_t kMs = 1'000'000;
constexpr int64_t kSecond = 1'000'000'000;
constexpr int64_t kPeriod120 = 8'333'333;

// Frames on a 120 Hz grid; the applied margin follows the wanted one at slew per frame (as the phase lock does); a frame
// is late when late(frame index, applied margin at its start) says so, and its report arrives reportDelay later.
struct Run
{
    std::vector<int64_t> applied; // per frame
    std::vector<int64_t> wanted;
    std::vector<uint32_t> chains; // Totals().chains after each frame
    uint64_t lateFrames = 0;
    std::vector<uint64_t> lateByFrame; // cumulative
};

Run Drive(MarginController& c, int64_t frames, const std::function<bool(int64_t, int64_t)>& late,
          int64_t startAppliedNs, int64_t reportDelayNs = 40 * kMs, int64_t startNs = kSecond)
{
    Run run;
    int64_t applied = startAppliedNs;
    struct Pending
    {
        int64_t arrives;
        int64_t stamp;
    };
    std::deque<Pending> reports;
    for (int64_t i = 0; i < frames; ++i)
    {
        const int64_t now = startNs + i * kPeriod120;
        while (!reports.empty() && reports.front().arrives <= now)
        {
            c.OnMiss(reports.front().stamp);
            reports.pop_front();
        }
        const int64_t slew = c.GetSettings().slewNs;
        const int64_t delta = std::clamp(c.WantedNs() - applied, -slew, slew);
        applied += delta;
        c.Update(now, applied);
        run.applied.push_back(applied);
        run.wanted.push_back(c.WantedNs());
        run.chains.push_back(c.Totals().chains);
        if (late(i, applied))
        {
            ++run.lateFrames;
            reports.push_back({now + reportDelayNs, now});
        }
        run.lateByFrame.push_back(run.lateFrames);
    }
    return run;
}

// Direction changes of the wanted margin (up after down or down after up).
int DirectionChanges(const std::vector<int64_t>& v, size_t from)
{
    int changes = 0, last = 0;
    for (size_t i = from + 1; i < v.size(); ++i)
    {
        const int dir = v[i] > v[i - 1] ? 1 : (v[i] < v[i - 1] ? -1 : 0);
        if (dir != 0)
        {
            changes += last != 0 && dir != last ? 1 : 0;
            last = dir;
        }
    }
    return changes;
}

} // namespace

TEST_CASE("Adaptive margin: settings are clamped, the start is within min and max", "[adaptive-margin]")
{
    MarginSettings s;
    s.minNs = -5;
    s.maxNs = 99 * kMs;
    s.upMisses = 0;
    s.slewNs = 0;
    const MarginSettings clean = Sanitized(s);
    CHECK(clean.minNs == 0);
    CHECK(clean.maxNs == MarginSettings::kMaxMarginNs);
    CHECK(clean.upMisses == 1);
    CHECK(clean.slewNs >= 1'000);

    MarginSettings inverted;
    inverted.minNs = 3 * kMs;
    inverted.maxNs = 2 * kMs;
    CHECK(Sanitized(inverted).maxNs == 3 * kMs);

    MarginSettings d; // defaults: 1-4 ms
    CHECK(MarginController(d, 0).WantedNs() == 1 * kMs);
    CHECK(MarginController(d, 2 * kMs).WantedNs() == 2 * kMs);
    CHECK(MarginController(d, 9 * kMs).WantedNs() == 4 * kMs);
}

TEST_CASE("Adaptive margin: upMisses misses within the window raise it by one step", "[adaptive-margin]")
{
    MarginSettings s; // 4 misses in 500 ms, +1 ms
    MarginController c(s, 1 * kMs);
    c.Update(kSecond, 1 * kMs);
    for (int i = 0; i < 3; ++i)
    {
        c.OnMiss(kSecond + i * 25 * kMs);
    }
    CHECK(c.Update(kSecond + 100 * kMs, 1 * kMs) == 1 * kMs); // 3: not yet
    c.OnMiss(kSecond + 75 * kMs);
    CHECK(c.Update(kSecond + 110 * kMs, 1 * kMs) == 2 * kMs);
    CHECK(c.Totals().ups == 1);

    SECTION("misses spread over more than the window do not")
    {
        MarginController spread(s, 1 * kMs);
        int64_t t = kSecond;
        spread.Update(t, 1 * kMs);
        for (int i = 0; i < 20; ++i)
        {
            spread.OnMiss(t);
            t += 200 * kMs; // 2.5 per window at most
            spread.Update(t, 1 * kMs);
        }
        CHECK(spread.Totals().ups == 0);
        CHECK(spread.WantedNs() == 1 * kMs);
    }
    SECTION("upMisses = 1 raises on every miss (once the last raise is reached)")
    {
        MarginSettings one = s;
        one.upMisses = 1;
        MarginController each(one, 1 * kMs);
        each.Update(kSecond, 1 * kMs);
        each.OnMiss(kSecond);
        CHECK(each.Update(kSecond + kPeriod120, 1 * kMs) == 2 * kMs);
    }
}

TEST_CASE("Adaptive margin: after a raise, misses of frames taken before it was reached do not count", "[adaptive-margin]")
{
    MarginSettings s;
    s.upMisses = 2;
    MarginController c(s, 1 * kMs);
    int64_t t = kSecond;
    c.Update(t, 1 * kMs);
    c.OnMiss(t - 10 * kMs);
    c.OnMiss(t - 5 * kMs);
    CHECK(c.Update(t, 1 * kMs) == 2 * kMs);
    // The grid has not reached 2 ms yet: these frames were taken with less.
    for (int i = 1; i <= 5; ++i)
    {
        c.OnMiss(t + i * kPeriod120);
        CHECK(c.Update(t + i * kPeriod120, 1 * kMs + i * 100'000) == 2 * kMs);
    }
    // Reached at this frame: misses of frames from here on count.
    t += 10 * kPeriod120;
    CHECK(c.Update(t, 2 * kMs) == 2 * kMs);
    c.OnMiss(t - kPeriod120); // taken before
    CHECK(c.Update(t + kPeriod120, 2 * kMs) == 2 * kMs);
    c.OnMiss(t + kPeriod120);
    c.OnMiss(t + 2 * kPeriod120);
    CHECK(c.Update(t + 3 * kPeriod120, 2 * kMs) == 3 * kMs);
    CHECK(c.Totals().misses == 10);
    CHECK(c.Totals().counted == 4);
    CHECK(c.Totals().ups == 2);
}

TEST_CASE("Adaptive margin: clamped at max and min", "[adaptive-margin]")
{
    MarginSettings s;
    s.upMisses = 1;
    s.trialNs = 0; // without the trial (see the trial's tests)
    MarginController c(s, 1 * kMs);
    // Every frame late, whatever the margin: up to max in steps, then it stays there.
    const Run run = Drive(c, 120 * 60, [](int64_t, int64_t) { return true; }, 1 * kMs);
    int64_t highest = 0;
    for (int64_t w : run.wanted)
    {
        highest = std::max(highest, w);
    }
    CHECK(highest == 4 * kMs);
    CHECK(c.WantedNs() == 4 * kMs);
    CHECK(c.Totals().ups == 3);
    CHECK(c.Totals().downs == 0);
    CHECK(c.Totals().saturated > 0);
    CHECK(DirectionChanges(run.wanted, 0) == 0);

    // Never late: down to min, not below.
    MarginController quiet(s, 4 * kMs);
    const Run calm = Drive(quiet, 120 * 120, [](int64_t, int64_t) { return false; }, 4 * kMs);
    CHECK(quiet.WantedNs() == 1 * kMs);
    CHECK(quiet.Totals().downs == 30);
    for (int64_t w : calm.wanted)
    {
        CHECK(w >= 1 * kMs);
    }
}

TEST_CASE("Adaptive margin: decays by the step every interval once quiet, isolated misses allowed", "[adaptive-margin]")
{
    MarginSettings s; // down 100 us per 1 s, quiet 3 s after a raise, at most 2 misses per second
    s.trialNs = 0;    // no step down during a trial: tested with the trial below
    SECTION("from a raise: nothing for the quiet time, then 100 us per second")
    {
        MarginController c(s, 1 * kMs);
        int64_t t = kSecond;
        c.Update(t, 1 * kMs);
        for (int i = 0; i < 4; ++i)
        {
            c.OnMiss(t);
        }
        CHECK(c.Update(t, 1 * kMs) == 2 * kMs);
        const int64_t raisedAt = t;
        int64_t firstDown = 0;
        for (; t < raisedAt + 10 * kSecond; t += kPeriod120)
        {
            c.Update(t, c.WantedNs());
            if (firstDown == 0 && c.WantedNs() < 2 * kMs)
            {
                firstDown = t;
            }
        }
        CHECK(firstDown >= raisedAt + 3 * kSecond);
        CHECK(firstDown < raisedAt + 3 * kSecond + 2 * kPeriod120);
        // 3 s quiet, then one step at 3 s and one each second after: 2.0 -> 1.3 at 10 s.
        CHECK(c.WantedNs() == 2 * kMs - 7 * 100'000);
    }
    SECTION("one miss per second (the baseline of isolated stalls) does not stop it")
    {
        MarginController c(s, 3 * kMs);
        const Run run = Drive(c, 120 * 20, [](int64_t i, int64_t) { return i % 120 == 7; }, 3 * kMs);
        CHECK(c.Totals().ups == 0);
        CHECK(c.WantedNs() < 3 * kMs - 10 * 100'000);
    }
    SECTION("four misses per second stop it")
    {
        MarginController c(s, 3 * kMs);
        Drive(c, 120 * 20, [](int64_t i, int64_t) { return i % 30 == 7; }, 3 * kMs);
        CHECK(c.Totals().ups == 0);
        CHECK(c.Totals().downs == 0);
        CHECK(c.WantedNs() == 3 * kMs);
    }
}

TEST_CASE("Adaptive margin: not back to the margin that failed for the floor hold", "[adaptive-margin]")
{
    MarginSettings s;
    s.trialNs = 0; // the floor alone (a raise without misses after it would not pass its trial)
    MarginController c(s, 2 * kMs);
    int64_t t = kSecond;
    c.Update(t, 2 * kMs);
    for (int i = 0; i < 4; ++i)
    {
        c.OnMiss(t);
    }
    CHECK(c.Update(t, 2 * kMs) == 3 * kMs);
    const int64_t raisedAt = t;
    for (; t < raisedAt + 29 * kSecond; t += kPeriod120)
    {
        c.Update(t, c.WantedNs());
    }
    CHECK(c.WantedNs() == 2 * kMs + 100'000); // a step above the margin that failed
    CHECK(c.Totals().floorHolds > 0);
    for (; t < raisedAt + 32 * kSecond; t += kPeriod120)
    {
        c.Update(t, c.WantedNs());
    }
    CHECK(c.WantedNs() < 2 * kMs + 100'000); // after the hold it probes again
}

// Another app's GPU work at 30 Hz: at 120 Hz every third frame is late unless the margin covers its 2.45 ms. The margin
// climbs over it within a second, stays within one step above it, and probes below it at most once per floor hold.
TEST_CASE("Adaptive margin: a steady late pattern every third frame does not make it oscillate", "[adaptive-margin]")
{
    const int64_t needNs = 2'450'000;
    MarginSettings s;
    MarginController c(s, 1 * kMs);
    const int64_t frames = 120 * 300;
    const Run run = Drive(c, frames, [&](int64_t i, int64_t applied) { return i % 3 == 0 && applied < needNs; },
                          1 * kMs);
    // Over it within a second.
    int64_t over = -1;
    for (size_t i = 0; i < run.applied.size(); ++i)
    {
        if (run.applied[i] >= needNs)
        {
            over = static_cast<int64_t>(i);
            break;
        }
    }
    REQUIRE(over >= 0);
    CHECK(over < 120);
    // From 10 s on (after the first chain's trial and its probe, a step down at 2 ms): within [need - one step down,
    // need + one step up], few direction changes, few misses.
    const size_t from = 120 * 10;
    for (size_t i = from; i < run.wanted.size(); ++i)
    {
        CHECK(run.wanted[i] >= needNs - s.downStepNs);
        CHECK(run.wanted[i] <= needNs + s.upStepNs);
    }
    // A probe below the need at most once per floor hold (30 s): the step below it, the raise, the trial's probe a step
    // down (at the probed margin) and back up: four direction changes a cycle.
    const int changes = DirectionChanges(run.wanted, from);
    CHECK(changes <= 4 * (290 / 30 + 1));
    const uint64_t misses = run.lateByFrame.back() - run.lateByFrame[from - 1];
    const double share = static_cast<double>(misses) / static_cast<double>(frames - static_cast<int64_t>(from));
    CHECK(share < 0.003);
    // At most one raise per floor hold after the first chain, and every chain kept.
    CHECK(c.Totals().ups <= 2 + 300 / 30 + 1);
    CHECK(c.Totals().reverts == 0);
    // Frame by frame: no two chains begin within the floor hold (30 s) after the first one's trial.
    int64_t lastChain = -1;
    for (size_t i = from + 1; i < run.chains.size(); ++i)
    {
        if (run.chains[i] > run.chains[i - 1])
        {
            if (lastChain >= 0)
            {
                CHECK(static_cast<int64_t>(i) - lastChain >= 120 * 30);
            }
            lastChain = static_cast<int64_t>(i);
        }
    }
    CHECK(lastChain >= 0);
}

// The same pattern without the floor (floor hold 0) is the saw tooth the floor is there for: a probe every few seconds.
TEST_CASE("Adaptive margin: without the floor the steady pattern probes far more often", "[adaptive-margin]")
{
    const int64_t needNs = 2'450'000;
    MarginSettings s;
    s.floorHoldNs = 0;
    MarginController c(s, 1 * kMs);
    const Run run = Drive(c, 120 * 300, [&](int64_t i, int64_t applied) { return i % 3 == 0 && applied < needNs; },
                          1 * kMs);
    MarginController held(MarginSettings{}, 1 * kMs);
    const Run withFloor = Drive(held, 120 * 300,
                                [&](int64_t i, int64_t applied) { return i % 3 == 0 && applied < needNs; }, 1 * kMs);
    CHECK(2 * c.Totals().ups > 3 * held.Totals().ups);
    CHECK(run.lateFrames > withFloor.lateFrames);
}

TEST_CASE("Adaptive margin: misses no margin helps with, and keyframes, do not count", "[adaptive-margin]")
{
    const MarginSettings s; // fixable up to 4 ms over the median work
    CHECK(ClassifyMiss(s, false, true, 3'900'000) == MissKind::Fixable);
    CHECK(ClassifyMiss(s, false, true, 4'000'000) == MissKind::Fixable);
    CHECK(ClassifyMiss(s, false, true, 4'000'001) == MissKind::Unfixable);
    CHECK(ClassifyMiss(s, false, true, -500'000) == MissKind::Fixable);
    CHECK(ClassifyMiss(s, false, false, 9'000'000) == MissKind::Unknown);
    CHECK(ClassifyMiss(s, true, true, 1'000'000) == MissKind::Keyframe);
    MarginSettings all = s;
    all.fixableExcessNs = 0;
    all.countKeyframes = true;
    CHECK(ClassifyMiss(all, false, true, 9'000'000) == MissKind::Fixable);
    CHECK(ClassifyMiss(all, true, true, 1'000'000) == MissKind::Fixable);

    MarginController c(s, 1 * kMs);
    c.Update(kSecond, 1 * kMs);
    for (int i = 0; i < 10; ++i)
    {
        c.OnMiss(kSecond + i * kMs, i % 2 == 0 ? MissKind::Unfixable : MissKind::Keyframe);
    }
    CHECK(c.Update(kSecond + 20 * kMs, 1 * kMs) == 1 * kMs);
    CHECK(c.Totals().misses == 10);
    CHECK(c.Totals().counted == 0);
    CHECK(c.Totals().unfixable == 5);
    CHECK(c.Totals().keyframes == 5);
    for (int i = 0; i < 4; ++i)
    {
        c.OnMiss(kSecond + 30 * kMs + i * kMs, i == 0 ? MissKind::Unknown : MissKind::Fixable);
    }
    CHECK(c.Update(kSecond + 40 * kMs, 1 * kMs) == 2 * kMs);
    CHECK(c.Totals().counted == 4);
    CHECK(c.Totals().unknown == 1);
}

// Random misses a margin does not cure (stalls within the fixable limit but longer than the margin), at the rates of the
// runs: the trial undoes each chain of raises, and the block keeps the margin near its minimum.
TEST_CASE("Adaptive margin: a raise that does not pay is undone", "[adaptive-margin]")
{
    for (double perSecond : {1.35, 2.0, 3.0})
    {
        for (uint32_t seed : {1u, 2u, 3u})
        {
            MarginController c(MarginSettings{}, 1 * kMs);
            std::mt19937 rng(seed);
            std::uniform_real_distribution<double> unit(0.0, 1.0);
            const Run run = Drive(c, 120 * 600, [&](int64_t, int64_t) { return unit(rng) < perSecond / 120.0; },
                                  1 * kMs);
            double sum = 0;
            for (int64_t a : run.applied)
            {
                sum += static_cast<double>(a);
            }
            const double meanMs = sum / static_cast<double>(run.applied.size()) / 1e6;
            INFO(perSecond << " misses/s seed " << seed << ": mean margin " << meanMs << " ms, ups " << c.Totals().ups
                           << " reverts " << c.Totals().reverts << " kept " << c.Totals().kept);
            // At the runs' rates, if every miss were within the fixable limit (most are not: those are not counted).
            CHECK(meanMs < (perSecond <= 2.0 ? 1.3 : 1.6));
            CHECK(c.Totals().kept <= c.Totals().reverts + 1);
        }
    }
}

// The same pattern as above, but starting after a clean minute: the chain is kept (by its trial or its probe).
TEST_CASE("Adaptive margin: an episode that begins with the chain is kept", "[adaptive-margin]")
{
    const int64_t needNs = 2'450'000;
    MarginController c(MarginSettings{}, 1 * kMs);
    const int64_t onset = 120 * 60;
    const Run run = Drive(c, 120 * 120,
                          [&](int64_t i, int64_t applied) { return i >= onset && i % 3 == 0 && applied < needNs; },
                          1 * kMs);
    INFO("ups " << c.Totals().ups << " kept " << c.Totals().kept << " reverts " << c.Totals().reverts);
    CHECK(c.Totals().reverts == 0);
    CHECK(c.Totals().kept >= 1);
    // Over the need from a second after the onset, but for the probe a step down (until a few misses show it) and
    // the step below the need once per floor hold.
    size_t below = 0, count = 0;
    for (size_t i = static_cast<size_t>(onset + 120); i < run.applied.size(); ++i)
    {
        below += run.applied[i] < needNs - MarginSettings{}.downStepNs ? 1 : 0;
        ++count;
    }
    INFO("frames below the need " << below << " of " << count);
    CHECK(below < count / 50);
    const uint64_t misses = run.lateByFrame.back() - run.lateByFrame[static_cast<size_t>(onset)];
    INFO("misses after the onset " << misses);
    CHECK(misses < 60);
}

// The trial on, every frame late whatever the margin: the chains climb to the max and no further, and the probes find
// the max no better than a step below it.
TEST_CASE("Adaptive margin: with the trial, still clamped at max", "[adaptive-margin]")
{
    MarginSettings s;
    MarginController c(s, 1 * kMs);
    const Run run = Drive(c, 120 * 120, [](int64_t, int64_t) { return true; }, 1 * kMs);
    int64_t highest = 0;
    for (size_t i = 0; i < run.wanted.size(); ++i)
    {
        highest = std::max(highest, run.wanted[i]);
        CHECK(run.applied[i] <= s.maxNs);
        CHECK(run.applied[i] >= s.minNs);
    }
    CHECK(highest == s.maxNs);
    CHECK(c.Totals().saturated > 0);
    CHECK(c.Totals().reverts > 0);
    CHECK(c.Totals().kept == 0);
}

// Review round 2: a background miss extends a chain past what an episode needs (2.4 -> 3.4 -> 4.0 for a need of
// 2.45 ms). The probe a step down from the top finds the step useless; undoing more than that step would leave the
// margin under the need with raises blocked. Undone step by step, it stops where the next step down pays.
TEST_CASE("Adaptive margin: undoing a chain stops above an episode's need", "[adaptive-margin]")
{
    const int64_t needNs = 2'450'000;
    MarginController c(MarginSettings{}, 1 * kMs);
    std::mt19937 rng(4);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    // Two background misses right after the episode is covered make the chain go on to the max.
    const Run run = Drive(c, 120 * 120,
                          [&](int64_t i, int64_t applied) {
                              const bool episode = i % 3 == 0 && applied < needNs;
                              const bool push = i >= 40 && i < 40 + 12 * 4 && i % 12 == 0;
                              return episode || push;
                          },
                          1 * kMs);
    size_t below = 0;
    int64_t lowest = run.wanted.back();
    for (size_t i = 120 * 2; i < run.applied.size(); ++i)
    {
        below += run.applied[i] < needNs - MarginSettings{}.downStepNs ? 1 : 0;
        lowest = std::min(lowest, run.wanted[i]);
    }
    INFO("ups " << c.Totals().ups << " reverts " << c.Totals().reverts << " kept " << c.Totals().kept
                << " frames below the need " << below << " lowest " << lowest);
    CHECK(c.Totals().ups >= 3);
    CHECK(c.Totals().reverts >= 1);
    CHECK(below < run.applied.size() / 50);
    // A probe goes one step below the margin it tests, never back to where the chain began (1 ms).
    CHECK(lowest >= needNs - MarginSettings{}.upStepNs);
    CHECK(run.wanted.back() >= needNs - MarginSettings{}.downStepNs);
}

// After a chain is undone, raises above its start are blocked; an episode that begins then (30 Hz contention: misses
// at four times the raising rate) lifts the block within about a second.
TEST_CASE("Adaptive margin: an episode lifts the block of an undone chain", "[adaptive-margin]")
{
    const int64_t needNs = 2'450'000;
    MarginController c(MarginSettings{}, 1 * kMs);
    const int64_t onset = 120 * 20;
    // A burst of four misses at 2 s (the chain), then at the same rate whatever the margin until 18 s: undone.
    const Run run = Drive(c, 120 * 60,
                          [&](int64_t i, int64_t applied) {
                              const bool background = i >= 240 && i < 120 * 18 && i % 30 == 0;
                              const bool burst = i >= 240 && i < 252;
                              const bool episode = i >= onset && i % 3 == 0 && applied < needNs;
                              return background || burst || episode;
                          },
                          1 * kMs);
    REQUIRE(c.Totals().reverts >= 1);
    int64_t covered = -1;
    for (size_t i = static_cast<size_t>(onset); i < run.applied.size() && covered < 0; ++i)
    {
        covered = run.applied[i] >= needNs ? static_cast<int64_t>(i) - onset : -1;
    }
    INFO("covered " << covered / 120.0 << " s after the onset; lifted " << c.Totals().lifted << " blocked "
                    << c.Totals().blocked);
    REQUIRE(covered >= 0);
    CHECK(covered < 120 * 2);
}
