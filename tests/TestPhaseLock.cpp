// SPDX-License-Identifier: MPL-2.0
// The phase lock against a simulated headset: two clocks that drift, a pipeline with jitter, reports that arrive late,
// get lost or stop, and a headset at another rate.

#include <catch2/catch_test_macros.hpp>

#include "PhaseLock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using oxrsys::phase_lock::Controller;
using oxrsys::phase_lock::GiveUpReason;
using oxrsys::phase_lock::Report;
using oxrsys::phase_lock::Settings;
using oxrsys::phase_lock::State;
using oxrsys::phase_lock::Wrap;

namespace
{

constexpr int64_t kPeriod = 11'111'111; // 90 Hz on the Mac's grid
constexpr int64_t kPeriod120 = 8'333'333;
constexpr int64_t kPeriod72 = 13'888'889;

struct Scenario
{
    double driftPpm = 40.0;          // the headset's refresh is slower by this much, seen on the Mac's clock
    int64_t questPeriod = kPeriod;   // before the drift
    double seconds = 120.0;
    int64_t pipelineNs = 40'000'000; // Mac frame start to decoder output
    double jitterMs = 0.5;           // normal jitter of the pipeline
    double tailShare = 0.0;          // share of pictures with an extra exponential delay
    double tailMeanMs = 0.0;
    double wakeJitterMs = 0.3;       // the Mac's sleep wakes late by up to this (uniform)
    int64_t acquireAfterWakeNs = 400'000;
    int64_t reportDelayNs = 2'000'000; // from the pick-up to the Mac
    double reportLoss = 0.0;
    double reportsStopAt = -1.0;     // seconds; -1 never
    double reportsResumeAt = -1.0;
    bool reports = true;
    double resetGridAt = -1.0;       // a hitch: the grid is seeded anew
    int64_t firstQuestWake = 3'700'000;
    uint32_t seed = 1;
    int64_t stuckReportNs = -1;      // >= 0: every report says this, whatever the grid does (a stuck stamp)
    double stuckFromSeconds = 0;     // the stamp sticks from this time on
    int64_t usableAfterOutputNs = 0; // a picture can be picked up only this long after its output stamp
    double reconnectEverySeconds = 0; // > 0: a new connection this often (ForgetReports, as on every Connected)
    int64_t macPeriod = kPeriod;     // the Mac's grid (the negotiated refresh)
    // The headset's runtime moves the app's wake-up later at start (Quest 3, 18 December 2026: VrApi Prd 29 -> 23 ms,
    // display - wake 27.2 -> 19.8 ms in about 8 s): wake += rampNs x (1 - e^(-t/tau)), scaled to reach rampNs at
    // rampEndSeconds. The refreshes themselves (display times) do not move.
    int64_t wakeRampNs = 0;
    double wakeRampTauSeconds = 3.0;
    double wakeRampEndSeconds = 8.0;
    // The same later in the session (Meta changes Prd or CFL): from wakeChangeAtSeconds on, + wakeChangeNs the same way.
    int64_t wakeChangeNs = 0;
    double wakeChangeAtSeconds = -1.0;
    double wakeChangeTauSeconds = 1.0;
    int64_t wakeLeadNs = 27'200'000; // predicted display time - wake before any ramp or change
    bool reportWakeLead = false;     // the reports carry it (FrameTiming version 2)
    double reconnectAtSeconds = -1;  // >= 0: one new connection then, its headset waking reconnectPhaseJumpNs later
    int64_t reconnectPhaseJumpNs = 0;
    int64_t lyingLeadNs = 0;         // > 0: the reported lead swings by this much every 7 s, whatever the wake does
    // The Mac's pipeline: its median wanders in steps of this size (random, every pipelineStepEverySeconds on
    // average, within +-pipelineStepMaxNs), as in the runs of 18 December.
    int64_t pipelineStepNs = 0;
    double pipelineStepEverySeconds = 3.0;
    int64_t pipelineStepMaxNs = 1'000'000;
    double appSkipShare = 0.0;       // the app submits no frame for this share of the grid's frames
    bool noteSent = false;           // the Mac tells the controller which frames it sent (Controller::NoteSent)
};

struct Result
{
    std::vector<int64_t> steps;
    std::vector<int64_t> frameTimes;      // Mac frame starts (deadline grid, before the wake jitter)
    std::vector<int64_t> pickupWaits;     // acquire minus decode, for the pictures shown, with time of acquire
    std::vector<int64_t> pickupTimes;
    std::vector<int64_t> decodedBeforeWake;
    int64_t refreshes = 0;
    int64_t refreshesWithoutNewPicture = 0;
    int64_t refreshesSince = 0;           // after the settle time
    int64_t repeatsSince = 0;
    std::vector<State> states;
    std::vector<int64_t> offsets;         // the controller's offset after each frame
    std::vector<bool> adaptationIdle;     // the controller's AdaptationIdle() after each frame
    std::vector<int64_t> targets;         // the controller's TargetNs() after each frame
    std::vector<int64_t> wakeShift;       // the headset's wake-up shift at each frame (ramp and change)
    Controller* controller = nullptr;
};

double Median(std::vector<int64_t> v)
{
    if (v.empty())
    {
        return NAN;
    }
    std::sort(v.begin(), v.end());
    return static_cast<double>(v[v.size() / 2]);
}

double Quantile(std::vector<int64_t> v, double q)
{
    if (v.empty())
    {
        return NAN;
    }
    std::sort(v.begin(), v.end());
    return static_cast<double>(v[std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())))]);
}

// Everything in Mac clock nanoseconds. The headset's refresh is questPeriod * (1 + drift).
Result Simulate(const Scenario& s, Controller& controller, double settleSeconds = 20.0)
{
    Result r;
    r.controller = &controller;
    std::mt19937 rng(s.seed);
    std::normal_distribution<double> jitter(0.0, s.jitterMs * 1e6);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::exponential_distribution<double> tail(s.tailMeanMs > 0 ? 1.0 / (s.tailMeanMs * 1e6) : 1.0);

    const double questPeriod = static_cast<double>(s.questPeriod) * (1.0 + s.driftPpm * 1e-6);
    const int64_t macPeriod = s.macPeriod;
    const int64_t end = static_cast<int64_t>(s.seconds * 1e9);
    const int64_t settle = static_cast<int64_t>(settleSeconds * 1e9);

    struct Picture
    {
        int64_t decodedAt;
        int64_t presentationTime;
    };
    std::deque<Picture> inFlight; // sorted by decode time is not guaranteed: kept as a list
    struct Pending
    {
        int64_t arrives;
        Report report;
    };
    std::deque<Pending> reports;

    int64_t deadline = 0;
    int64_t questWakeIndex = 0;
    uint32_t refreshesSinceShown = 0;
    // The wake-up's shift at time t (Mac clock): the start-up ramp and a later change.
    auto wakeShift = [&](int64_t t) {
        const double seconds = static_cast<double>(t) / 1e9;
        double shift = 0.0;
        if (s.wakeRampNs != 0)
        {
            const double x = std::min(std::max(seconds, 0.0), s.wakeRampEndSeconds);
            shift += static_cast<double>(s.wakeRampNs) * (1.0 - std::exp(-x / s.wakeRampTauSeconds)) /
                     (1.0 - std::exp(-s.wakeRampEndSeconds / s.wakeRampTauSeconds));
        }
        if (s.wakeChangeNs != 0 && s.wakeChangeAtSeconds >= 0 && seconds >= s.wakeChangeAtSeconds)
        {
            shift += static_cast<double>(s.wakeChangeNs) *
                     (1.0 - std::exp(-(seconds - s.wakeChangeAtSeconds) / s.wakeChangeTauSeconds));
        }
        return static_cast<int64_t>(std::llround(shift));
    };
    int64_t firstQuestWake = s.firstQuestWake;
    bool reconnected = false;
    auto questRefresh = [&](int64_t k) {
        return firstQuestWake + static_cast<int64_t>(std::llround(questPeriod * static_cast<double>(k)));
    };
    auto questWake = [&](int64_t k) { return questRefresh(k) + wakeShift(questRefresh(k)); };
    std::uniform_real_distribution<double> stepClock(0.0, 1.0);
    std::normal_distribution<double> leadJitter(0.0, 150'000.0);
    int64_t pipelineShift = 0;
    int64_t nextPipelineStep =
        s.pipelineStepNs > 0 ? static_cast<int64_t>(s.pipelineStepEverySeconds * 1e9 * 2 * stepClock(rng)) : -1;
    bool resetDone = false;
    int64_t nextReconnect = s.reconnectEverySeconds > 0 ? static_cast<int64_t>(s.reconnectEverySeconds * 1e9) : -1;

    while (deadline < end)
    {
        // The Mac's frame: it wakes a little after its deadline.
        const int64_t frameStart = deadline + static_cast<int64_t>(unit(rng) * s.wakeJitterMs * 1e6);

        // First the headset's refreshes up to this time: pick-ups and reports.
        while (questWake(questWakeIndex) + s.acquireAfterWakeNs <= frameStart)
        {
            const int64_t wake = questWake(questWakeIndex);
            const int64_t acquire = wake + s.acquireAfterWakeNs;
            // The newest picture decoded before the acquire is shown; older ones are dropped.
            const Picture* newest = nullptr;
            for (const Picture& p : inFlight)
            {
                if (p.decodedAt + s.usableAfterOutputNs <= acquire &&
                    (newest == nullptr || p.decodedAt > newest->decodedAt))
                {
                    newest = &p;
                }
            }
            ++r.refreshes;
            ++refreshesSinceShown;
            const bool measured = wake >= settle;
            r.refreshesSince += measured ? 1 : 0;
            if (newest == nullptr)
            {
                ++r.refreshesWithoutNewPicture;
                r.repeatsSince += measured ? 1 : 0;
            }
            else
            {
                const Picture shown = *newest;
                inFlight.erase(std::remove_if(inFlight.begin(), inFlight.end(),
                                              [&](const Picture& p) {
                                                  return p.decodedAt + s.usableAfterOutputNs <= acquire;
                                              }),
                               inFlight.end());
                r.pickupWaits.push_back(acquire - shown.decodedAt);
                r.pickupTimes.push_back(acquire);
                r.decodedBeforeWake.push_back(wake - shown.decodedAt);
                const uint32_t refreshes = refreshesSinceShown;
                refreshesSinceShown = 0;
                const double t = static_cast<double>(acquire) / 1e9;
                const bool stopped = s.reportsStopAt >= 0 && t >= s.reportsStopAt &&
                                     (s.reportsResumeAt < 0 || t < s.reportsResumeAt);
                if (s.reports && !stopped && unit(rng) >= s.reportLoss)
                {
                    Report report;
                    report.presentationTimeNs = shown.presentationTime / 1000 * 1000; // microseconds on the way
                    // The headset measures on its own clock: the drift changes 11 ms by 0.4 us, kept for honesty.
                    report.decodedBeforeWakeNs = static_cast<int64_t>(
                        std::llround(static_cast<double>(wake - shown.decodedAt) / (1.0 + s.driftPpm * 1e-6)));
                    if (s.stuckReportNs >= 0 && t >= s.stuckFromSeconds)
                    {
                        report.decodedBeforeWakeNs = s.stuckReportNs;
                    }
                    report.displayPeriodNs = s.questPeriod;
                    report.refreshes = refreshes;
                    if (s.reportWakeLead)
                    {
                        // Measured on the headset like decodedBeforeWake; the wake-up itself jitters a little.
                        report.wakeLeadNs = s.wakeLeadNs - (wake - questRefresh(questWakeIndex)) +
                                            static_cast<int64_t>(leadJitter(rng));
                        if (s.lyingLeadNs > 0)
                        {
                            report.wakeLeadNs = s.wakeLeadNs + ((acquire / 7'000'000'000) % 2 == 0 ? 0 : -s.lyingLeadNs);
                        }
                    }
                    reports.push_back({acquire + s.reportDelayNs, report});
                }
            }
            ++questWakeIndex;
        }
        while (!reports.empty() && reports.front().arrives <= frameStart)
        {
            controller.Push(reports.front().report);
            reports.pop_front();
        }

        if (s.resetGridAt >= 0 && !resetDone && static_cast<double>(frameStart) / 1e9 >= s.resetGridAt)
        {
            resetDone = true;
            controller.ResetGrid();
            deadline += macPeriod / 3; // the new grid has another phase
        }

        if (s.reconnectAtSeconds >= 0 && !reconnected && static_cast<double>(frameStart) / 1e9 >= s.reconnectAtSeconds)
        {
            reconnected = true;
            controller.ForgetReports();
            // The new connection's headset wakes at another phase: shift its refresh grid, keeping the index.
            firstQuestWake += s.reconnectPhaseJumpNs;
            reports.clear();
        }
        if (nextReconnect >= 0 && frameStart >= nextReconnect)
        {
            controller.ForgetReports();
            nextReconnect += static_cast<int64_t>(s.reconnectEverySeconds * 1e9);
        }
        const int64_t step = controller.OnFrame(frameStart, macPeriod);
        r.steps.push_back(step);
        r.frameTimes.push_back(deadline);
        r.states.push_back(controller.CurrentState());
        r.offsets.push_back(controller.OffsetNs());
        r.adaptationIdle.push_back(controller.AdaptationIdle());
        r.targets.push_back(controller.TargetNs());
        r.wakeShift.push_back(wakeShift(frameStart));

        if (nextPipelineStep >= 0 && frameStart >= nextPipelineStep)
        {
            const int64_t step = unit(rng) < 0.5 ? -s.pipelineStepNs : s.pipelineStepNs;
            pipelineShift = std::clamp(pipelineShift + step, -s.pipelineStepMaxNs, s.pipelineStepMaxNs);
            nextPipelineStep += static_cast<int64_t>(s.pipelineStepEverySeconds * 1e9 * 2 * stepClock(rng));
        }
        // The picture of this frame: submitted 2 ms after the start, decoded after the pipeline.
        double delay = static_cast<double>(s.pipelineNs + pipelineShift) + jitter(rng);
        if (s.tailShare > 0 && unit(rng) < s.tailShare)
        {
            delay += tail(rng);
        }
        if (s.appSkipShare <= 0 || unit(rng) >= s.appSkipShare)
        {
            inFlight.push_back({frameStart + static_cast<int64_t>(delay), frameStart + 2'000'000});
            if (s.noteSent)
            {
                controller.NoteSent(frameStart + 2'000'000);
            }
        }

        deadline += macPeriod + step;
    }
    return r;
}

// The hard bound on the grid's moves from the seed: the start-up hold (half a period + holdAllowance, once), then one
// period + 200 ppm of the time since the hold ended (less than the time since the seed).
double AllowedMoveNs(int64_t sinceSeedNs, int64_t periodNs)
{
    const Settings settings;
    return static_cast<double>(periodNs / 2 + settings.holdAllowanceNs) + settings.budgetPeriods * static_cast<double>(periodNs) +
           settings.budgetPpm * 1e-6 * static_cast<double>(sinceSeedNs);
}

std::vector<int64_t> After(const Result& r, int64_t fromNs, const std::vector<int64_t>& values)
{
    std::vector<int64_t> out;
    for (size_t i = 0; i < values.size(); ++i)
    {
        if (r.pickupTimes[i] >= fromNs)
        {
            out.push_back(values[i]);
        }
    }
    return out;
}

// How far the Mac's grid got ahead of (negative) or behind the headset's refresh from fromNs to the end: with the phase
// held, never more than the wander of the lock, however long the run. A grid that ran faster or slower on average would
// slip by whole milliseconds per minute (40 ppm: 2.4 ms per minute).
double PhaseSlipNs(const Result& r, int64_t fromNs, double questPeriod)
{
    size_t first = 0;
    while (first < r.frameTimes.size() && r.frameTimes[first] < fromNs)
    {
        ++first;
    }
    const size_t last = r.frameTimes.size() - 1;
    return static_cast<double>(r.frameTimes[last] - r.frameTimes[first]) -
           questPeriod * static_cast<double>(last - first);
}

} // namespace

TEST_CASE("Phase lock wraps errors into half a period on each side", "[phase-lock]")
{
    CHECK(Wrap(0, kPeriod) == 0);
    CHECK(Wrap(1'000'000, kPeriod) == 1'000'000);
    CHECK(Wrap(kPeriod - 200'000, kPeriod) == -200'000);
    CHECK(Wrap(-200'000, kPeriod) == -200'000);
    CHECK(Wrap(-kPeriod - 200'000, kPeriod) == -200'000);
    CHECK(Wrap(3 * kPeriod + 5, kPeriod) == 5);
    for (int64_t x = -3 * kPeriod; x < 3 * kPeriod; x += 777'777)
    {
        const int64_t w = Wrap(x, kPeriod);
        CHECK(w >= -kPeriod / 2 - 1);
        CHECK(w < kPeriod / 2 + 1);
        CHECK((x - w) % kPeriod == 0);
    }
}

TEST_CASE("Phase lock locks onto a headset that drifts by +40 ppm", "[phase-lock]")
{
    for (uint32_t seed = 1; seed <= 3; ++seed)
    {
        Scenario s;
        s.seed = seed;
        Controller controller;
        const Result r = Simulate(s, controller);
        const int64_t settled = 20'000'000'000;
        const auto waits = After(r, settled, r.pickupWaits);
        const auto before = After(r, settled, r.decodedBeforeWake);
        INFO("seed " << seed);
        // decoded 1-2 ms before the wake-up, plus the 0.4 ms from the wake to the pick-up
        CHECK(Median(before) > 0.9e6);
        CHECK(Median(before) < 2.1e6);
        CHECK(Median(waits) < 2.6e6);
        CHECK(Quantile(waits, 0.95) < 3.6e6);
        // hardly a repeated refresh any more
        CHECK(static_cast<double>(r.repeatsSince) < 0.01 * static_cast<double>(r.refreshesSince));
        // on average exactly the headset's period, no faster and no slower
        CHECK(std::fabs(PhaseSlipNs(r, settled, kPeriod * (1.0 + 40e-6))) < 1.0e6);
        // no frame moved by more than the bound
        for (int64_t step : r.steps)
        {
            REQUIRE(std::llabs(step) <= 100'000);
        }
        CHECK(r.states.back() == State::Locked);
        CHECK(controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock follows a drift of -40 ppm and a faster headset clock too", "[phase-lock]")
{
    for (double ppm : {-40.0, 150.0, -150.0})
    {
        Scenario s;
        s.driftPpm = ppm;
        Controller controller;
        const Result r = Simulate(s, controller);
        const int64_t settled = 20'000'000'000;
        INFO("drift " << ppm);
        CHECK(Median(After(r, settled, r.decodedBeforeWake)) > 0.9e6);
        CHECK(Median(After(r, settled, r.decodedBeforeWake)) < 2.1e6);
        CHECK(static_cast<double>(r.repeatsSince) < 0.01 * static_cast<double>(r.refreshesSince));
        CHECK(std::fabs(PhaseSlipNs(r, settled, kPeriod * (1.0 + ppm * 1e-6))) < 1.0e6);
        CHECK(controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock from every starting phase", "[phase-lock]")
{
    for (int64_t first = 0; first < kPeriod; first += kPeriod / 12)
    {
        Scenario s;
        s.firstQuestWake = first;
        s.seconds = 40.0;
        Controller controller;
        const Result r = Simulate(s, controller, 10.0);
        INFO("first wake " << first);
        // Locked within 10 s from any phase: at most 0.1 ms per frame is 9 ms per second.
        CHECK(Median(After(r, 10'000'000'000, r.decodedBeforeWake)) > 0.9e6);
        CHECK(Median(After(r, 10'000'000'000, r.decodedBeforeWake)) < 2.1e6);
        CHECK(controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock without reports keeps today's grid", "[phase-lock]")
{
    Scenario s;
    s.reports = false;
    s.seconds = 30.0;
    Controller controller;
    const Result r = Simulate(s, controller);
    for (int64_t step : r.steps)
    {
        REQUIRE(step == 0);
    }
    CHECK(r.states.back() == State::NoData);
    CHECK(PhaseSlipNs(r, 0, kPeriod) == 0.0);
    // the old behaviour: a random phase, and the beat repeats frames
    CHECK(r.refreshesWithoutNewPicture > 0);
}

TEST_CASE("Phase lock holds the grid when reports stop and locks again when they return", "[phase-lock]")
{
    Scenario s;
    s.reportsStopAt = 30.0;
    s.reportsResumeAt = 70.0;
    s.seconds = 100.0;
    Controller controller;
    const Result r = Simulate(s, controller);
    // After 0.5 s without reports nothing moves, and after 3 s the old reports are forgotten.
    size_t held = 0, frozen = 0;
    for (size_t i = 0; i < r.frameTimes.size(); ++i)
    {
        const double t = static_cast<double>(r.frameTimes[i]) / 1e9;
        if (t > 31.0 && t < 70.0)
        {
            ++held;
            frozen += r.steps[i] == 0 ? 1 : 0;
            if (t > 33.5)
            {
                CHECK(r.states[i] == State::NoData);
            }
        }
    }
    CHECK(held > 3000);
    CHECK(frozen == held);
    // 40 s at 40 ppm moves the phase by 1.6 ms: back on target after the reports return.
    CHECK(Median(After(r, 85'000'000'000, r.decodedBeforeWake)) > 0.9e6);
    CHECK(Median(After(r, 85'000'000'000, r.decodedBeforeWake)) < 2.1e6);
    CHECK(r.states.back() == State::Locked);
}

TEST_CASE("Phase lock tolerates lost and late reports", "[phase-lock]")
{
    Scenario s;
    s.reportLoss = 0.3;
    s.reportDelayNs = 30'000'000; // three frames
    Controller controller;
    const Result r = Simulate(s, controller);
    CHECK(Median(After(r, 20'000'000'000, r.decodedBeforeWake)) > 0.9e6);
    CHECK(Median(After(r, 20'000'000'000, r.decodedBeforeWake)) < 2.1e6);
    CHECK(static_cast<double>(r.repeatsSince) < 0.01 * static_cast<double>(r.refreshesSince));
}

TEST_CASE("Phase lock raises its target when the decoder has a long tail", "[phase-lock]")
{
    Scenario s;
    s.jitterMs = 0.6;
    s.tailShare = 0.15;
    s.tailMeanMs = 1.5;
    s.seconds = 180.0;
    Controller fixedTarget(Settings{.minTargetNs = 1'500'000, .maxTargetNs = 1'500'000});
    // (designated initialisers keep the other defaults)
    const Result fixed = Simulate(s, fixedTarget, 60.0);
    Controller adaptive;
    const Result adapted = Simulate(s, adaptive, 60.0);
    INFO("repeats fixed " << fixed.repeatsSince << " adaptive " << adapted.repeatsSince << " of "
                          << adapted.refreshesSince << ", target " << adaptive.TargetNs());
    CHECK(adaptive.TargetNs() > 1'500'000);
    CHECK(adapted.repeatsSince < fixed.repeatsSince);
    CHECK(static_cast<double>(adapted.repeatsSince) < 0.05 * static_cast<double>(adapted.refreshesSince));
    // still far below today's random wait of about 5 ms
    CHECK(Median(After(adapted, 60'000'000'000, adapted.pickupWaits)) < 4.0e6);
}

TEST_CASE("Phase lock lowers its target again on a quiet decoder", "[phase-lock]")
{
    Scenario s;
    s.jitterMs = 0.2;
    s.seconds = 60.0;
    Controller controller(Settings{.targetNs = 2'500'000});
    Simulate(s, controller);
    CHECK(controller.TargetNs() < 2'500'000);
    CHECK(controller.TargetNs() >= 1'000'000);
}

// A picture usable only L ms after its output stamp (release to the surface, the ImageReader queue): the stamp says it
// was early enough when it was not. With the target capped at 2.5 ms the lock sat at the worst phase from
// L = 2 ms on. Now the target goes up to 5 ms, and the lock gives up where even that is worse than no lock.
TEST_CASE("Phase lock raises its target for a picture that is usable late, or gives up", "[phase-lock]")
{
    for (int64_t lag : {2'000'000LL, 3'000'000LL})
    {
        Scenario s;
        s.jitterMs = 0.6;
        s.usableAfterOutputNs = lag;
        s.seconds = 300.0;
        Controller on;
        const Result locked = Simulate(s, on, 90.0);
        s.reports = false;
        Controller off;
        const Result free = Simulate(s, off, 90.0);
        const double repeatsOn = static_cast<double>(locked.repeatsSince) / static_cast<double>(locked.refreshesSince);
        const double repeatsOff = static_cast<double>(free.repeatsSince) / static_cast<double>(free.refreshesSince);
        const double waitOn = Median(After(locked, 90'000'000'000, locked.pickupWaits));
        const double waitOff = Median(After(free, 90'000'000'000, free.pickupWaits));
        INFO("L " << lag << ": target " << on.TargetNs() << ", repeats on " << repeatsOn << " off " << repeatsOff
                  << ", pickup wait on " << waitOn << " off " << waitOff << ", gave up " << on.GiveUps());
        // Up to the old cap at least (v3: the slower locked loop ends one step lower at L = 2 ms, 2.5 instead of 2.75,
        // at the same latency counting a repeat as a period: 3.59 against 3.56 ms).
        CHECK(on.TargetNs() >= 2'500'000);
        CHECK(on.TargetNs() <= 5'000'000);
        // Better than off: a shorter wait, at most a point more repeats, and less latency counting a repeat as a period.
        CHECK(waitOn < waitOff);
        CHECK(repeatsOn <= repeatsOff + 0.01);
        CHECK(waitOn + repeatsOn * kPeriod < waitOff + repeatsOff * kPeriod - 2.0e6);
        CHECK(on.GiveUps() == 0);
    }
}

// At 120 Hz: the lock at the highest target once compared its 5 ms with half a period + 3 % of one (4.42 ms at
// 120 Hz), so it always gave up there, though a picture usable only L ms after its stamp waits L + half a period free
// running. Here L goes from 3.5 to 5 ms, at 90 and at 120 Hz. The lock must hold and save time.
TEST_CASE("Phase lock holds at a high target at 120 Hz as at 90", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int64_t lag : {3'500'000LL, 4'000'000LL, 4'500'000LL, 5'000'000LL})
        {
            Scenario s;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            s.jitterMs = 0.6;
            s.usableAfterOutputNs = lag;
            s.seconds = 300.0;
            Controller on;
            const Result locked = Simulate(s, on, 90.0);
            s.reports = false;
            Controller off;
            const Result free = Simulate(s, off, 90.0);
            const double repeatsOn =
                static_cast<double>(locked.repeatsSince) / static_cast<double>(locked.refreshesSince);
            const double repeatsOff = static_cast<double>(free.repeatsSince) / static_cast<double>(free.refreshesSince);
            const double costOn = Median(After(locked, 90'000'000'000, locked.pickupWaits)) +
                                  repeatsOn * static_cast<double>(periodNs);
            const double costOff =
                Median(After(free, 90'000'000'000, free.pickupWaits)) + repeatsOff * static_cast<double>(periodNs);
            const auto stats = on.TakeStats();
            INFO("period " << periodNs << " L " << lag << ": target " << on.TargetNs() << ", cost on " << costOn
                           << " off " << costOff << ", usable " << stats.usableMs << " ms, gave up " << on.GiveUps());
            CHECK(on.GiveUps() == 0);
            CHECK(on.TargetNs() >= lag);
            // Counting a repeat as a period: at least 1 ms less (measured 1.6-2.9 ms).
            CHECK(costOn < costOff - 1.0e6);
        }
    }
}

// Once the free-running side took what a picture needs from the margins the shown pictures had, and while
// locked those sit where the lock puts them (target less the pipeline's spread), not where a picture needs them. With a
// noisy pipeline (sd 1.5 ms, tails) and 2 ms needed after the stamp the lock kept a grid worse than free running (120
// Hz: 7.9 ms against 6.9). Both sides are now measured from the reports. Cost: mean wait plus a period per repeated
// refresh, after the first 90 s, averaged over 4 seeds (one seed is luck, single seeds missed the
// bounds by up to 0.7 ms). The lock, with its give-ups and retries, may cost at most 0.75 ms more than no lock where
// no lock is better, and must save at least 1 ms where the lock does (the quieter pipeline). At 90 and 120 Hz. Over
// seeds 1-20 in groups of 4: -0.43 to +0.57 ms saved on the noisy rows, 1.31 to 1.82 ms on the quieter one.
TEST_CASE("Phase lock gives up where a noisy pipeline makes it worse than no lock", "[phase-lock]")
{
    struct Row
    {
        double jitterMs;
        double tailShare;
        bool lockBetter; // than no lock, by at least 1 ms
        bool giveUp;     // the lock alone costs more than no lock at both rates (by 1-1.7 ms)
    };
    constexpr uint32_t kSeeds = 4;
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (const Row& row : {Row{1.5, 0.0, false, false}, Row{1.5, 0.4, false, true}, Row{0.6, 0.4, true, false}})
        {
            const auto cost = [periodNs](const Result& r) {
                const auto waits = After(r, 90'000'000'000, r.pickupWaits);
                double sum = 0.0;
                for (int64_t wait : waits)
                {
                    sum += static_cast<double>(wait);
                }
                return sum / static_cast<double>(std::max<size_t>(waits.size(), 1)) +
                       static_cast<double>(r.repeatsSince) / static_cast<double>(r.refreshesSince) *
                           static_cast<double>(periodNs);
            };
            double costOn = 0.0, costOff = 0.0;
            uint32_t giveUps = 0;
            for (uint32_t seed = 1; seed <= kSeeds; ++seed)
            {
                Scenario s;
                s.macPeriod = periodNs;
                s.questPeriod = periodNs;
                s.jitterMs = row.jitterMs;
                s.tailShare = row.tailShare;
                s.tailMeanMs = 2.0;
                s.usableAfterOutputNs = 2'000'000;
                s.seconds = 300.0;
                s.seed = seed;
                Controller on;
                costOn += cost(Simulate(s, on, 90.0)) / kSeeds;
                giveUps += on.GiveUps();
                s.reports = false;
                Controller off;
                costOff += cost(Simulate(s, off, 90.0)) / kSeeds;
            }
            INFO("period " << periodNs << " jitter " << row.jitterMs << " tails " << row.tailShare << ": cost on "
                           << costOn << " off " << costOff << ", gave up " << giveUps);
            if (row.lockBetter)
            {
                CHECK(costOn < costOff - 1.0e6);
            }
            else
            {
                // (Sd 1.5 ms without tails: at 90 Hz the lock alone still saves a little, at 120 it costs 1.2 ms.)
                CHECK(costOn < costOff + 0.75e6);
            }
            if (row.giveUp)
            {
                CHECK(giveUps >= kSeeds);
            }
        }
    }
}

// The Mac knows which frames it sent (Controller::NoteSent): a repeat for a frame the app never submitted is no miss
// of the lock's, and must not raise the target. Without NoteSent an app that skips 6-10 % of its
// frames raised it to 1.75-2.25 ms, the picture waiting up to a millisecond longer for nothing.
TEST_CASE("Phase lock leaves the app's missing frames out of its misses", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (double skip : {0.06, 0.1})
        {
            Scenario s;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            s.jitterMs = 0.6;
            s.appSkipShare = skip;
            s.seconds = 200.0;
            Controller blind;
            const Result without = Simulate(s, blind, 90.0);
            s.noteSent = true;
            Controller told;
            const Result with = Simulate(s, told, 90.0);
            const auto stats = told.TakeStats();
            INFO("period " << periodNs << " skip " << skip << ": target " << told.TargetNs() << " (without NoteSent "
                           << blind.TargetNs() << "), unsent repeats " << stats.unsentRepeats << " of "
                           << stats.repeatedRefreshes);
            CHECK(told.GiveUps() == 0);
            CHECK(told.TargetNs() <= Settings{}.targetNs);
            CHECK(blind.TargetNs() > told.TargetNs()); // the scenario does provoke it
            CHECK(stats.unsentRepeats > 0);
            // The repeats are the app's: the same with and without; only the wait differs.
            CHECK(Median(After(with, 90'000'000'000, with.pickupWaits)) <
                  Median(After(without, 90'000'000'000, without.pickupWaits)) - 0.3e6);
        }
    }
}

TEST_CASE("Phase lock gives up when even the highest target repeats more than no lock", "[phase-lock]")
{
    // A margin of 7 ms would be needed: beyond the 5 ms the target may reach. At 90 and 120 Hz.
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        Scenario s;
        s.macPeriod = periodNs;
        s.questPeriod = periodNs;
        s.jitterMs = 0.6;
        s.usableAfterOutputNs = 7'000'000;
        s.seconds = 200.0;
        Controller controller;
        const Result r = Simulate(s, controller, 100.0);
        auto stats = controller.TakeStats();
        INFO("period " << periodNs);
        CHECK(controller.GiveUps() >= 1);
        CHECK(stats.lastGiveUp == GiveUpReason::Repeats);
        // While it holds, the grid is the plain one: the moves after the give-up are only the retries'.
        size_t held = 0;
        for (State state : r.states)
        {
            held += state == State::GaveUp ? 1 : 0;
        }
        CHECK(held > 0);
    }
}

// A retry must start clean. A "worse" timer or a raise block left from before the give-up made the retry
// give up again at once. With a short retry wait (5 s, inside the 60 s raise block) every retry must still get its
// 10 s of grace.
TEST_CASE("Phase lock retries with a clean slate after giving up", "[phase-lock]")
{
    Scenario s;
    s.jitterMs = 0.6;
    s.usableAfterOutputNs = 7'000'000;
    s.seconds = 300.0;
    Settings settings;
    settings.retryAfterNs = 5'000'000'000;
    settings.maxRetryAfterNs = 5'000'000'000;
    Controller controller(settings);
    const Result r = Simulate(s, controller);
    REQUIRE(controller.GiveUps() >= 3);
    // From each retry (GaveUp ends) to the next give-up: at least worseAfterNs.
    int64_t retryAt = -1;
    size_t retries = 0;
    for (size_t i = 1; i < r.states.size(); ++i)
    {
        if (r.states[i - 1] == State::GaveUp && r.states[i] != State::GaveUp)
        {
            retryAt = r.frameTimes[i];
        }
        else if (r.states[i - 1] != State::GaveUp && r.states[i] == State::GaveUp && retryAt >= 0)
        {
            ++retries;
            INFO("retry at " << retryAt << " gave up at " << r.frameTimes[i]);
            CHECK(r.frameTimes[i] - retryAt >= settings.worseAfterNs);
            retryAt = -1;
        }
    }
    CHECK(retries >= 2);
    // Given up, nothing of the adaptation is left running.
    for (size_t i = 0; i < r.states.size(); ++i)
    {
        if (r.states[i] == State::GaveUp)
        {
            REQUIRE(r.adaptationIdle[i]);
        }
    }
    // The same for a give-up of the guard after a raise that did not pay: a long decoder tail first, so that raises
    // are tried and blocked, then the stamp sticks.
    Scenario tail;
    tail.jitterMs = 1.0;
    tail.tailShare = 0.15;
    tail.tailMeanMs = 3.0;
    tail.stuckReportNs = 6'000'000;
    tail.stuckFromSeconds = 90.0;
    tail.seconds = 200.0;
    Controller other;
    const Result t = Simulate(tail, other);
    REQUIRE(other.GiveUps() >= 1);
    for (size_t i = 0; i < t.states.size(); ++i)
    {
        if (t.states[i] == State::GaveUp)
        {
            REQUIRE(t.adaptationIdle[i]);
        }
    }
}

TEST_CASE("Phase lock ignores a headset at another display rate", "[phase-lock]")
{
    Scenario s;
    s.questPeriod = 13'888'889; // 72 Hz against the Mac's 90 Hz
    s.seconds = 20.0;
    Controller controller;
    const Result r = Simulate(s, controller);
    for (int64_t step : r.steps)
    {
        REQUIRE(step == 0);
    }
    CHECK(r.states.back() == State::PeriodMismatch);
    const auto stats = controller.TakeStats();
    CHECK(stats.periodMismatches > 0);
    CHECK(stats.used == 0);
}

TEST_CASE("Phase lock drops invalid reports and reports for an older grid", "[phase-lock]")
{
    Controller controller;
    controller.Push({0, 1'000'000, kPeriod});                       // no presentation time
    controller.Push({5'000'000, 1'000'000, 0});                     // no period
    controller.Push({5'000'000, 1'000'000, 500'000'000});           // 2 Hz
    controller.Push({5'000'000, 2'000'000'000, kPeriod});           // 2 s
    controller.Push({5'000'000, -2'000'000'000, kPeriod});
    CHECK(controller.OnFrame(10'000'000, kPeriod) == 0);
    auto stats = controller.TakeStats();
    CHECK(stats.invalid == 5);
    CHECK(stats.reports == 0);

    // A report about a frame from before the grid was seeded anew, and one from the future, are not matched.
    controller.OnFrame(20'000'000, kPeriod);
    controller.ResetGrid();
    controller.Push({25'000'000, 1'000'000, kPeriod});
    controller.Push({900'000'000, 1'000'000, kPeriod});
    controller.OnFrame(30'000'000, kPeriod);
    stats = controller.TakeStats();
    CHECK(stats.reports == 2);
    CHECK(stats.unmatched == 2);
    CHECK(stats.used == 0);
}

TEST_CASE("Phase lock starts again after the grid is seeded anew", "[phase-lock]")
{
    Scenario s;
    s.resetGridAt = 40.0;
    s.seconds = 90.0;
    Controller controller;
    const Result r = Simulate(s, controller);
    CHECK(Median(After(r, 60'000'000'000, r.decodedBeforeWake)) > 0.9e6);
    CHECK(Median(After(r, 60'000'000'000, r.decodedBeforeWake)) < 2.1e6);
    CHECK(r.states.back() == State::Locked);
}

TEST_CASE("Phase lock waits for enough reports before the first move", "[phase-lock]")
{
    Controller controller;
    int64_t t = 1'000'000'000;
    for (int i = 0; i < 7; ++i)
    {
        controller.OnFrame(t, kPeriod);
        controller.Push({t + 2'000'000, 6'000'000, kPeriod});
        t += kPeriod;
    }
    CHECK(controller.OnFrame(t, kPeriod) == 0);
    CHECK(controller.CurrentState() == State::Holding);
    controller.Push({t + 2'000'000, 6'000'000, kPeriod});
    t += kPeriod;
    const int64_t step = controller.OnFrame(t, kPeriod);
    CHECK(step == 100'000); // 4.5 ms too early: the largest step, frames later
    CHECK(controller.CurrentState() == State::Acquiring);
    const auto stats = controller.TakeStats();
    CHECK(stats.used == 8);
    CHECK(stats.errorKnown);
    CHECK(stats.errorMs > 4.4);
    CHECK(stats.errorMs < 4.6);
}

// A stuck stamp on the headset (or a peer that ignores the grid): the reports never answer the moves. The lock must give
// up and keep the average frame rate, whatever the value. Without the give-ups the grid ran away by up to 534 ms
// in 60 s.
TEST_CASE("Phase lock gives up on reports that do not follow the grid", "[phase-lock]")
{
    struct Case
    {
        int64_t stuckNs;
        GiveUpReason reason;
    };
    // 6 and 3 ms: far from the target, so it never locks. 0.5 and 1.9 ms: the move history pulls the corrected error
    // to a third of the distance, so it looks locked while it slides. At 90 and 120 Hz, from
    // several starting phases.
    for (int64_t periodNs : {kPeriod, kPeriod120})
    for (uint32_t seed : {1u, 5u, 9u})
    for (const Case c : {Case{6'000'000, GiveUpReason::NoLock}, Case{3'000'000, GiveUpReason::NoLock},
                         Case{500'000, GiveUpReason::Slide}, Case{1'900'000, GiveUpReason::Slide}})
    {
        Scenario s;
        s.macPeriod = periodNs;
        s.questPeriod = periodNs;
        s.seed = seed;
        s.firstQuestWake = periodNs * seed / 13;
        s.stuckReportNs = c.stuckNs;
        s.seconds = 600.0;
        Controller controller;
        const Result r = Simulate(s, controller);
        auto stats = controller.TakeStats();
        INFO("period " << periodNs << " seed " << seed << " stuck at " << c.stuckNs << " ns, gave up "
                       << controller.GiveUps() << " times, offset " << controller.OffsetNs() << " ns, last reason "
                       << GiveUpReasonName(stats.lastGiveUp));
        CHECK(controller.GiveUps() >= 3);
        // Near the target a stamp looks locked at times: either rule may be the one that trips (3 ms at 120 Hz, a larger
        // share of the period, and 0.5 ms), and slide includes the steady slide.
        CHECK((stats.lastGiveUp == c.reason ||
               (c.stuckNs <= 3'000'000 &&
                (stats.lastGiveUp == GiveUpReason::Slide || stats.lastGiveUp == GiveUpReason::NoLock))));
        // The budget holds at every frame: |moves| <= the start-up hold's bound + one period + 200 ppm of the time.
        for (size_t i = 0; i < r.offsets.size(); ++i)
        {
            const double allowed = AllowedMoveNs(r.frameTimes[i], periodNs);
            REQUIRE(std::fabs(static_cast<double>(r.offsets[i])) <= allowed + 100'000);
        }
        // In practice far less: the start-up hold (up to its 12 ms of phase), then retries after 30, 60, 120, 240 s,
        // each at most 3/4 of a period (no_lock), 3 ms in 2 s or 5 x 0.6 ms in 5 s (slide). Over 600 s at most about
        // 78 ppm (3 ms at 90 Hz: 69 before v3, the hold's 12 ms against 8.3), and it falls with every retry. Per retry
        // a sliding stamp moves at most about 8.3 ms (10-12 with the slower loop before the steady rule).
        const double ppm = std::fabs(static_cast<double>(controller.OffsetNs())) / 600e9 * 1e6;
        CHECK(ppm < 80.0);
        if (c.stuckNs == 1'900'000 || c.stuckNs == 500'000)
        {
            // From the second give-up on (the first one ends the start-up hold), each retry's move.
            int64_t previous = 0;
            int giveUps = 0;
            for (size_t i = 1; i < r.states.size(); ++i)
            {
                if (r.states[i] == State::GaveUp && r.states[i - 1] != State::GaveUp)
                {
                    if (++giveUps >= 2)
                    {
                        CHECK(std::llabs(r.offsets[i] - previous) <= 9'000'000);
                    }
                    previous = r.offsets[i];
                }
            }
        }
        // Most of the time the grid is held.
        size_t held = 0;
        for (State state : r.states)
        {
            held += state == State::GaveUp ? 1 : 0;
        }
        CHECK(static_cast<double>(held) > 0.9 * static_cast<double>(r.states.size()));
        // A new connection does not end a give-up: only the retry does.
        if (r.states.back() == State::GaveUp)
        {
            controller.ForgetReports();
            controller.OnFrame(r.frameTimes.back() + kPeriod, kPeriod);
            CHECK(controller.CurrentState() == State::GaveUp);
        }
    }
}

TEST_CASE("Phase lock does not give up on a real headset with a long decoder tail", "[phase-lock]")
{
    // The noisiest real case of the README (sd 1 ms, 15 % of the pictures 3 ms later on average), with lost reports and
    // the largest drift: the give-up rules must not trip (the hidden guard report runs 240 such runs).
    for (uint32_t seed = 1; seed <= 6; ++seed)
    {
        for (double ppm : {150.0, -150.0})
        {
            Scenario s;
            s.seed = seed;
            s.driftPpm = ppm;
            s.firstQuestWake = static_cast<int64_t>((seed * 2654435761u) % kPeriod);
            s.jitterMs = 1.0;
            s.tailShare = 0.15;
            s.tailMeanMs = 3.0;
            s.reportLoss = 0.2;
            s.seconds = 180.0;
            Controller controller;
            Simulate(s, controller);
            INFO("seed " << seed << " drift " << ppm);
            CHECK(controller.GiveUps() == 0);
        }
    }
}

// A new connection used to renew the budget and the retry wait, so a stuck stamp that reconnects every 2 s
// moved the grid by about 5 s in 1200 s (4150 ppm). The bound must hold across connections.
TEST_CASE("Phase lock keeps its bound for a peer that reconnects", "[phase-lock]")
{
    for (double every : {2.0, 5.0, 20.0})
    {
        for (int64_t stuck : {6'000'000LL, 1'900'000LL, -500'000LL})
        {
            Scenario s;
            s.stuckReportNs = stuck;
            s.reconnectEverySeconds = every;
            s.seconds = 1200.0;
            Controller controller;
            const Result r = Simulate(s, controller);
            INFO("reconnect every " << every << " s, stuck at " << stuck << ": offset " << controller.OffsetNs()
                                    << ", gave up " << controller.GiveUps());
            for (size_t i = 0; i < r.offsets.size(); ++i)
            {
                const double allowed = AllowedMoveNs(r.frameTimes[i], kPeriod);
                REQUIRE(std::fabs(static_cast<double>(r.offsets[i])) <= allowed + 100'000);
            }
            // As without reconnects: well below the bound (a 6 ms stuck stamp: about 60 ms in 1200 s).
            CHECK(std::fabs(static_cast<double>(controller.OffsetNs())) / 1200e9 * 1e6 < 100.0);
        }
    }
}

TEST_CASE("Phase lock keeps its budget against any reports", "[phase-lock]")
{
    // Reports chosen to push as hard as the step allows, alternating to dodge the give-up rules: the budget still holds.
    Settings settings;
    settings.noLockPeriods = 1e9; // rules off: only the budget is left
    settings.slideLimitNs = 1'000'000'000'000;
    settings.fastSlideLimitNs = 1'000'000'000'000;
    Controller controller(settings);
    int64_t t = 1'000'000'000;
    for (int frame = 0; frame < 90 * 120; ++frame)
    {
        controller.Push({t - 4 * kPeriod > 0 ? t - 4 * kPeriod : 1, 5'000'000, kPeriod});
        controller.OnFrame(t, kPeriod);
        const double allowed = AllowedMoveNs(t - 1'000'000'000, kPeriod);
        REQUIRE(std::fabs(static_cast<double>(controller.OffsetNs())) <= allowed + 100'000);
        t += kPeriod;
    }
    CHECK(controller.GiveUps() >= 1);
    CHECK(controller.TakeStats().lastGiveUp == GiveUpReason::Budget);
}

// Not run by default: prints the figures of the README (phase_lock_tests "[phase-lock-report]").
TEST_CASE("Phase lock figures for the README", "[.][phase-lock-report]")
{
    struct Case
    {
        const char* name;
        double jitterMs, tailShare, tailMeanMs;
        int64_t lag = 0;
    };
    for (const Case& c : {Case{"quiet decoder (sd 0.3 ms)", 0.3, 0.0, 0.0}, Case{"sd 0.6 ms", 0.6, 0.0, 0.0},
                          Case{"sd 0.6 ms + 15 % tail of 1.5 ms", 0.6, 0.15, 1.5},
                          Case{"sd 1.0 ms + 15 % tail of 3 ms", 1.0, 0.15, 3.0},
                          Case{"sd 0.6 ms, usable 1 ms after stamp", 0.6, 0.0, 0.0, 1'000'000},
                          Case{"sd 0.6 ms, usable 2 ms after stamp", 0.6, 0.0, 0.0, 2'000'000},
                          Case{"sd 0.6 ms, usable 3 ms after stamp", 0.6, 0.0, 0.0, 3'000'000},
                          Case{"sd 0.6 ms, usable 7 ms after stamp", 0.6, 0.0, 0.0, 7'000'000}})
    {
        for (bool on : {false, true})
        {
            Scenario s;
            s.jitterMs = c.jitterMs;
            s.tailShare = c.tailShare;
            s.tailMeanMs = c.tailMeanMs;
            s.usableAfterOutputNs = c.lag;
            s.seconds = 600.0;
            s.reports = on;
            Controller controller;
            const Result r = Simulate(s, controller, 60.0);
            const auto waits = After(r, 60'000'000'000, r.pickupWaits);
            printf("%-36s %-4s pickup_wait median %5.2f p95 %5.2f ms  repeated %5.2f %%  target %.2f ms  gave up %u\n",
                   c.name, on ? "on" : "off", Median(waits) / 1e6, Quantile(waits, 0.95) / 1e6,
                   100.0 * static_cast<double>(r.repeatsSince) / static_cast<double>(r.refreshesSince),
                   static_cast<double>(controller.TargetNs()) / 1e6, controller.GiveUps());
        }
    }
}

// Not run by default: what a stuck stamp costs, and whether a real headset ever trips the give-up rules
// (phase_lock_tests "[phase-lock-guard-report]").
TEST_CASE("Phase lock give-up figures for the README", "[.][phase-lock-guard-report]")
{
    for (int64_t stuck : {6'000'000LL, 3'000'000LL, 1'900'000LL, 500'000LL, -500'000LL})
    {
        Scenario s;
        s.stuckReportNs = stuck;
        s.seconds = 600.0;
        Controller controller;
        const Result r = Simulate(s, controller);
        int64_t largest = 0;
        for (int64_t offset : r.offsets)
        {
            largest = std::max(largest, std::llabs(offset));
        }
        const auto stats = controller.TakeStats();
        printf("stuck at %+5.2f ms: gave up %u times (%s), moved %+6.2f ms in 600 s (%5.1f ppm), largest %5.2f ms\n",
               static_cast<double>(stuck) / 1e6, controller.GiveUps(), GiveUpReasonName(stats.lastGiveUp),
               static_cast<double>(controller.OffsetNs()) / 1e6,
               std::fabs(static_cast<double>(controller.OffsetNs())) / 600e9 * 1e6, static_cast<double>(largest) / 1e6);
    }
    for (double every : {2.0, 5.0, 20.0})
    {
        Scenario s;
        s.stuckReportNs = 6'000'000;
        s.reconnectEverySeconds = every;
        s.seconds = 1200.0;
        Controller controller;
        Simulate(s, controller);
        printf("stuck at +6.00 ms, reconnecting every %4.0f s: gave up %u times, moved %+6.2f ms in 1200 s (%5.1f ppm)\n",
               every, controller.GiveUps(), static_cast<double>(controller.OffsetNs()) / 1e6,
               std::fabs(static_cast<double>(controller.OffsetNs())) / 1200e9 * 1e6);
    }
    int runs = 0, falseGiveUps = 0;
    std::mt19937 rng(7);
    for (uint32_t seed = 1; seed <= 40; ++seed)
    {
        for (double ppm : {40.0, -150.0, 150.0})
        {
            for (bool tail : {false, true})
            {
                Scenario s;
                s.seed = seed;
                s.driftPpm = ppm;
                s.firstQuestWake = static_cast<int64_t>(rng() % kPeriod);
                s.jitterMs = tail ? 1.0 : 0.5;
                s.tailShare = tail ? 0.15 : 0.0;
                s.tailMeanMs = tail ? 3.0 : 0.0;
                s.reportLoss = tail ? 0.2 : 0.0;
                s.seconds = 180.0;
                Controller controller;
                Simulate(s, controller);
                ++runs;
                falseGiveUps += controller.GiveUps() > 0 ? 1 : 0;
                if (controller.GiveUps() > 0)
                {
                    printf("  gave up: seed %u drift %+.0f tail %d first wake %.2f ms: %u times, %s\n", seed, ppm, tail,
                           static_cast<double>(s.firstQuestWake) / 1e6, controller.GiveUps(),
                           GiveUpReasonName(controller.TakeStats().lastGiveUp));
                }
            }
        }
    }
    printf("real headsets: %d of %d runs of 180 s gave up (40 seeds, random phases, drift 40/-150/+150 ppm, tail)\n",
           falseGiveUps, runs);
}

namespace
{

// Wobble of the grid: RMS of the offset around its 2 s moving average, from fromNs on (ns).
double OffsetWobbleNs(const Result& r, int64_t fromNs, int64_t periodNs)
{
    const size_t half = static_cast<size_t>(1'000'000'000 / periodNs);
    double sum = 0.0;
    size_t n = 0;
    for (size_t i = half; i + half < r.offsets.size(); ++i)
    {
        if (r.frameTimes[i] < fromNs)
        {
            continue;
        }
        double mean = 0.0;
        for (size_t j = i - half; j <= i + half; ++j)
        {
            mean += static_cast<double>(r.offsets[j]);
        }
        mean /= static_cast<double>(2 * half + 1);
        const double d = static_cast<double>(r.offsets[i]) - mean;
        sum += d * d;
        ++n;
    }
    return n > 0 ? std::sqrt(sum / static_cast<double>(n)) : 0.0;
}

// Changes between Locked and any other state, from fromNs on.
size_t LockFlips(const Result& r, int64_t fromNs)
{
    size_t flips = 0;
    for (size_t i = 1; i < r.states.size(); ++i)
    {
        if (r.frameTimes[i] >= fromNs && (r.states[i] == State::Locked) != (r.states[i - 1] == State::Locked))
        {
            ++flips;
        }
    }
    return flips;
}

// The start-up wake ramp of 18 December at one starting phase: give-ups, and whether it is locked from 15 s on.
struct RampOutcome
{
    uint32_t giveUps = 0;
    bool lockedBy15 = false;
};

RampOutcome RunStartRamp(int64_t firstWake, double ppm, int64_t rampNs, int64_t periodNs, uint32_t seed,
                         bool pipelineSteps = true)
{
    Scenario s;
    s.macPeriod = periodNs;
    s.questPeriod = periodNs;
    s.firstQuestWake = firstWake;
    s.driftPpm = ppm;
    s.wakeRampNs = rampNs;
    s.seed = seed;
    s.seconds = 45.0;
    s.jitterMs = 0.6;
    if (pipelineSteps)
    {
        s.pipelineStepNs = 500'000;
    }
    Controller controller;
    const Result r = Simulate(s, controller, 15.0);
    RampOutcome out;
    out.giveUps = controller.GiveUps();
    const auto before = After(r, 15'000'000'000, r.decodedBeforeWake);
    size_t lockedFrames = 0, frames = 0;
    for (size_t i = 0; i < r.states.size(); ++i)
    {
        if (r.frameTimes[i] >= 15'000'000'000)
        {
            ++frames;
            lockedFrames += r.states[i] == State::Locked ? 1 : 0;
        }
    }
    out.lockedBy15 = out.giveUps == 0 && Median(before) > 0.75e6 && Median(before) < 2.8e6 &&
                     static_cast<double>(lockedFrames) > 0.8 * static_cast<double>(frames);
    return out;
}

} // namespace

// The Mac's pipeline of the runs of 18 December: app and encode with a tail (app p95 about 2 ms higher in the bad
// run), its median wandering in steps of 0.5 ms about every second.
void MacPipelineTail(Scenario& s)
{
    s.jitterMs = 1.0;
    s.tailShare = 0.2;
    s.tailMeanMs = 2.0;
    s.pipelineStepNs = 500'000;
    s.pipelineStepEverySeconds = 1.0;
}

// v3, A: the headset's runtime moves the wake-up 6-8 ms later in the first 8 s after the app starts. Before the
// start-up hold, no_lock gave up at most starting phases (the runs of 18 December: 1 in 3; this simulator: 6-24 of 24).
TEST_CASE("Phase lock rides out the headset's start-up wake ramp", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int64_t rampNs : {6'000'000LL, 8'000'000LL})
        {
            for (double ppm : {-150.0, 150.0})
            {
                for (int i = 0; i < 12; ++i)
                {
                    const RampOutcome o =
                        RunStartRamp(periodNs * i / 12, ppm, rampNs, periodNs, static_cast<uint32_t>(i + 1));
                    INFO("period " << periodNs << " ramp " << rampNs << " drift " << ppm << " phase " << i << "/12");
                    CHECK(o.giveUps == 0);
                    CHECK(o.lockedBy15);
                }
            }
        }
    }
}

TEST_CASE("Phase lock's start-up hold ends when the phase is flat, or after 12 s", "[phase-lock]")
{
    // No ramp: the phase is flat from the first reports on, the hold ends about 2 s later.
    Scenario s;
    s.seconds = 20.0;
    Controller plain;
    const Result r = Simulate(s, plain);
    CHECK(!plain.InHold());
    // The ramp: the hold lasts while the wake moves, and at most 12 s from the first report.
    s.wakeRampNs = 8'000'000;
    Controller ramp;
    Simulate(s, ramp);
    CHECK(!ramp.InHold());
    // Reports whose phase never settles (the wake keeps moving, slowly enough to stay within the hold's bounds): the
    // hold ends after 12 s all the same, and the guard is back.
    Scenario wander;
    wander.seconds = 14.0;
    wander.wakeChangeNs = 9'000'000;
    wander.wakeChangeAtSeconds = 0.0;
    wander.wakeChangeTauSeconds = 20.0;
    Controller wandering;
    const Result w = Simulate(wander, wandering);
    size_t firstReportFrame = 0;
    while (firstReportFrame < w.states.size() && w.states[firstReportFrame] == State::NoData)
    {
        ++firstReportFrame;
    }
    REQUIRE(firstReportFrame < w.states.size());
    CHECK(!wandering.InHold());
    CHECK(wandering.GiveUps() == 0);
    // And the hold is once per seeded grid: a grid seeded anew holds again.
    wandering.ResetGrid();
    CHECK(!wandering.InHold());
    wandering.Push({w.frameTimes.back() + kPeriod, 1'000'000, kPeriod});
    wandering.OnFrame(w.frameTimes.back() + kPeriod, kPeriod);
    CHECK(wandering.InHold());
}

// v3, B: the locked state has hysteresis (in below 0.5 ms, out above 1 ms). The Mac pipeline of the runs of 18 December
// (a tail, its median stepping by 0.5 ms about every second) flipped the single threshold of 0.5 ms 100-160 times in
// 270 s, and every flip restarted the 2 s the no_lock reference, the slide windows and the trust need.
TEST_CASE("Phase lock stays locked through a Mac pipeline with a tail", "[phase-lock]")
{
    for (uint32_t seed = 1; seed <= 3; ++seed)
    {
        Scenario s;
        s.seed = seed;
        MacPipelineTail(s);
        s.seconds = 300.0;
        Controller controller;
        const Result r = Simulate(s, controller, 30.0);
        INFO("seed " << seed);
        // (the slower locked loop of D leaves "locked" now and then after a step of the pipeline: up to 6)
        CHECK(LockFlips(r, 30'000'000'000) <= 8);
        CHECK(controller.GiveUps() == 0);
        CHECK(r.states.back() == State::Locked);
    }
}

// v3, B: 20 minutes at the drift of the runs (48 ppm, -2.9 ms a minute) and at +-150 ppm, with that pipeline: the grid
// follows the drift for minutes, which no_lock took for a lock that never held when "locked" kept flickering.
TEST_CASE("Phase lock follows the drift for 20 minutes without a false give-up", "[phase-lock]")
{
    for (double ppm : {48.0, 150.0, -150.0})
    {
        Scenario s;
        s.driftPpm = ppm;
        MacPipelineTail(s);
        s.seconds = 1200.0;
        Controller controller;
        const Result r = Simulate(s, controller, 30.0);
        INFO("drift " << ppm);
        CHECK(controller.GiveUps() == 0);
        // v3f: at most 40 (was 20). The bound is there to catch a lock that keeps flickering, as with a single
        // threshold, and it was set from a few runs with little room: without patience the lock reaches 26 over
        // seeds 1-8 x these 3 drifts, and with patience (the grid moves slowly for 0.5 s after a lock breaks) 32.
        // Without the hysteresis the same scenarios flip 1680-2624 times (with and without
        // patience); the check below keeps that apart.
        CHECK(LockFlips(r, 30'000'000'000) <= 40);
        // On average exactly the headset's period over the 20 minutes: the phase changes only by the target's steps
        // and the pipeline's wander (up to 1 ms each way), not by minutes of drift (150 ppm: 9 ms a minute).
        const double targetMovedNs = static_cast<double>(controller.TargetNs() - Settings{}.targetNs);
        CHECK(std::fabs(PhaseSlipNs(r, 30'000'000'000, kPeriod * (1.0 + ppm * 1e-6))) <
              std::fabs(targetMovedNs) + 2.5e6);
    }
    // The bound still tells the hysteresis from none: leaving "locked" at the threshold that enters it flips far more.
    Scenario s;
    s.driftPpm = 48.0;
    MacPipelineTail(s);
    s.seconds = 1200.0;
    Controller single(Settings{.unlockedNs = Settings{}.lockedNs});
    const Result r = Simulate(s, single, 30.0);
    INFO("without the hysteresis");
    CHECK(LockFlips(r, 30'000'000'000) > 10 * 40);
}

// v3, C: Meta retunes the wake-up during a session (Prd or CFL). With the wake lead in the reports (FrameTiming
// version 2) the guard knows the grid's move was the headset's doing; without it (version 1) no rule can tell it from
// reports that do not follow the grid, and a fast change of 7 ms trips slide (it retries after 30 s).
Result RunWakeChange(int64_t periodNs, int64_t changeNs, double tauSeconds, double ppm, int phase, bool lead,
                     Controller& controller)
{
    Scenario s;
    s.macPeriod = periodNs;
    s.questPeriod = periodNs;
    s.firstQuestWake = periodNs * phase / 6;
    s.driftPpm = ppm;
    s.seed = static_cast<uint32_t>(phase + 1);
    s.seconds = 100.0;
    s.jitterMs = 0.6;
    s.pipelineStepNs = 500'000;
    s.wakeChangeNs = changeNs;
    s.wakeChangeAtSeconds = 60.0;
    s.wakeChangeTauSeconds = tauSeconds;
    s.reportWakeLead = lead;
    return Simulate(s, controller, 80.0);
}

TEST_CASE("Phase lock follows a wake-lead change the headset reports", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int64_t changeNs : {7'000'000LL, -7'000'000LL})
        {
            for (double tau : {1.0, 3.0})
            {
                for (double ppm : {-150.0, 48.0, 150.0})
                {
                    for (int phase = 0; phase < 6; ++phase)
                    {
                        Controller controller;
                        const Result r = RunWakeChange(periodNs, changeNs, tau, ppm, phase, true, controller);
                        INFO("period " << periodNs << " change " << changeNs << " tau " << tau << " drift " << ppm
                                       << " phase " << phase);
                        CHECK(controller.GiveUps() == 0);
                        CHECK(r.states.back() == State::Locked);
                        CHECK(Median(After(r, 80'000'000'000, r.decodedBeforeWake)) > 0.75e6);
                        CHECK(Median(After(r, 80'000'000'000, r.decodedBeforeWake)) < 2.8e6);
                    }
                }
            }
        }
    }
    // The change starts a hold, and the leads explain the move.
    Controller controller;
    Scenario s;
    s.seconds = 62.0;
    s.wakeChangeNs = 7'000'000;
    s.wakeChangeAtSeconds = 60.0;
    s.reportWakeLead = true;
    Simulate(s, controller);
    CHECK(controller.InHold());
    const auto stats = controller.TakeStats();
    CHECK(stats.leadKnown);
    CHECK(stats.holdKind == oxrsys::phase_lock::HoldKind::Lead);
    CHECK(stats.explainedMs > 5.0);
    CHECK(stats.leadMs < 22.0);
}

// A fast wake step of 0.6-0.75 of a period, over 1-3 frames, with the leads reported (with their
// jitter). The 31-lead median passes in-between values, so the explained move summed the long way while the lock
// followed the short way, and the adjusted offset jumped by a period: no_lock in 21-36 of 36 runs. The explained move is
// now aligned to the grid's move by whole periods, and no_lock and slide judge the smaller of the plain and the adjusted
// move.
TEST_CASE("Phase lock rides out a fast wake step the leads report", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (double share : {0.6, 0.75, -0.6, -0.75})
        {
            for (double tau : {0.01, 0.02})
            {
                for (int phase = 0; phase < 6; ++phase)
                {
                    Controller controller;
                    const int64_t changeNs = static_cast<int64_t>(share * static_cast<double>(periodNs));
                    const Result r = RunWakeChange(periodNs, changeNs, tau, 48.0, phase, true, controller);
                    const auto stats = controller.TakeStats();
                    INFO("period " << periodNs << " step " << changeNs << " tau " << tau << " phase " << phase
                                   << ": gave up " << controller.GiveUps() << " ("
                                   << GiveUpReasonName(stats.lastGiveUp) << "), explained " << stats.explainedMs
                                   << " ms");
                    CHECK(controller.GiveUps() == 0);
                    CHECK(r.states.back() == State::Locked);
                    // What stays explained is the step the short way, as the lock went.
                    CHECK(std::fabs(stats.explainedMs) <= 0.5 * static_cast<double>(periodNs) / 1e6 + 1.0);
                }
            }
        }
    }
}

TEST_CASE("Phase lock with version 1 reports: a wake change costs a retry at most", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int phase = 0; phase < 6; ++phase)
        {
            Controller controller;
            const Result r = RunWakeChange(periodNs, 7'000'000, 1.0, 48.0, phase, false, controller);
            INFO("period " << periodNs << " phase " << phase);
            CHECK(controller.GiveUps() <= 1);
            CHECK(r.states.back() == State::Locked);
        }
    }
}

TEST_CASE("Phase lock rides out the start-up ramp with leads too", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int i = 0; i < 12; ++i)
        {
            Scenario s;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            s.firstQuestWake = periodNs * i / 12;
            s.driftPpm = 150.0;
            s.wakeRampNs = 8'000'000;
            s.seed = static_cast<uint32_t>(i + 1);
            s.seconds = 40.0;
            s.jitterMs = 0.6;
            s.pipelineStepNs = 500'000;
            s.reportWakeLead = true;
            Controller controller;
            const Result r = Simulate(s, controller, 15.0);
            INFO("period " << periodNs << " phase " << i);
            CHECK(controller.GiveUps() == 0);
            CHECK(r.states.back() == State::Locked);
        }
    }
}

// A peer that lies about its lead gains at most one period over the bound, and still gives up.
TEST_CASE("Phase lock keeps its bound against lying wake leads", "[phase-lock]")
{
    for (int64_t stuck : {6'000'000LL, 1'900'000LL, -500'000LL})
    {
        for (int64_t lie : {5'000'000LL, 30'000'000LL})
        {
            Scenario s;
            s.stuckReportNs = stuck;
            s.reportWakeLead = true;
            s.lyingLeadNs = lie;
            s.seconds = 600.0;
            Controller controller;
            const Result r = Simulate(s, controller);
            INFO("stuck at " << stuck << " lead swinging by " << lie << ": offset " << controller.OffsetNs()
                             << ", gave up " << controller.GiveUps());
            for (size_t i = 0; i < r.offsets.size(); ++i)
            {
                const double allowed = AllowedMoveNs(r.frameTimes[i], kPeriod) + static_cast<double>(kPeriod);
                REQUIRE(std::fabs(static_cast<double>(r.offsets[i])) <= allowed + 100'000);
            }
            if (stuck > 0)
            {
                CHECK(controller.GiveUps() >= 2);
            }
            CHECK(std::fabs(static_cast<double>(controller.OffsetNs())) / 600e9 * 1e6 < 120.0);
        }
    }
    // Pushing as hard as the step allows, the rules off, the lead swinging: only the budget (with its one period for
    // the lead) is left, and it holds.
    Settings settings;
    settings.noLockPeriods = 1e9;
    settings.slideLimitNs = 1'000'000'000'000;
    settings.fastSlideLimitNs = 1'000'000'000'000;
    Controller controller(settings);
    int64_t t = 1'000'000'000;
    for (int frame = 0; frame < 90 * 120; ++frame)
    {
        Report report{t - 4 * kPeriod > 0 ? t - 4 * kPeriod : 1, 5'000'000, kPeriod};
        report.wakeLeadNs = 27'000'000 - (frame / 450 % 2) * 20'000'000;
        controller.Push(report);
        controller.OnFrame(t, kPeriod);
        const double allowed = AllowedMoveNs(t - 1'000'000'000, kPeriod) + static_cast<double>(kPeriod);
        REQUIRE(std::fabs(static_cast<double>(controller.OffsetNs())) <= allowed + 100'000);
        t += kPeriod;
    }
    CHECK(controller.GiveUps() >= 1);
}

// v3, D: locked, the loop is slower (0.03 of the error up to 1 ms): the grid wobbles less with a Mac pipeline that has a
// tail, at no cost in repeats, and a noisier pipeline no longer looks like a slide.
TEST_CASE("Phase lock wobbles less when locked", "[phase-lock]")
{
    // v3f: the latency is compared on the mean over 16 seeds, no longer seed by seed (+0.15 ms each). The difference
    // has a standard deviation of 0.09 ms from seed to seed, so the per-seed check failed now and then without any
    // change (2 of 48 seeds, and 3 of 24 another time). The mean
    // of 16 has about 0.02 ms of it, and its bound is tighter than the old one (+0.10 ms).
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        constexpr uint32_t kSeeds = 16;
        double latencyAddedNs = 0.0;
        for (uint32_t seed = 1; seed <= kSeeds; ++seed)
        {
            Scenario s;
            s.seed = seed;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            MacPipelineTail(s);
            s.seconds = 300.0;
            Controller fast(Settings{.fineGain = 0.1});
            const Result before = Simulate(s, fast, 30.0);
            Controller slow;
            const Result after = Simulate(s, slow, 30.0);
            const double wobbleBefore = OffsetWobbleNs(before, 30'000'000'000, periodNs);
            const double wobbleAfter = OffsetWobbleNs(after, 30'000'000'000, periodNs);
            // Latency counting a repeat as a period: the same (8 seeds: 3.10 -> 3.14 ms at 90 Hz, 2.81 -> 2.79 at 120).
            const auto latency = [&](const Result& r) {
                return Median(After(r, 30'000'000'000, r.pickupWaits)) +
                       static_cast<double>(r.repeatsSince) / static_cast<double>(r.refreshesSince) *
                           static_cast<double>(periodNs);
            };
            INFO("period " << periodNs << " seed " << seed << ": wobble " << wobbleBefore << " -> " << wobbleAfter
                           << " ns, latency " << latency(before) << " -> " << latency(after));
            CHECK(wobbleAfter < 0.8 * wobbleBefore);
            CHECK(slow.GiveUps() == 0);
            CHECK(LockFlips(after, 30'000'000'000) <= 8);
            latencyAddedNs += latency(after) - latency(before);
        }
        INFO("period " << periodNs << ": latency added on average " << latencyAddedNs / kSeeds << " ns");
        CHECK(latencyAddedNs / kSeeds <= 100'000.0);
    }
}

TEST_CASE("Phase lock does not take a noisy Mac pipeline for a slide", "[phase-lock]")
{
    // Noisier than the runs of 18 December (sd 1.6 ms, median steps every 0.5 s): with the fast loop and the hysteresis
    // the grid's wobble tripped slide 10 times in these runs, and before v3 the flicker ended in a false no_lock.
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (double ppm : {48.0, 150.0, -150.0})
        {
            Scenario s;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            s.driftPpm = ppm;
            MacPipelineTail(s);
            s.jitterMs = 1.6;
            s.pipelineStepEverySeconds = 0.5;
            s.seconds = 1200.0;
            Controller controller;
            Simulate(s, controller, 30.0);
            INFO("period " << periodNs << " drift " << ppm);
            CHECK(controller.GiveUps() == 0);
        }
    }
}

TEST_CASE("Phase lock's step: slower near the target when locked", "[phase-lock]")
{
    // The same reports (0.3 ms early) to a controller with and without the slower locked loop: locked, the step is 0.3
    // of the other one's.
    const auto lastStep = [](Settings settings) {
        Controller controller(settings);
        int64_t t = 1'000'000'000;
        int64_t step = 0;
        for (int i = 0; i < 9; ++i)
        {
            controller.Push({t, 1'500'000 + 300'000, kPeriod});
            step = controller.OnFrame(t, kPeriod);
            t += kPeriod;
        }
        REQUIRE(controller.CurrentState() == State::Locked);
        return step;
    };
    const int64_t fine = lastStep(Settings{});
    const int64_t full = lastStep(Settings{.fineGain = 0.1});
    INFO("steps " << fine << " and " << full);
    CHECK(full > 20'000);
    CHECK(std::llabs(fine * 10 - full * 3) <= 2'000);
    // Acquiring, the full gain: "Phase lock waits for enough reports before the first move" (0.1 ms at 4.5 ms).
}

// A new connection during the start-up hold. Its headset wakes at another phase, and its app's wake
// ramp goes on: the hold's phase rule must count from the new connection's phase, not the old one's.
TEST_CASE("Phase lock's start-up hold tracks the new connection's phase", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int64_t jump : {periodNs * 2 / 5, -periodNs * 2 / 5})
        {
            Scenario s;
            s.macPeriod = periodNs;
            s.questPeriod = periodNs;
            s.wakeRampNs = 8'000'000;
            s.reconnectAtSeconds = 1.0;
            s.reconnectPhaseJumpNs = jump;
            s.seconds = 40.0;
            s.jitterMs = 0.6;
            Controller controller;
            const Result r = Simulate(s, controller, 20.0);
            INFO("period " << periodNs << " jump " << jump);
            CHECK(controller.GiveUps() == 0);
            CHECK(r.states.back() == State::Locked);
        }
    }
}

// The lead changes by a whole period (the runtime aims at another refresh) while the wake stays: the
// change explains nothing, and the lock stays as it is.
TEST_CASE("Phase lock takes lead changes modulo the period", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int sign : {1, -1})
        {
            Controller controller;
            int64_t t = 1'000'000'000;
            std::deque<std::pair<int64_t, int64_t>> frames;
            int64_t lead = 20'000'000;
            for (int i = 0; i < static_cast<int>(120e9 / static_cast<double>(periodNs)); ++i)
            {
                if (static_cast<double>(t - 1'000'000'000) / 1e9 >= 40.0)
                {
                    lead = 20'000'000 + sign * periodNs;
                }
                if (frames.size() >= 4)
                {
                    const auto [frameNs, offsetNs] = frames[frames.size() - 4];
                    Report report{frameNs + 2'000'000, Wrap(5'000'000 - offsetNs, periodNs), periodNs};
                    report.wakeLeadNs = lead;
                    controller.Push(report);
                }
                frames.push_back({t, controller.OffsetNs()});
                if (frames.size() > 8)
                {
                    frames.pop_front();
                }
                t += periodNs + controller.OnFrame(t, periodNs);
            }
            const auto stats = controller.TakeStats();
            INFO("period " << periodNs << " sign " << sign << " explained " << stats.explainedMs);
            CHECK(std::fabs(stats.explainedMs) < 0.5);
            CHECK(controller.GiveUps() == 0);
            CHECK(controller.CurrentState() == State::Locked);
        }
    }
}

// A peer that flips its lead gets a lead hold at most once per 15 s (longer than the slide window
// and its 2 s), and the end of a lead hold renews neither the budget's anchor nor the no_lock reference.
TEST_CASE("Phase lock: lead holds are rare and renew nothing", "[phase-lock]")
{
    Controller controller;
    int64_t t = 1'000'000'000;
    std::deque<std::pair<int64_t, int64_t>> frames;
    int holds = 0;
    bool wasHold = false;
    int64_t holdEnd = 0, minGap = INT64_MAX;
    int checkedEnds = 0;
    Controller::GuardReferences before;
    for (int i = 0; i < 90 * 180; ++i)
    {
        before = controller.References();
        const int64_t lead = (i / 90) % 2 == 0 ? 27'000'000 : 24'000'000; // flips every second
        if (frames.size() >= 4)
        {
            const auto [frameNs, offsetNs] = frames[frames.size() - 4];
            Report report{frameNs + 2'000'000, Wrap(5'000'000 - offsetNs, kPeriod), kPeriod};
            report.wakeLeadNs = lead;
            controller.Push(report);
        }
        frames.push_back({t, controller.OffsetNs()});
        if (frames.size() > 8)
        {
            frames.pop_front();
        }
        t += kPeriod + controller.OnFrame(t, kPeriod);
        const bool hold = controller.InHold();
        if (hold && !wasHold)
        {
            ++holds;
            if (holdEnd != 0)
            {
                minGap = std::min(minGap, t - holdEnd);
            }
        }
        if (!hold && wasHold)
        {
            holdEnd = t;
            // The end of the hold (a lead hold: the start-up hold ends before the first flip) takes no new anchor and
            // no new no_lock reference.
            const auto after = controller.References();
            if (holds >= 2 && controller.CurrentState() != State::GaveUp)
            {
                ++checkedEnds;
                CHECK(after.anchorNs == before.anchorNs);
                CHECK(after.anchorOffsetNs == before.anchorOffsetNs);
                CHECK(after.noLockValid == before.noLockValid);
                CHECK(after.noLockOffsetNs == before.noLockOffsetNs);
            }
        }
        wasHold = hold;
    }
    INFO("holds " << holds << " shortest gap " << minGap);
    CHECK(holds >= 2);
    CHECK(checkedEnds >= 1);
    CHECK(minGap >= Settings{}.leadHoldGapNs);
}

// Not run by default: the figures of phase lock v3 (start-up ramp, Mac pipeline tail, long drift), before and after.
TEST_CASE("Phase lock v3 figures", "[.][phase-lock-v3-report]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (int64_t rampNs : {6'000'000LL, 7'000'000LL, 8'000'000LL})
        {
            for (double ppm : {-150.0, 40.0, 150.0})
            {
                int runs = 0, gaveUp = 0, locked = 0;
                std::string perPhase;
                for (int i = 0; i < 24; ++i)
                {
                    const int64_t first = periodNs * i / 24;
                    const RampOutcome o = RunStartRamp(first, ppm, rampNs, periodNs, static_cast<uint32_t>(i + 1));
                    ++runs;
                    gaveUp += o.giveUps > 0 ? 1 : 0;
                    locked += o.lockedBy15 ? 1 : 0;
                    perPhase += o.giveUps > 0 ? 'G' : (o.lockedBy15 ? '.' : 'u');
                }
                printf("%3.0f Hz ramp %+.0f ms drift %+4.0f ppm: gave up %2d/%d, locked by 15 s %2d/%d  [%s]\n",
                       1e9 / static_cast<double>(periodNs), static_cast<double>(rampNs) / 1e6, ppm, gaveUp, runs,
                       locked, runs, perPhase.c_str());
            }
        }
    }
    // A Mac pipeline with a tail (app p95 +2 ms, encode tail) and median steps of 0.5 ms: lock flips and wobble, with
    // the fast loop when locked (gain 0.1, as before D) and the slower one.
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (double fineGain : {0.1, Settings{}.fineGain})
        {
            for (uint32_t seed = 1; seed <= 3; ++seed)
            {
                Scenario s;
                s.seed = seed;
                s.macPeriod = periodNs;
                s.questPeriod = periodNs;
                MacPipelineTail(s);
                s.seconds = 300.0;
                Controller controller(Settings{.fineGain = fineGain});
                const Result r = Simulate(s, controller, 30.0);
                const auto waits = After(r, 30'000'000'000, r.pickupWaits);
                const double repeats = static_cast<double>(r.repeatsSince) / static_cast<double>(r.refreshesSince);
                printf("pipeline tail %3.0f Hz locked gain %.2f seed %u: lock flips %zu in 270 s, wobble %.3f ms, "
                       "pickup_wait median %.2f p95 %.2f, repeats %.2f %%, wait + repeats x period %.2f ms, "
                       "gave up %u\n",
                       1e9 / static_cast<double>(periodNs), fineGain, seed, LockFlips(r, 30'000'000'000),
                       OffsetWobbleNs(r, 30'000'000'000, periodNs) / 1e6, Median(waits) / 1e6,
                       Quantile(waits, 0.95) / 1e6, 100.0 * repeats,
                       (Median(waits) + repeats * static_cast<double>(periodNs)) / 1e6, controller.GiveUps());
            }
        }
    }
    // A wake change in the session (at 60 s), with and without leads in the reports.
    for (bool lead : {false, true})
    {
        for (int64_t periodNs : {kPeriod, kPeriod120})
        {
            for (int64_t changeNs : {7'000'000LL, -7'000'000LL, 11'000'000LL})
            {
                for (double tau : {1.0, 3.0})
                {
                    int runs = 0, gaveUp = 0;
                    for (double ppm : {-150.0, 48.0, 150.0})
                    {
                        for (int phase = 0; phase < 6; ++phase)
                        {
                            Controller controller;
                            RunWakeChange(periodNs, changeNs, tau, ppm, phase, lead, controller);
                            ++runs;
                            gaveUp += controller.GiveUps() > 0 ? 1 : 0;
                        }
                    }
                    printf("wake change %+5.1f ms (tau %.0f s) at %3.0f Hz, %s: gave up %2d/%d\n",
                           static_cast<double>(changeNs) / 1e6, tau, 1e9 / static_cast<double>(periodNs),
                           lead ? "leads (v2)" : "no leads (v1)", gaveUp, runs);
                }
            }
        }
    }
    // 20 minutes at the drift of the runs (48 ppm) and at +-150 ppm, with the pipeline tail: no false give-up.
    for (double ppm : {48.0, 150.0, -150.0})
    {
        Scenario s;
        s.driftPpm = ppm;
        MacPipelineTail(s);
        s.seconds = 1200.0;
        Controller controller;
        const Result r = Simulate(s, controller, 30.0);
        const auto stats = controller.TakeStats();
        printf("20 min drift %+4.0f ppm: gave up %u (%s), lock flips %zu\n", ppm, controller.GiveUps(),
               GiveUpReasonName(stats.lastGiveUp), LockFlips(r, 30'000'000'000));
    }
}

namespace
{

// A headset whose phase (where the grid would have to be for decodedBeforeWake = phase) is phaseNs(t), with its wake
// lead leadNs(t) (0: version 1): each frame's picture is reported 4 frames later, decodedBeforeWake folded into one
// period as a headset reports it. The grid's moves come back in the reports without any lag or noise of a pipeline, so
// what the controller does is the stream's doing.
struct StreamOutcome
{
    uint32_t giveUps = 0;
    GiveUpReason lastGiveUp = GiveUpReason::None;
    double firstGiveUpSeconds = -1.0;
    State lastState = State::NoData;
    double explainedMs = 0.0;
};

// probe(t, controller) runs after every frame. The reports carry displayPeriodNs (0: the grid's period).
template <typename Phase, typename Lead, typename Probe>
StreamOutcome RunStream(Controller& controller, int64_t periodNs, double seconds, Phase phaseNs, Lead leadNs,
                        Probe probe, int64_t displayPeriodNs = 0)
{
    StreamOutcome out;
    int64_t t = 1'000'000'000;
    std::deque<std::pair<int64_t, int64_t>> frames;
    const int count = static_cast<int>(seconds * 1e9 / static_cast<double>(periodNs));
    for (int i = 0; i < count; ++i)
    {
        const double now = static_cast<double>(t - 1'000'000'000) / 1e9;
        if (frames.size() >= 4)
        {
            const auto [frameNs, offsetNs] = frames[frames.size() - 4];
            const int64_t value = phaseNs(now) - offsetNs;
            Report report{frameNs + 2'000'000, ((value % periodNs) + periodNs) % periodNs,
                          displayPeriodNs > 0 ? displayPeriodNs : periodNs};
            report.wakeLeadNs = leadNs(now);
            controller.Push(report);
        }
        frames.push_back({t, controller.OffsetNs()});
        if (frames.size() > 8)
        {
            frames.pop_front();
        }
        t += periodNs + controller.OnFrame(t, periodNs);
        if (controller.GiveUps() > 0 && out.firstGiveUpSeconds < 0)
        {
            out.firstGiveUpSeconds = now;
        }
        probe(now, controller);
    }
    const auto stats = controller.TakeStats();
    out.giveUps = controller.GiveUps();
    out.lastGiveUp = stats.lastGiveUp;
    out.lastState = controller.CurrentState();
    out.explainedMs = stats.explainedMs;
    return out;
}

template <typename Phase, typename Lead>
StreamOutcome RunStream(Controller& controller, int64_t periodNs, double seconds, Phase phaseNs, Lead leadNs)
{
    return RunStream(controller, periodNs, seconds, phaseNs, leadNs, [](double, const Controller&) {});
}

} // namespace

// v3f: at 120 Hz the reports of the runs of 18-19 December were noisy enough that the lock rarely held 2 s without a
// break (17 % of the seconds had a median error within +-1 ms), so the no_lock reference was not renewed, and the clocks'
// drift (85-130 ppm) alone added up to 3/4 of a period: no_lock after 60-80 s (one give-up was 7 ms in 82 s of drift).
// Here the phase drifts at 150 ppm and jumps by 1.6 ms every 1.5 s, so the lock never holds 2 s, and the reports' display
// period says the drift (as the headset's does): the reference moves with it. Beyond what the budget allows (200 ppm)
// the period explains nothing, and a drift it does not show is allowed only up to 1/8 of a period: a phase that moves
// at 400 ppm gives up, whatever period it reports, and so does one that moves a whole period in four steps on a
// reference that stayed for minutes (without a cap the allowance grew to 3.6 periods in a measured run).
TEST_CASE("Phase lock follows the drift through a lock that keeps breaking", "[phase-lock]")
{
    const auto square = [](double s) { return static_cast<int64_t>(s / 1.5) % 2 == 0 ? 0 : 1'600'000; };
    const auto none = [](double, const Controller&) {};
    const auto noLead = [](double) { return 0; };
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        const auto reported = [periodNs](double ppm) {
            return periodNs + static_cast<int64_t>(std::llround(static_cast<double>(periodNs) * ppm * 1e-6));
        };
        for (double ppm : {150.0, -150.0})
        {
            Controller controller;
            const auto phase = [=](double s) {
                return 5'000'000 + static_cast<int64_t>(ppm * 1e-6 * s * 1e9) + square(s);
            };
            const StreamOutcome o = RunStream(controller, periodNs, 300.0, phase, noLead, none, reported(ppm));
            INFO("period " << periodNs << " drift " << ppm << ": gave up " << o.giveUps << " ("
                           << GiveUpReasonName(o.lastGiveUp) << ") first at " << o.firstGiveUpSeconds << " s");
            CHECK(o.giveUps == 0);
        }
        for (double said : {0.0, 400.0})
        {
            Controller runaway;
            const auto fast = [=](double s) {
                return 5'000'000 + static_cast<int64_t>(400e-6 * s * 1e9) + square(s);
            };
            const StreamOutcome o = RunStream(runaway, periodNs, 120.0, fast, noLead, none, reported(said));
            INFO("period " << periodNs << " at 400 ppm, reporting " << said << " ppm: gave up " << o.giveUps << " ("
                           << GiveUpReasonName(o.lastGiveUp) << ") first at " << o.firstGiveUpSeconds << " s");
            CHECK(o.giveUps >= 1);
            // Said or not, the period explains at most 200 ppm, and the allowance at most 1/8 of a period: no_lock
            // (or the budget) gives up in 30-40 s, or in 50-70 s when the period says 400 ppm.
            CHECK(o.firstGiveUpSeconds < (said > 0 ? 90.0 : 60.0));
        }
        // 130 ppm, as said, then a quarter of a period later at 200.7, 205.7, 210.7 and 215.7 s (between the 1.5 s
        // jumps, which would otherwise cancel a step now and then and let the lock hold 2 s: a renewed reference).
        Controller wander;
        const double p = static_cast<double>(periodNs);
        const auto steps = [=](double s) {
            const double quarters = std::clamp(std::floor((s - 195.7) / 5.0), 0.0, 4.0);
            return 5'000'000 + static_cast<int64_t>(130e-6 * s * 1e9) + square(s) +
                   static_cast<int64_t>(quarters * p / 4);
        };
        const StreamOutcome o = RunStream(wander, periodNs, 240.0, steps, noLead, none, reported(130.0));
        INFO("period " << periodNs << ", a period in four steps: gave up " << o.giveUps << " ("
                       << GiveUpReasonName(o.lastGiveUp) << ") first at " << o.firstGiveUpSeconds << " s");
        CHECK(o.giveUps >= 1);
        CHECK(o.firstGiveUpSeconds > 200.0);
        CHECK(o.lastGiveUp == GiveUpReason::NoLock);
    }
}

// v3f: a run of 18 December, at 316 s (120 Hz): the headset's lead grew by 2.5 ms (it wakes 2.5 ms earlier), and the
// lock went the other way round, 5.9 ms later (pictures decoded just after the earlier wake were shown a refresh later,
// and the reports in between said later). The explained move (-2.5 ms) is then a period off the grid's (+5.9 ms), but
// the shift that aligns them was refused, as it explained more than half a period + leadChange (5.17 ms) since the
// reference. The adjusted offset stayed a period off, and no_lock gave up when the lead hold ended. A shift is now
// taken also when the grid's own move matches the explained move after it, to within alignMatchNs: here 5.9 ms = 5.9 ms.
// The phase moves within 1 s, as there (6.3 ms in that second): slow enough for the lock to follow it the long way.
TEST_CASE("Phase lock aligns the leads to a grid that went the other way round", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        const int64_t leadStepNs = periodNs * 3 / 10;   // the headset wakes this much earlier
        const int64_t gridMoveNs = periodNs - leadStepNs; // and the phase moves the other way round, within 1 s
        const auto phase = [=](double s) {
            const double x = std::clamp((s - 30.0) / 1.0, 0.0, 1.0);
            return 5'000'000 + static_cast<int64_t>(x * static_cast<double>(gridMoveNs));
        };
        const auto lead = [=](double s) { return s < 30.0 ? 18'400'000 : 18'400'000 + leadStepNs; };
        Controller controller;
        int64_t before = 0;
        const StreamOutcome o =
            RunStream(controller, periodNs, 60.0, phase, lead, [&](double s, const Controller& c) {
                if (s < 29.9)
                {
                    before = c.OffsetNs() - c.ExplainedNs(); // the adjusted offset before the change
                }
            });
        const int64_t after = controller.OffsetNs() - controller.ExplainedNs();
        INFO("period " << periodNs << ": explained " << o.explainedMs << " ms, adjusted offset " << before / 1e6
                       << " -> " << after / 1e6 << " ms, gave up " << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp)
                       << ")");
        CHECK(o.giveUps == 0);
        CHECK(o.lastState == State::Locked);
        // The leads explain the grid's move as it went: the adjusted offset is where it was.
        CHECK(std::llabs(after - before) < 1'000'000);
        CHECK(std::fabs(o.explainedMs * 1e6 - static_cast<double>(gridMoveNs)) < 1.5e6);
    }
}

// v3f: runs 5308 and 1b14 of 18-19 December at 120 Hz: about every minute the headset woke 2-3 ms earlier for a few
// seconds, and the lock went the other way round, a period later each time (the leads, aligned, explain that). The
// explained move is clamped to a period around the anchor, so after one such event it is at the clamp, and at the next
// the grid's period is no longer explained: the adjusted offset was a period from the no_lock reference when the lead
// hold ended, and no_lock gave up. The end of a lead hold that is locked now moves the reference by that period (at
// most one), and the hold's phase rule allows it too; the budget's anchor stays. Two such events, 30 s apart.
TEST_CASE("Phase lock rebases no_lock by the period a lead hold went round", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        const auto ramp = [](double s, double from, double length) { return std::clamp((s - from) / length, 0.0, 1.0); };
        const double p = static_cast<double>(periodNs);
        // An event at 30 and 60 s: the wake 0.3 of a period earlier at once (the lock goes 0.7 later, the other way
        // round, within 1 s), then back to where it was within 3 s (the lock follows, 0.3 later).
        const auto phase = [=](double s) {
            double moved = 0.0;
            for (double at : {30.0, 60.0})
            {
                moved += 0.7 * p * ramp(s, at, 1.0) + 0.3 * p * ramp(s, at + 1.5, 3.0);
            }
            return 5'000'000 + static_cast<int64_t>(moved);
        };
        const auto lead = [=](double s) {
            double earlier = 0.0;
            for (double at : {30.0, 60.0})
            {
                earlier += s >= at ? 0.3 * p * (1.0 - ramp(s, at + 1.5, 3.0)) : 0.0;
            }
            return 18'400'000 + static_cast<int64_t>(earlier);
        };
        Controller controller;
        double explainedAt59 = 0.0;
        const StreamOutcome o = RunStream(controller, periodNs, 90.0, phase, lead, [&](double s, const Controller& c) {
            if (s < 59.0)
            {
                explainedAt59 = static_cast<double>(c.ExplainedNs());
            }
        });
        INFO("period " << periodNs << ": explained " << explainedAt59 / 1e6 << " ms before the second event, "
                       << o.explainedMs << " ms at the end, gave up " << o.giveUps << " ("
                       << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds << " s");
        // After the first event the leads explain the period the grid went: the clamp is reached.
        CHECK(std::fabs(explainedAt59 - p) < 1e6);
        CHECK(o.giveUps == 0);
        CHECK(o.lastState == State::Locked);
    }
}

// The worn run of 23 December: at the scene's start the headset's wake lead fell from 36.4 to 27.8 ms within a second and
// to 22.9 ms in the next four, and the pictures came later as the scene loaded. The phase went the short way round (8.6 ms
// later is 2.5 ms earlier at 90 Hz) and 1.1 ms more, 5.7 -> 2.1 ms in the log, while the leads explained 8.6 ms the long
// way: 12.2 ms between them, more than the start-up hold allows, so no_lock 3 s after the start, the grid held for 30 s,
// and a retry in the middle of the scene. The lead falls over 0.2 s here: in one picture its median would take the short
// way too, and nothing would differ. At 120 Hz a period is only 8.3 ms, so the pictures come 4 ms later there.
// The second course: the wake comes 0.6 of a period later and then goes back to 0.45, less than half a period, while the
// phase stays where the short way took it.
TEST_CASE("Phase lock's start-up hold rides out a wake lead that falls by most of a period at once", "[phase-lock]")
{
    const auto ramp = [](double s, double from, double length) { return std::clamp((s - from) / length, 0.0, 1.0); };
    for (int64_t periodNs : {kPeriod72, kPeriod, kPeriod120})
    {
        for (const bool goesBack : {false, true})
        {
            const double p = static_cast<double>(periodNs);
            const auto later = [=](double s) { // the headset wakes this much later
                return goesBack ? p * (0.6 * ramp(s, 0.4, 0.2) - 0.15 * ramp(s, 0.6, 1.2))
                                : p * (0.77 * ramp(s, 0.4, 0.2) + 0.13 * ramp(s, 0.6, 1.0) + 0.31 * ramp(s, 1.6, 3.4));
            };
            const double slowerNs = periodNs == kPeriod120 ? 4.2e6 : goesBack ? 2.0e6 : 2.6e6; // the scene loads
            const auto lead = [=](double s) { return 36'400'000 - static_cast<int64_t>(later(s)); };
            const auto phase = [=](double s) {
                return 5'700'000 + static_cast<int64_t>(later(s) - slowerNs * ramp(s, 0.6, 1.0));
            };
            Controller controller;
            double mostExplained = 0.0;
            const StreamOutcome o = RunStream(controller, periodNs, 40.0, phase, lead, [&](double s, const Controller& c) {
                mostExplained = s < 3.0 ? std::max(mostExplained, static_cast<double>(c.ExplainedNs())) : mostExplained;
            });
            INFO("period " << periodNs << (goesBack ? ", goes back" : "") << ": explained up to " << mostExplained / 1e6
                           << " ms in 3 s, gave up " << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp) << ") at "
                           << o.firstGiveUpSeconds << " s");
            CHECK(mostExplained > 0.5 * p); // the leads went the long way, or this tests nothing
            CHECK(o.giveUps == 0);
            CHECK(o.lastState == State::Locked);
        }
    }
}

// The same start as two logs have it: the villa on 24 December, worn, with the settings of the packages (aim 3.5 ms), at
// 08:44:18 and at 08:58:05. Once a second the log gives the median error, the grid's offset and the lead; the phase is
// aim + error + offset: 4.86, 3.28, 2.59, 1.20 ms and 8.05, 3.00, 1.67 ms. So the phase went 3.7 and 6.4 ms earlier while the
// leads said 8.4 and 5.6 ms later, 12.07 and 12.01 ms between them, and no_lock gave up in the last of these seconds.
// Assumed, not in the logs: a straight line between the seconds, a still phase before the first one, and after the
// give-up, where the logs have no error any more, a phase that goes with the lead.
TEST_CASE("Phase lock's start-up hold rides out the starts of the villa on 24 December", "[phase-lock]")
{
    struct Point
    {
        double s;
        double leadMs;
        double phaseMs; // up to gaveUp
    };
    struct Start
    {
        const char* name;
        double gaveUp; // seconds after the first report
        std::vector<Point> points;
    };
    const std::vector<Start> starts = {
        {"08:44:18", 3.20,
         {{0.0, 35.89, 4.86}, {0.18, 35.40, 4.86}, {1.19, 26.87, 3.28}, {2.19, 26.74, 2.59}, {3.20, 26.99, 1.20},
          {4.21, 26.37, 0}, {5.22, 25.02, 0}, {6.22, 23.59, 0}, {7.22, 22.61, 0}, {8.23, 22.56, 0}, {9.23, 22.34, 0},
          {10.23, 21.82, 0}, {11.24, 21.43, 0}, {14.27, 21.46, 0}, {20.33, 21.78, 0}, {26.38, 21.73, 0}}},
        {"08:58:05", 2.23,
         {{0.0, 30.43, 8.05}, {0.21, 29.78, 8.05}, {1.22, 25.15, 3.00}, {2.23, 24.16, 1.67}, {3.24, 23.36, 0},
          {4.24, 22.95, 0}, {5.25, 22.56, 0}, {6.25, 22.18, 0}, {8.27, 22.06, 0}, {10.27, 22.04, 0}, {24.36, 21.75, 0}}}};
    for (const Start& start : starts)
    {
        const std::vector<Point>& points = start.points;
        const auto between = [&](double s, double Point::*value) {
            for (size_t i = 1; i < points.size(); ++i)
            {
                if (s <= points[i].s)
                {
                    const double share = (s - points[i - 1].s) / (points[i].s - points[i - 1].s);
                    return points[i - 1].*value + share * (points[i].*value - points[i - 1].*value);
                }
            }
            return points.back().*value;
        };
        const double lastPhaseMs = between(start.gaveUp, &Point::phaseMs);
        const double lastLeadMs = between(start.gaveUp, &Point::leadMs);
        const auto lead = [&](double s) { return static_cast<int64_t>(between(s, &Point::leadMs) * 1e6); };
        const auto phase = [&](double s) {
            const double ms = s <= start.gaveUp ? between(s, &Point::phaseMs)
                                                : lastPhaseMs + lastLeadMs - between(s, &Point::leadMs);
            return static_cast<int64_t>(ms * 1e6);
        };
        Controller controller(Settings{.targetNs = 1'500'000, .targetExtraNs = 2'000'000, .targetFixed = true});
        double mostExplained = 0.0;
        const StreamOutcome o = RunStream(controller, kPeriod, 40.0, phase, lead, [&](double s, const Controller& c) {
            mostExplained = s < start.gaveUp ? std::max(mostExplained, static_cast<double>(c.ExplainedNs())) : mostExplained;
        });
        INFO(start.name << ": explained up to " << mostExplained / 1e6 << " ms before " << start.gaveUp << " s, gave up "
                        << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds << " s");
        CHECK(mostExplained > 5.0e6); // as in the logs (9.1 and 6.3 ms), or this tests nothing
        CHECK(o.giveUps == 0);
        CHECK(o.lastState == State::Locked);
    }
}

// Three more starts from the logs, all given up by no_lock: 28 December, not worn, and 25 and 23 December, worn (aim 5.5,
// 5.5 and 3.5 ms). The points are the log's lines, in seconds after the first report (the first line's time less its used
// reports at 90 Hz); phase = aim + error + offset, as above. In the logs too:
// - the lead of the first reports: the line's lead + explained, always the same sum. It is the median of the first 8, so
//   the lead had not moved much by then: it stands still for 0.09 s here;
// - lead and error are medians of up to 31 reports, so a line shows what the reports said about half of those earlier;
// - between which phases the start was: the first line's lowest and highest error, with the grid not moved yet.
// Assumed: where between those two it was, straight lines between the points, and after the give-up, where the logs have
// no error any more, a phase that goes with the lead. The rule that took no period off gives up at 2.38, 1.19 and 0.50 s
// from the phase in firstMs, the logs in the second up to 2.47 s, just after 1.19 s and just after 0.50 s (the grid
// hardly moved after the last two). firstMs is the lowest phase, one between (chosen for that moment) and the highest.
// The rule of today has to hold from each phase that the logs allow.
TEST_CASE("Phase lock's start-up hold rides out three more starts, of 23, 25 and 28 December", "[phase-lock]")
{
    struct Point
    {
        double s;
        double leadMs;
        double phaseMs;     // up to the give-up's line
        double explainedMs; // the log's, up to there too
    };
    struct Start
    {
        const char* name;
        int64_t extraNs;
        double lowestMs, firstMs, highestMs; // the phase at the first report
        size_t gaveUp;                       // the point of the give-up's line
        std::vector<Point> points;           // the first one: the first report
    };
    const std::vector<Start> starts = {
        {"28 December, 02:19:34", 4'000'000, 5.79, 5.79, 9.01, 3,
         {{0.0, 31.19, 0, 0}, {0.46, 29.71, 8.98, 1.48}, {1.46, 26.04, 1.46, 5.15}, {2.47, 25.23, -0.50, 5.96},
          {3.48, 24.02, 0, 0}, {4.48, 23.16, 0, 0}, {5.48, 22.34, 0, 0}, {6.48, 22.34, 0, 0}, {7.48, 22.08, 0, 0},
          {8.48, 21.85, 0, 0}, {9.49, 21.52, 0, 0}, {12.52, 21.93, 0, 0}, {21.56, 22.03, 0, 0}, {32.62, 21.37, 0, 0}}},
        {"25 December, 14:57:33", 4'000'000, 5.92, 6.87, 7.36, 3,
         {{0.0, 35.30, 0, 0}, {0.18, 33.73, 7.79, 1.57}, {1.19, 26.54, 3.63, 8.76}, {2.20, 26.29, 3.33, 9.01},
          {3.20, 25.76, 0, 0}, {4.21, 24.66, 0, 0}, {5.22, 23.20, 0, 0}, {6.22, 22.80, 0, 0}, {7.22, 22.48, 0, 0},
          {8.22, 22.00, 0, 0}, {9.22, 21.88, 0, 0}, {12.24, 21.83, 0, 0}, {20.28, 21.58, 0, 0}, {31.33, 21.76, 0, 0}}},
        {"23 December, 19:22:37", 2'000'000, 1.59, 5.71, 5.71, 2,
         {{0.0, 36.37, 0, 0}, {0.50, 27.79, 2.10, 8.59}, {1.51, 26.39, 2.00, 9.98}, {2.51, 25.74, 0, 0},
          {3.52, 25.78, 0, 0}, {4.52, 23.86, 0, 0}, {5.53, 22.95, 0, 0}, {6.53, 22.44, 0, 0}, {7.53, 22.20, 0, 0},
          {8.54, 21.60, 0, 0}, {9.54, 21.79, 0, 0}, {12.56, 21.41, 0, 0}, {20.62, 21.67, 0, 0}, {30.70, 21.60, 0, 0}}}};
    for (const Start& start : starts)
    {
        std::vector<double> firsts = {start.firstMs};
        for (int i = 0; i <= 8; ++i)
        {
            firsts.push_back(start.lowestMs + i * (start.highestMs - start.lowestMs) / 8);
        }
        for (const double firstMs : firsts)
        {
            std::vector<Point> points = start.points; // when the reports said it
            for (Point& point : points)
            {
                point.s -= std::min(point.s * 90.0, 31.0) / 2 / 90.0;
            }
            points.front().phaseMs = firstMs;
            points.insert(points.begin() + 1, {0.09, points.front().leadMs, firstMs, 0});
            const Point last = points[start.gaveUp + 1];
            const auto between = [&](double s, double Point::*value) {
                for (size_t i = 1; i < points.size(); ++i)
                {
                    if (s <= points[i].s)
                    {
                        const double share = (s - points[i - 1].s) / (points[i].s - points[i - 1].s);
                        return points[i - 1].*value + share * (points[i].*value - points[i - 1].*value);
                    }
                }
                return points.back().*value;
            };
            const auto lead = [&](double s) { return static_cast<int64_t>(between(s, &Point::leadMs) * 1e6); };
            const auto phase = [&](double s) {
                const double ms = s <= last.s ? between(s, &Point::phaseMs)
                                              : last.phaseMs + last.leadMs - between(s, &Point::leadMs);
                return static_cast<int64_t>(ms * 1e6);
            };
            Controller controller(
                Settings{.targetNs = 1'500'000, .targetExtraNs = start.extraNs, .targetFixed = true});
            size_t line = 1;
            double farthestMs = 0.0; // the replay's explained move from the log's
            double lockedSince = -1.0;
            const StreamOutcome o =
                RunStream(controller, kPeriod, 40.0, phase, lead, [&](double s, const Controller& c) {
                    if (line <= start.gaveUp && s >= start.points[line].s)
                    {
                        const double explainedMs = static_cast<double>(c.ExplainedNs()) / 1e6;
                        farthestMs = std::max(farthestMs, std::fabs(explainedMs - start.points[line].explainedMs));
                        ++line;
                    }
                    lockedSince = c.CurrentState() != State::Locked ? -1.0 : lockedSince < 0 ? s : lockedSince;
                });
            INFO(start.name << ", from " << firstMs << " ms: explained within " << farthestMs << " ms of the log, gave up "
                            << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds
                            << " s, locked for good since " << lockedSince << " s");
            CHECK(line == start.gaveUp + 1);
            CHECK(farthestMs < 0.3); // the leads do what the log says, or this tests nothing
            CHECK(o.giveUps == 0);
            CHECK(o.lastState == State::Locked);
        }
    }
}

// The other side of it. Reports that slide by more than the hold allows still end it (no_lock), also when the leads explain
// a part of it in the same direction: no period is taken off then. Where they explain nearly a period, the grid's own
// bound is there first (budget). 2.5 ms a second: the lock follows that locked, so that
// no other rule is there first, and the phase is never flat.
TEST_CASE("Phase lock's start-up hold still ends for a phase that slides away", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod72, kPeriod, kPeriod120})
    {
        const double p = static_cast<double>(periodNs);
        for (const double explained : {0.0, 0.3, 0.9})
        {
            const auto lead = [=](double s) {
                return 36'400'000 - static_cast<int64_t>(explained * p * std::clamp((s - 0.5) / 0.5, 0.0, 1.0));
            };
            // From near the target (1.5 ms), so that reaching it uses up little of the grid's own bound.
            const auto phase = [](double s) { return 2'000'000 + static_cast<int64_t>(s * 2.5e6); };
            Controller controller;
            int64_t farthestNs = 0;
            const StreamOutcome o =
                RunStream(controller, periodNs, 11.0, phase, lead, [&](double, const Controller& c) {
                    farthestNs = std::max(farthestNs, std::llabs(c.OffsetNs()));
                });
            INFO("period " << periodNs << ", leads explain " << explained << " of it: gave up " << o.giveUps << " ("
                           << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds << " s, the grid moved up to "
                           << farthestNs / 1e6 << " ms");
            CHECK(o.giveUps == 1);
            CHECK(farthestNs <= periodNs / 2 + 12'000'000);
            CHECK(o.lastGiveUp == (explained < 0.5 ? GiveUpReason::NoLock : GiveUpReason::Budget));
            if (explained < 0.5)
            {
                const double expected = (12.0 + explained * p / 1e6) / 2.5; // the hold's 12 ms beyond what the leads explain
                CHECK(std::fabs(o.firstGiveUpSeconds - expected) < 0.5);
            }
        }
    }
}

// Leads that explain less than a quarter of a period take no period off either, whatever their direction: here the phase
// slides against them, and the hold ends as soon as it does without them.
TEST_CASE("Phase lock's start-up hold gives leads that explain little no period", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod72, kPeriod, kPeriod120})
    {
        const double p = static_cast<double>(periodNs);
        const auto lead = [=](double s) {
            return 36'400'000 - static_cast<int64_t>(0.15 * p * std::clamp((s - 0.5) / 0.5, 0.0, 1.0));
        };
        const auto phase = [](double s) { return 2'000'000 - static_cast<int64_t>(s * 2.5e6); };
        Controller controller;
        const StreamOutcome o = RunStream(controller, periodNs, 11.0, phase, lead);
        const double expected = (12.0 - 0.15 * p / 1e6) / 2.5;
        INFO("period " << periodNs << ": gave up " << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp) << ") at "
                       << o.firstGiveUpSeconds << " s, expected " << expected);
        CHECK(o.giveUps == 1);
        CHECK(o.lastGiveUp == GiveUpReason::NoLock);
        CHECK(std::fabs(o.firstGiveUpSeconds - expected) < 0.5);
    }
}

// Nor may the leads hide such a slide. Here they explain 0.3 of a period, and the phase slides 14 ms the other way, more
// than any start-up ramp: together that looks like a wake followed the short way round, but the phase itself has left the
// hold's 12 ms. Then it stands still, so that a hold that let it pass would take the moved grid for its new reference.
TEST_CASE("Phase lock's start-up hold ends for a slide against the leads too", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod72, kPeriod, kPeriod120})
    {
        for (const double direction : {1.0, -1.0})
        {
            const double p = static_cast<double>(periodNs);
            const auto lead = [=](double s) {
                return 36'400'000 - static_cast<int64_t>(direction * 0.3 * p * std::clamp((s - 0.5) / 0.5, 0.0, 1.0));
            };
            const auto phase = [=](double s) { // from the packages' aim, 2.5 ms a second for 5.6 s
                return 3'500'000 - static_cast<int64_t>(direction * std::min(s, 5.6) * 2.5e6);
            };
            Controller controller(Settings{.targetNs = 1'500'000, .targetExtraNs = 2'000'000, .targetFixed = true});
            const StreamOutcome o = RunStream(controller, periodNs, 20.0, phase, lead);
            INFO("period " << periodNs << ", direction " << direction << ": gave up " << o.giveUps << " ("
                           << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds << " s, the grid moved "
                           << static_cast<double>(controller.OffsetNs()) / 1e6 << " ms");
            CHECK(o.giveUps == 1);
            CHECK(o.lastGiveUp == GiveUpReason::NoLock);
            CHECK(std::fabs(o.firstGiveUpSeconds - 12.0 / 2.5) < 0.5);
        }
    }
}

// But a wake that moves slowly is followed as it goes, all of it told by the leads: no period is taken off and nothing
// slid, however far the phase itself went. (Found in review: a guard without this held only for a wake that comes later.)
TEST_CASE("Phase lock's start-up hold follows a wake that moves slowly, either way", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod72, kPeriod, kPeriod120})
    {
        for (const double wakeMs : {-13.0, -10.0, 10.0, 13.0})
        {
            for (const double picturesMs : {0.0, 3.0}) // the pictures come that much later within the first second
            {
                const auto later = [=](double s) { return wakeMs * 1e6 * std::clamp((s - 0.5) / 3.0, 0.0, 1.0); };
                const auto lead = [=](double s) { return 24'000'000 - static_cast<int64_t>(later(s)); };
                const auto phase = [=](double s) {
                    return 5'700'000 + static_cast<int64_t>(later(s) - picturesMs * 1e6 * std::clamp(s - 0.6, 0.0, 1.0));
                };
                Controller controller(Settings{.targetNs = 1'500'000, .targetExtraNs = 2'000'000, .targetFixed = true});
                const StreamOutcome o = RunStream(controller, periodNs, 20.0, phase, lead);
                INFO("period " << periodNs << ", wake " << wakeMs << " ms, pictures " << picturesMs << " ms: gave up "
                               << o.giveUps << " (" << GiveUpReasonName(o.lastGiveUp) << ") at " << o.firstGiveUpSeconds
                               << " s");
                CHECK(o.giveUps == 0);
            }
        }
    }
}

// v3f: a measured run at 61 s (120 Hz): a locked lock saw its reports' median jump by a few ms for a few tenths of a second
// (the reports came in two groups 6 ms apart, and the median flipped between them), the full gain chased it at maxStep
// (6.9 ms in 1 s), and the lock went round. When a lock breaks, the grid now moves at the locked loop's pace for
// patience (0.5 s): a 3 ms jump of 0.4 s moves it less than a quarter of a period at 120 Hz (2.08 ms; 1.2-1.5 ms here,
// 2.7-2.8 ms without patience), while a step that stays is still followed.
TEST_CASE("Phase lock does not chase a short jump of a locked lock", "[phase-lock]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        for (const bool stays : {false, true})
        {
            Controller controller;
            const auto phase = [=](double s) {
                const bool jumped = s >= 30.0 && (stays || s < 30.4);
                return 5'000'000 + (jumped ? 3'000'000 : 0);
            };
            int64_t beforeNs = 0;
            int64_t farthestNs = 0;
            bool lockedBefore = false;
            const StreamOutcome o = RunStream(controller, periodNs, 40.0, phase, [](double) { return 0; },
                                              [&](double s, const Controller& c) {
                                                  if (s < 30.0)
                                                  {
                                                      beforeNs = c.OffsetNs();
                                                      lockedBefore = c.CurrentState() == State::Locked;
                                                  }
                                                  else
                                                  {
                                                      farthestNs = std::max(farthestNs, std::llabs(c.OffsetNs() - beforeNs));
                                                  }
                                              });
            INFO("period " << periodNs << (stays ? ", a step" : ", a jump of 0.4 s") << ": the grid moved up to "
                           << farthestNs / 1e6 << " ms, gave up " << o.giveUps);
            REQUIRE(lockedBefore);
            CHECK(o.giveUps == 0);
            CHECK(o.lastState == State::Locked);
            if (stays)
            {
                CHECK(farthestNs > 2'500'000); // followed
            }
            else
            {
                CHECK(farthestNs < 2'000'000);
            }
        }
    }
}

// phase_margin_extra_us: the lock aims the median decodedBeforeWake at its adapted target plus a fixed
// extra, so that pictures are decoded that much earlier on the headset and a hiccup of the Mac's pipeline shorter than
// the extra no longer costs a repeat. The adaptation itself (raise, lower, the costs) keeps working on the base target.
namespace
{

struct TraceHash
{
    uint64_t h = 1469598103934665603ULL; // FNV-1a
    void Add(int64_t v)
    {
        for (int i = 0; i < 8; ++i)
        {
            h ^= static_cast<uint64_t>(v >> (8 * i)) & 0xff;
            h *= 1099511628211ULL;
        }
    }
};

// Scenarios that exercise every path the target takes part in: acquiring and locking, raising and lowering, late
// reports, the start-up hold and lead holds (the hold's phase is taken against the target), and a give-up.
std::vector<Scenario> MarginScenarios()
{
    std::vector<Scenario> out;
    {
        Scenario s; // 90 Hz, decoder tail: the target adapts; the start-up ramp with leads
        s.seconds = 90.0;
        s.jitterMs = 0.6;
        s.tailShare = 0.15;
        s.tailMeanMs = 1.5;
        s.wakeRampNs = 7'000'000;
        s.reportWakeLead = true;
        s.noteSent = true;
        out.push_back(s);
    }
    {
        Scenario s; // 120 Hz, a Mac pipeline whose median wanders, a lead change later on
        s.macPeriod = kPeriod120;
        s.questPeriod = kPeriod120;
        s.seconds = 90.0;
        s.jitterMs = 0.5;
        s.tailShare = 0.05;
        s.tailMeanMs = 2.0;
        s.pipelineStepNs = 500'000;
        s.reportWakeLead = true;
        s.wakeChangeNs = 3'000'000;
        s.wakeChangeAtSeconds = 50.0;
        s.seed = 7;
        out.push_back(s);
    }
    {
        Scenario s; // 120 Hz, a picture usable only 3 ms after its stamp: raises to a high target
        s.macPeriod = kPeriod120;
        s.questPeriod = kPeriod120;
        s.seconds = 90.0;
        s.jitterMs = 0.6;
        s.usableAfterOutputNs = 3'000'000;
        s.seed = 3;
        out.push_back(s);
    }
    {
        Scenario s; // a stuck stamp near the target: gives up (slide)
        s.macPeriod = kPeriod120;
        s.questPeriod = kPeriod120;
        s.seconds = 120.0;
        s.stuckReportNs = 1'900'000;
        s.seed = 5;
        out.push_back(s);
    }
    return out;
}

uint64_t TraceOf(const Scenario& s, Controller& controller)
{
    const Result r = Simulate(s, controller);
    TraceHash hash;
    for (size_t i = 0; i < r.steps.size(); ++i)
    {
        hash.Add(r.steps[i]);
        hash.Add(r.offsets[i]);
        hash.Add(static_cast<int64_t>(r.states[i]));
    }
    const auto stats = controller.TakeStats();
    hash.Add(controller.TargetNs());
    hash.Add(controller.GiveUps());
    hash.Add(stats.lateReports);
    hash.Add(stats.skippedWakes);
    hash.Add(stats.repeatedRefreshes);
    hash.Add(r.repeatsSince);
    return hash.h;
}

} // namespace

// The traces of the default settings, taken before the setting existed: with the extra at
// its default of 0 the lock does exactly what it did, frame by frame.
TEST_CASE("Phase lock margin extra: the default is today's lock, frame by frame", "[phase-lock][margin-extra]")
{
#if !defined(_LIBCPP_VERSION)
    SKIP("the traces were taken with libc++'s random distributions");
#endif
    const std::vector<uint64_t> expected = {0x458acb46390df6aaULL, 0x8940deb4331bdfcaULL, 0xea596caec19a729aULL,
                                            0x05143380dc2ae8e8ULL};
    const std::vector<Scenario> scenarios = MarginScenarios();
    REQUIRE(scenarios.size() == expected.size());
    for (size_t i = 0; i < scenarios.size(); ++i)
    {
        Controller controller;
        const uint64_t trace = TraceOf(scenarios[i], controller);
        INFO("scenario " << i << " trace 0x" << std::hex << trace);
        printf("margin-extra golden scenario %zu 0x%016llx\n", i, static_cast<unsigned long long>(trace));
        CHECK(trace == expected[i]);
    }
}

// The extra is a shift of the target, nothing else: a lock with extra E behaves frame by frame like a lock whose target
// and its limits are all E higher (the adaptation's steps, the late reports, the holds, the give-ups).
TEST_CASE("Phase lock margin extra: the same lock as a target higher by the extra", "[phase-lock][margin-extra]")
{
    for (int64_t extraNs : {250'000LL, 1'000'000LL, 1'750'000LL})
    {
        const std::vector<Scenario> scenarios = MarginScenarios();
        for (size_t i = 0; i < scenarios.size(); ++i)
        {
            const Settings base;
            Controller withExtra(Settings{.targetExtraNs = extraNs});
            Controller shifted(Settings{.targetNs = base.targetNs + extraNs,
                                        .minTargetNs = base.minTargetNs + extraNs,
                                        .maxTargetNs = base.maxTargetNs + extraNs});
            const Result a = Simulate(scenarios[i], withExtra);
            const Result b = Simulate(scenarios[i], shifted);
            INFO("extra " << extraNs << " scenario " << i);
            CHECK(a.steps == b.steps);
            CHECK(a.offsets == b.offsets);
            CHECK(a.states == b.states);
            CHECK(withExtra.AimNs() == shifted.AimNs());
            CHECK(withExtra.TargetNs() + extraNs == shifted.TargetNs());
            CHECK(withExtra.GiveUps() == shifted.GiveUps());
            const auto statsA = withExtra.TakeStats();
            const auto statsB = shifted.TakeStats();
            CHECK(statsA.lateReports == statsB.lateReports);
            CHECK(statsA.targetExtraMs == static_cast<double>(extraNs) / 1e6);
            CHECK(statsB.targetExtraMs == 0.0);
        }
    }
}

TEST_CASE("Phase lock margin extra: clamped to 0-5 ms", "[phase-lock][margin-extra]")
{
    CHECK(Controller(Settings{}).AimNs() == Settings{}.targetNs);
    CHECK(Controller(Settings{.targetExtraNs = 700'000}).AimNs() == Settings{}.targetNs + 700'000);
    CHECK(Controller(Settings{.targetExtraNs = -700'000}).AimNs() == Settings{}.targetNs);
    CHECK(Controller(Settings{.targetExtraNs = 60'000'000}).AimNs() == Settings{}.targetNs + 5'000'000);
}

// Against the simulated headset, with the target held at 1.5 ms (no adaptation): the pictures are decoded the extra
// earlier before the wake, and wait that much longer for the pick-up. That wait is the latency the extra costs: the
// headset's refreshes do not move, the Mac's frame (and its pose read) moves earlier by the extra.
TEST_CASE("Phase lock margin extra: pictures decoded that much earlier, the wait longer by as much",
          "[phase-lock][margin-extra]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        Scenario s;
        s.macPeriod = periodNs;
        s.questPeriod = periodNs;
        s.jitterMs = 0.3;
        s.seconds = 90.0;
        const int64_t fixed = 1'500'000;
        std::vector<double> medians;
        std::vector<double> waits;
        for (int64_t extraNs : {0LL, 500'000LL, 1'000'000LL, 2'000'000LL})
        {
            Controller controller(Settings{.minTargetNs = fixed, .maxTargetNs = fixed, .targetExtraNs = extraNs});
            const Result r = Simulate(s, controller, 30.0);
            medians.push_back(Median(After(r, 30'000'000'000, r.decodedBeforeWake)));
            waits.push_back(Median(After(r, 30'000'000'000, r.pickupWaits)));
            INFO("period " << periodNs << " extra " << extraNs << ": median decodedBeforeWake " << medians.back()
                           << " pickup wait " << waits.back() << " gave up " << controller.GiveUps());
            CHECK(controller.GiveUps() == 0);
            CHECK(controller.CurrentState() == State::Locked);
            CHECK(std::abs(medians.back() - static_cast<double>(fixed + extraNs)) < 200'000.0);
            CHECK(std::abs((waits.back() - waits.front()) - static_cast<double>(extraNs)) < 200'000.0);
        }
    }
}

// What it is for: the Mac's GPU hiccups now and then (1-2.5 ms, a few % of the frames). At the adapted target such a
// frame misses its refresh; with an extra above the hiccups it does not. With the default adaptation on, at 120 Hz.
TEST_CASE("Phase lock margin extra: Mac hiccups shorter than the extra cost no repeats", "[phase-lock][margin-extra]")
{
    Scenario s;
    s.macPeriod = kPeriod120;
    s.questPeriod = kPeriod120;
    s.jitterMs = 0.25;
    s.tailShare = 0.05;
    s.tailMeanMs = 1.2;
    s.seconds = 150.0;
    s.noteSent = true;
    double previousShare = 1.0;
    double previousWait = 0.0;
    for (int64_t extraNs : {0LL, 1'000'000LL, 2'500'000LL})
    {
        Controller controller(Settings{.targetExtraNs = extraNs});
        const Result r = Simulate(s, controller, 60.0);
        const double share = static_cast<double>(r.repeatsSince) / static_cast<double>(r.refreshesSince);
        const double wait = Median(After(r, 60'000'000'000, r.pickupWaits));
        printf("margin-extra 120 Hz, 5 %% hiccups of 1.2 ms: extra %.2f ms  repeated %.2f %%  median wait %.2f ms  "
               "target %.2f aim %.2f ms\n",
               static_cast<double>(extraNs) / 1e6, 100.0 * share, wait / 1e6,
               static_cast<double>(controller.TargetNs()) / 1e6, static_cast<double>(controller.AimNs()) / 1e6);
        INFO("extra " << extraNs << " repeated " << share << " wait " << wait);
        CHECK(controller.GiveUps() == 0);
        if (extraNs > 0)
        {
            CHECK(share < previousShare);
            CHECK(wait > previousWait);
        }
        previousShare = share;
        previousWait = wait;
    }
    CHECK(previousShare < 0.005);
}

// phase_sync_target_fixed: the target stays where it starts for the whole stream, so that an A/B of
// phase_margin_extra_us shifts the aim by the extra and nothing else. Off by default: the traces above are unchanged.
namespace
{

bool TargetNeverMoved(const Result& r, int64_t targetNs)
{
    return std::all_of(r.targets.begin(), r.targets.end(), [targetNs](int64_t t) { return t == targetNs; });
}

bool TargetMoved(const Result& r, int64_t targetNs, bool up)
{
    return std::any_of(r.targets.begin(), r.targets.end(),
                       [targetNs, up](int64_t t) { return up ? t > targetNs : t < targetNs; });
}

} // namespace

// Scenarios in which the adaptive target goes up (a decoder tail at 90 Hz; a picture usable 3 ms after its stamp at
// 120 Hz, with the two-step raise) and down (a quiet decoder from 2.5 ms): fixed, it stays where it started, every frame.
// A fixed 1.5 ms against a picture usable 3 ms after its stamp misses most refreshes: the repeats give-up still ends it.
TEST_CASE("Phase lock target fixed: no raise and no lower", "[phase-lock][margin-extra]")
{
    struct Case
    {
        Scenario s;
        int64_t targetNs;
        bool up;         // the adaptive target goes up (else down)
        bool tooShort;   // the fixed target is far too short: the lock costs more than no lock and gives up (repeats)
    };
    std::vector<Case> cases;
    {
        Case c{.targetNs = 1'500'000, .up = true, .tooShort = false};
        c.s.jitterMs = 0.6;
        c.s.tailShare = 0.15;
        c.s.tailMeanMs = 1.5;
        c.s.seconds = 90.0;
        cases.push_back(c);
    }
    {
        Case c{.targetNs = 1'500'000, .up = true, .tooShort = true};
        c.s.macPeriod = kPeriod120;
        c.s.questPeriod = kPeriod120;
        c.s.jitterMs = 0.6;
        c.s.usableAfterOutputNs = 3'000'000;
        c.s.seconds = 90.0;
        c.s.seed = 3;
        cases.push_back(c);
    }
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        Case c{.targetNs = 2'500'000, .up = false, .tooShort = false};
        c.s.macPeriod = periodNs;
        c.s.questPeriod = periodNs;
        c.s.jitterMs = 0.2;
        c.s.seconds = 60.0;
        cases.push_back(c);
    }
    for (size_t i = 0; i < cases.size(); ++i)
    {
        const Case& c = cases[i];
        Controller adaptive(Settings{.targetNs = c.targetNs});
        const Result a = Simulate(c.s, adaptive);
        Controller fixed(Settings{.targetNs = c.targetNs, .targetFixed = true});
        const Result f = Simulate(c.s, fixed);
        INFO("case " << i << ": adaptive ends at " << adaptive.TargetNs() << ", fixed at " << fixed.TargetNs());
        REQUIRE(TargetMoved(a, c.targetNs, c.up)); // the scenario does provoke it
        CHECK(TargetNeverMoved(f, c.targetNs));
        CHECK(!TargetMoved(f, c.targetNs, !c.up));
        CHECK(fixed.TargetNs() == c.targetNs);
        const auto stats = fixed.TakeStats();
        if (c.tooShort)
        {
            CHECK(fixed.GiveUps() >= 1); // the safety: through the give-up and its retries the target stays
            CHECK(stats.lastGiveUp == GiveUpReason::Repeats);
        }
        else
        {
            CHECK(fixed.GiveUps() == 0);
        }
        CHECK(stats.targetFixed);
        CHECK(stats.targetMs == static_cast<double>(c.targetNs) / 1e6);
        CHECK(!adaptive.TakeStats().targetFixed);
    }
}

// Fixed, the aim is the configured target plus the extra, exactly, all stream long, also where the adaptive target
// would have been raised; the pictures are decoded at that aim.
TEST_CASE("Phase lock target fixed: the aim is the target plus the extra", "[phase-lock][margin-extra]")
{
    for (int64_t periodNs : {kPeriod, kPeriod120})
    {
        Scenario s;
        s.macPeriod = periodNs;
        s.questPeriod = periodNs;
        s.jitterMs = 0.3;
        s.tailShare = 0.08;
        s.tailMeanMs = 1.5;
        s.seconds = 90.0;
        for (int64_t targetNs : {1'000'000LL, 1'500'000LL, 2'000'000LL})
        {
            for (int64_t extraNs : {0LL, 500'000LL, 1'000'000LL})
            {
                Controller controller(Settings{.targetNs = targetNs, .targetExtraNs = extraNs, .targetFixed = true});
                CHECK(controller.AimNs() == targetNs + extraNs);
                const Result r = Simulate(s, controller, 30.0);
                const double median = Median(After(r, 30'000'000'000, r.decodedBeforeWake));
                INFO("period " << periodNs << " target " << targetNs << " extra " << extraNs << ": median "
                               << median);
                CHECK(TargetNeverMoved(r, targetNs));
                CHECK(controller.AimNs() == targetNs + extraNs);
                CHECK(controller.GiveUps() == 0);
                CHECK(std::abs(median - static_cast<double>(targetNs + extraNs)) < 200'000.0);
                const auto stats = controller.TakeStats();
                CHECK(stats.targetMs == static_cast<double>(targetNs) / 1e6);
                CHECK(stats.targetExtraMs == static_cast<double>(extraNs) / 1e6);
            }
        }
    }
}

// Fixed is the lock with its limits pinned to the target, frame by frame: the repeats give-up stays as at the highest
// target (it still gives up where the lock costs more than no lock, here a picture usable 7 ms after its stamp).
TEST_CASE("Phase lock target fixed: the lock with min and max at the target, give-up included",
          "[phase-lock][margin-extra]")
{
    std::vector<Scenario> scenarios = MarginScenarios();
    {
        Scenario s;
        s.jitterMs = 0.6;
        s.usableAfterOutputNs = 7'000'000;
        s.seconds = 200.0;
        scenarios.push_back(s);
    }
    for (size_t i = 0; i < scenarios.size(); ++i)
    {
        Controller fixed(Settings{.targetExtraNs = 750'000, .targetFixed = true});
        Controller pinned(Settings{.minTargetNs = Settings{}.targetNs, .maxTargetNs = Settings{}.targetNs,
                                   .targetExtraNs = 750'000});
        const Result a = Simulate(scenarios[i], fixed);
        const Result b = Simulate(scenarios[i], pinned);
        INFO("scenario " << i);
        CHECK(a.steps == b.steps);
        CHECK(a.offsets == b.offsets);
        CHECK(a.states == b.states);
        CHECK(fixed.GiveUps() == pinned.GiveUps());
        if (i == scenarios.size() - 1)
        {
            CHECK(fixed.GiveUps() >= 1);
            CHECK(fixed.TakeStats().lastGiveUp == GiveUpReason::Repeats);
        }
    }
}
