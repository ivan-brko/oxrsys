// SPDX-License-Identifier: MPL-2.0
// The phase lock against a simulated headset: two clocks that drift, a pipeline with jitter, reports that arrive late,
// get lost or stop, and a headset at another rate.

#include <catch2/catch_test_macros.hpp>

#include "PhaseLock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <random>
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
    int64_t usableAfterOutputNs = 0; // a picture can be picked up only this long after its output stamp (review 1, F2)
    double reconnectEverySeconds = 0; // > 0: a new connection this often (ForgetReports, as on every Connected)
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
    auto questWake = [&](int64_t k) {
        return s.firstQuestWake + static_cast<int64_t>(std::llround(questPeriod * static_cast<double>(k)));
    };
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
            deadline += kPeriod / 3; // the new grid has another phase
        }

        if (nextReconnect >= 0 && frameStart >= nextReconnect)
        {
            controller.ForgetReports();
            nextReconnect += static_cast<int64_t>(s.reconnectEverySeconds * 1e9);
        }
        const int64_t step = controller.OnFrame(frameStart, kPeriod);
        r.steps.push_back(step);
        r.frameTimes.push_back(deadline);
        r.states.push_back(controller.CurrentState());
        r.offsets.push_back(controller.OffsetNs());
        r.adaptationIdle.push_back(controller.AdaptationIdle());

        // The picture of this frame: submitted 2 ms after the start, decoded after the pipeline.
        double delay = static_cast<double>(s.pipelineNs) + jitter(rng);
        if (s.tailShare > 0 && unit(rng) < s.tailShare)
        {
            delay += tail(rng);
        }
        inFlight.push_back({frameStart + static_cast<int64_t>(delay), frameStart + 2'000'000});

        deadline += kPeriod + step;
    }
    return r;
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
// was early enough when it was not. Review 1, F2: with the target capped at 2.5 ms the lock sat at the worst phase from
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
        CHECK(on.TargetNs() > 2'500'000);
        CHECK(on.TargetNs() <= 5'000'000);
        // Better than off: a shorter wait, at most a point more repeats, and less latency counting a repeat as a period.
        CHECK(waitOn < waitOff);
        CHECK(repeatsOn <= repeatsOff + 0.01);
        CHECK(waitOn + repeatsOn * kPeriod < waitOff + repeatsOff * kPeriod - 2.0e6);
        CHECK(on.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock gives up when even the highest target repeats more than no lock", "[phase-lock]")
{
    // A margin of 7 ms would be needed: beyond the 5 ms the target may reach.
    Scenario s;
    s.jitterMs = 0.6;
    s.usableAfterOutputNs = 7'000'000;
    s.seconds = 200.0;
    Controller controller;
    const Result r = Simulate(s, controller, 100.0);
    auto stats = controller.TakeStats();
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

// Review 2, R3: a retry must start clean. A "worse" timer or a raise block left from before the give-up made the retry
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
// up and keep the average frame rate, whatever the value. This is the review's probe 1, which ran away by up to 534 ms
// in 60 s before.
TEST_CASE("Phase lock gives up on reports that do not follow the grid", "[phase-lock]")
{
    struct Case
    {
        int64_t stuckNs;
        GiveUpReason reason;
    };
    // 6 and 3 ms: far from the target, so it never locks. 0.5 and 1.9 ms: the move history pulls the corrected error
    // to a third of the distance, so it looks locked while it slides.
    for (const Case c : {Case{6'000'000, GiveUpReason::NoLock}, Case{3'000'000, GiveUpReason::NoLock},
                         Case{500'000, GiveUpReason::Slide}, Case{1'900'000, GiveUpReason::Slide}})
    {
        Scenario s;
        s.stuckReportNs = c.stuckNs;
        s.seconds = 600.0;
        Controller controller;
        const Result r = Simulate(s, controller);
        auto stats = controller.TakeStats();
        INFO("stuck at " << c.stuckNs << " ns, gave up " << controller.GiveUps() << " times, offset "
                         << controller.OffsetNs() << " ns, last reason " << GiveUpReasonName(stats.lastGiveUp));
        CHECK(controller.GiveUps() >= 3);
        // 0.5 ms is near enough to the target to look locked at times: either rule may be the one that trips.
        CHECK((stats.lastGiveUp == c.reason ||
               (c.stuckNs == 500'000 && stats.lastGiveUp == GiveUpReason::NoLock)));
        // The budget holds at every frame: |moves| <= one period + 200 ppm of the time.
        for (size_t i = 0; i < r.offsets.size(); ++i)
        {
            const double allowed = static_cast<double>(kPeriod) + 200e-6 * static_cast<double>(r.frameTimes[i]);
            REQUIRE(std::fabs(static_cast<double>(r.offsets[i])) <= allowed + 100'000);
        }
        // In practice far less: retries after 30, 60, 120, 240 s, each at most 3/4 of a period (no_lock) or 3 ms in 2 s
        // (slide). Over 600 s that is at most about 70 ppm, and it falls with every retry.
        const double ppm = std::fabs(static_cast<double>(controller.OffsetNs())) / 600e9 * 1e6;
        CHECK(ppm < 80.0);
        // Most of the time the grid is held.
        size_t held = 0;
        for (State state : r.states)
        {
            held += state == State::GaveUp ? 1 : 0;
        }
        CHECK(static_cast<double>(held) > 0.9 * static_cast<double>(r.states.size()));
        // A new connection does not end a give-up (review 2, R1): only the retry does.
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

// Review 2, R1: a new connection used to renew the budget and the retry wait, so a stuck stamp that reconnects every 2 s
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
                const double allowed = static_cast<double>(kPeriod) + 200e-6 * static_cast<double>(r.frameTimes[i]);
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
        const double allowed = static_cast<double>(kPeriod) + 200e-6 * static_cast<double>(t - 1'000'000'000);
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
