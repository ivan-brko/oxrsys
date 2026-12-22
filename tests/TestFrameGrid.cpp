// SPDX-License-Identifier: MPL-2.0
// The frame grid over a stall of the app (FrameGrid.h), alone and with the phase lock against a simulated headset, with
// a made-up clock: Lane runs the steps of Session::WaitFrame (Pacer), and nothing waits.

#include <catch2/catch_test_macros.hpp>

#include "FrameGrid.h"
#include "PhaseLock.h"
#include "PhaseLockConfig.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <random>
#include <utility>
#include <vector>

using oxrsys::frame_grid::Advance;
using oxrsys::frame_grid::Next;
using oxrsys::frame_grid::Pacer;
using oxrsys::frame_grid::TimePoint;
using oxrsys::phase_lock::Controller;
using oxrsys::phase_lock::Report;
using oxrsys::phase_lock::Settings;
using oxrsys::phase_lock::State;
using oxrsys::phase_lock::Wrap;

namespace
{

constexpr int64_t kSecond = 1'000'000'000;
constexpr int64_t kPeriods[] = {11'111'111, 8'333'333}; // 90 and 120 Hz

TimePoint At(int64_t ns) { return TimePoint(std::chrono::nanoseconds(ns)); }
int64_t Ns(TimePoint t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }

// The settings that matter to the Pacer.
ConfigValues ConfigWith(bool keepPhase, bool phaseSync = true)
{
    ConfigValues config;
    config.phaseSync = phaseSync;
    config.phaseSyncKeepOverStall = keepPhase;
    return config;
}

// What the headset's display and the pipeline do in a Lane.
struct World
{
    int64_t period = kPeriods[0];
    double driftPpm = -35.0;           // the display against the Mac's grid (measured on 22 December 2026)
    int64_t firstWake = 3'700'000;
    int64_t pipelineNs = 30'000'000;   // submitted to decoded
    double jitterMs = 0.4;
    double wakeJitterMs = 1.0;         // the Mac's sleep wakes late by up to this
    int64_t workNs = 6'000'000;        // an ordinary frame, from its begin to the next xrWaitFrame
    double workJitterMs = 0.5;
    int64_t wakeRampNs = 0;            // the wake moves this much later in the 8 s after rampAt (the headset's app start)
    int64_t rampAt = 0;
    uint32_t seed = 1;
    // The time the app takes for the frame that begins at t; 0 = an ordinary frame.
    std::function<int64_t(int64_t t, std::mt19937& rng)> slow;
    std::function<int64_t(int64_t t)> moreWork; // an ordinary frame's work at t is workNs and this
    std::function<void(Report& report, int64_t t)> tamper; // what the headset says instead
};

struct Frame
{
    int64_t began = 0;
    int64_t deadline = 0; // of the next frame, after the lock's move
    int64_t errorNs = 0;  // how far that deadline is from where the lock wants it (positive: too early), by the display
    int64_t lateNs = 0;
    State state = State::NoData;
    bool seeded = false;
    bool skipped = false;
    bool inHold = false;
    int64_t offset = 0;
};

// The everyday package's lock: the target fixed at 1.5 ms, 2 ms extra.
Settings Everyday()
{
    Settings settings;
    settings.targetFixed = true;
    settings.targetExtraNs = 2'000'000;
    return settings;
}

struct Lane
{
    World world;
    bool keepPhase;
    Controller controller;
    std::vector<Frame> frames;
    struct Refresh
    {
        int64_t at;
        bool fresh;
    };
    std::vector<Refresh> refreshes;

    explicit Lane(World w, bool keep = true, Settings settings = Everyday())
        : world(std::move(w)), keepPhase(keep), controller(settings), rng(world.seed)
    {
    }

    // The app and the headset until the time end (ns after the start).
    void Run(int64_t end)
    {
        std::normal_distribution<double> gauss(0.0, 1.0);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        while (arrived < end)
        {
            // Session::WaitFrame.
            const std::chrono::nanoseconds period(world.period);
            const int64_t began = pacer.Waits(At(arrived), period)
                                      ? Ns(pacer.Deadline()) + static_cast<int64_t>(unit(rng) * world.wakeJitterMs * 1e6)
                                      : arrived;
            ShowUntil(began);
            const Next next = pacer.Begin(At(arrived), At(began), period, ConfigWith(keepPhase));
            pacer.Steer(controller);
            const int64_t deadline = Ns(pacer.Deadline());

            frames.push_back({began, deadline, Error(deadline), next.late.count(), controller.CurrentState(), next.seeded,
                              next.skipped, controller.InHold(), controller.OffsetNs()});

            int64_t work = world.slow ? world.slow(began, rng) : 0;
            if (work == 0)
            {
                work = WorkAt(began) + static_cast<int64_t>(gauss(rng) * world.workJitterMs * 1e6);
            }
            arrived = began + std::max<int64_t>(work, 100'000);
            controller.NoteSent(arrived);
            pictures.push_back({arrived, arrived + world.pipelineNs + static_cast<int64_t>(gauss(rng) * world.jitterMs * 1e6)});
        }
    }

    // How long before the headset's wake a picture is decoded whose frame begins at the deadline, less the lock's aim.
    int64_t Error(int64_t at) const
    {
        const int64_t decoded = at + static_cast<int64_t>(world.wakeJitterMs * 0.5e6) + WorkAt(at) + world.pipelineNs;
        const double period = DisplayPeriod();
        const int64_t k = static_cast<int64_t>(std::ceil(static_cast<double>(decoded - Wake(0)) / period));
        return Wrap(Wake(k) - decoded - controller.AimNs(), world.period);
    }

private:
    int64_t WorkAt(int64_t t) const { return world.workNs + (world.moreWork ? world.moreWork(t) : 0); }
    double DisplayPeriod() const { return static_cast<double>(world.period) * (1.0 + world.driftPpm * 1e-6); }
    int64_t Ramp(int64_t t) const
    {
        const double s = std::clamp(static_cast<double>(t - world.rampAt) / 1e9, 0.0, 8.0);
        return static_cast<int64_t>(static_cast<double>(world.wakeRampNs) * (1.0 - std::exp(-s / 3.0)) /
                                    (1.0 - std::exp(-8.0 / 3.0)));
    }
    int64_t Wake(int64_t k) const
    {
        const int64_t refresh = world.firstWake + static_cast<int64_t>(std::llround(DisplayPeriod() * static_cast<double>(k)));
        return refresh + Ramp(refresh);
    }

    // The headset's refreshes up to t: each shows the newest picture decoded, and reports it.
    void ShowUntil(int64_t t)
    {
        std::normal_distribution<double> gauss(0.0, 1.0);
        for (; Wake(wakeIndex) + 400'000 <= t; ++wakeIndex)
        {
            const int64_t wake = Wake(wakeIndex);
            const Picture* newest = nullptr;
            for (const Picture& p : pictures)
            {
                newest = p.decoded <= wake + 400'000 && (newest == nullptr || p.submitted > newest->submitted) ? &p : newest;
            }
            ++since;
            refreshes.push_back({wake, newest != nullptr});
            if (newest == nullptr)
            {
                continue;
            }
            Report report;
            report.presentationTimeNs = newest->submitted;
            report.decodedBeforeWakeNs = wake - newest->decoded;
            report.displayPeriodNs = static_cast<int64_t>(std::llround(DisplayPeriod()));
            report.refreshes = since;
            report.wakeLeadNs = 27'200'000 - Ramp(wake) + static_cast<int64_t>(gauss(rng) * 100'000);
            since = 0;
            if (world.tamper)
            {
                world.tamper(report, wake);
            }
            reports.push_back({wake + 2'000'000, report});
            const int64_t shown = newest->submitted;
            pictures.erase(std::remove_if(pictures.begin(), pictures.end(),
                                          [shown](const Picture& p) { return p.submitted <= shown; }),
                           pictures.end());
        }
        for (; !reports.empty() && reports.front().arrives <= t; reports.pop_front())
        {
            controller.Push(reports.front().report);
        }
    }

    struct Picture
    {
        int64_t submitted;
        int64_t decoded;
    };
    struct Pending
    {
        int64_t arrives;
        Report report;
    };
    std::mt19937 rng;
    std::deque<Picture> pictures;
    std::deque<Pending> reports;
    Pacer pacer;
    int64_t arrived = 5'000'000;
    int64_t wakeIndex = 0;
    uint32_t since = 0;
};

// One stall: the first frame after `at` takes `ns`.
auto OneStall(int64_t at, int64_t ns)
{
    return [at, ns, done = false](int64_t t, std::mt19937&) mutable {
        const bool now = !done && t >= at;
        done = done || now;
        return now ? ns : 0;
    };
}

// The tour of the car app, as in the runs of 22 December 2026: every 20 s another scene. Its first picture takes 37 to
// 70 ms, and for 0.8 to 1.8 s the pictures take 8 to 45 ms while meshes change: 40 to 50 of the 90 or 120 deadlines a
// second go without a picture. Each scene has its own load: an ordinary picture takes up to 1.5 ms more or less. Two in
// twelve are scenes the Mac can hardly draw: their pictures take a period less 0.1 to 0.6 ms, one in 20 of them 2 ms more,
// so that the app catches up slowly or not at all with what it lost in the scene change.
constexpr int64_t kSceneNs = 20 * kSecond;
constexpr int64_t kTourStart = 20 * kSecond;
constexpr int kScenes = 24;
constexpr int64_t kTourEnd = kTourStart + kScenes * kSceneNs;

int SceneAt(int64_t t) { return t < kTourStart ? -1 : static_cast<int>((t - kTourStart) / kSceneNs); }
bool HardScene(int scene) { return scene % 12 == 3 || scene % 12 == 7; }
bool SceneBegins(int64_t t) { return t >= kTourStart && (t - kTourStart) % kSceneNs < 2 * kSecond; }

// loads false: every scene has the ordinary load, so the lock has nothing to follow but the display's drift.
void AddTour(World& world, bool loads)
{
    std::mt19937 scenes(world.seed + 1000);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::vector<int64_t> more, spell;
    for (int i = 0; i <= kScenes; ++i)
    {
        more.push_back(static_cast<int64_t>(HardScene(i) ? static_cast<double>(world.period - world.workNs) -
                                                               (0.1 + 0.5 * unit(scenes)) * 1e6
                                                         : (unit(scenes) - 0.5) * 3e6));
        spell.push_back(static_cast<int64_t>((0.8 + unit(scenes)) * 1e9));
        more.back() = loads ? more.back() : 0;
    }
    std::vector<int64_t> ordinary = more;
    std::for_each(ordinary.begin(), ordinary.end(), [&](int64_t& ns) { ns += world.workNs; });
    world.moreWork = [more](int64_t t) { return SceneAt(t) < 0 ? 0 : more[static_cast<size_t>(SceneAt(t))]; };
    world.slow = [spell, ordinary, loads, shown = -1](int64_t t, std::mt19937& rng) mutable {
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        std::lognormal_distribution<double> loadingMs(std::log(15.0), 0.4);
        const int scene = SceneAt(t);
        const int64_t in = t - kTourStart - scene * kSceneNs;
        if (scene < 0)
        {
            return int64_t(0);
        }
        if (scene != std::exchange(shown, scene))
        {
            return static_cast<int64_t>((37.0 + 33.0 * unit(rng)) * 1e6);
        }
        if (in < spell[static_cast<size_t>(scene)])
        {
            return static_cast<int64_t>(std::clamp(loadingMs(rng), 8.0, 45.0) * 1e6);
        }
        if (loads && HardScene(scene) && unit(rng) < 0.05)
        {
            return ordinary[static_cast<size_t>(scene)] + 2'000'000;
        }
        return int64_t(0);
    };
}

struct Figures
{
    double lockedShare = 0;     // of the frames
    double farSeconds = 0;      // the grid more than 1 ms from the lock's aim
    double farOutsideSeconds = 0; // the same, without the first 2 s of each scene
    double missedPerScene = 0;    // deadlines without a frame
    int64_t worstNs = 0, worstOutsideNs = 0;
    uint32_t giveUps = 0;
    double gaveUpSeconds = 0;
    double repeatedPct = 0;
    double repeatedOutsidePct = 0; // without the first 2 s of each scene
    int seeds = 0, skips = 0;
};

// adaptive: the default settings' lock, whose target adapts, and a pipeline as noisy as makes it adapt.
Figures RunTour(int64_t period, uint32_t seed, bool loads, bool keepPhase = true, bool tellLate = true, bool adaptive = false)
{
    World world;
    world.period = period;
    world.seed = seed;
    world.firstWake = period * (seed * 5 % 16) / 16;
    world.workNs = period / 2;
    AddTour(world, loads);
    world.jitterMs = adaptive ? 0.8 : world.jitterMs;
    Settings settings = adaptive ? Settings{} : Everyday();
    settings.maxLateNs = tellLate ? settings.maxLateNs : kSecond * 3600; // else every picture gives a phase, however late
    Lane lane(world, keepPhase, settings);
    lane.Run(kTourEnd);
    Figures f;
    size_t locked = 0, counted = 0;
    for (size_t i = 1; i < lane.frames.size(); ++i)
    {
        const Frame& frame = lane.frames[i];
        if (frame.began < kTourStart)
        {
            continue;
        }
        const double seconds = static_cast<double>(frame.began - lane.frames[i - 1].began) / 1e9;
        ++counted;
        locked += frame.state == State::Locked ? 1 : 0;
        f.gaveUpSeconds += frame.state == State::GaveUp ? seconds : 0.0;
        const bool far = std::llabs(frame.errorNs) > 1'000'000;
        f.farSeconds += far ? seconds : 0.0;
        f.farOutsideSeconds += far && !SceneBegins(frame.began) ? seconds : 0.0;
        f.worstNs = std::max<int64_t>(f.worstNs, std::llabs(frame.errorNs));
        f.worstOutsideNs = SceneBegins(frame.began) ? f.worstOutsideNs : std::max<int64_t>(f.worstOutsideNs, std::llabs(frame.errorNs));
        f.seeds += frame.seeded ? 1 : 0;
        f.skips += frame.skipped ? 1 : 0;
    }
    size_t all = 0, repeated = 0, outside = 0, repeatedOutside = 0;
    for (const auto& r : lane.refreshes)
    {
        if (r.at >= kTourStart)
        {
            ++all;
            repeated += r.fresh ? 0 : 1;
            outside += SceneBegins(r.at) ? 0 : 1;
            repeatedOutside += SceneBegins(r.at) || r.fresh ? 0 : 1;
        }
    }
    f.lockedShare = static_cast<double>(locked) / static_cast<double>(counted);
    f.missedPerScene = (static_cast<double>(kTourEnd - kTourStart) / static_cast<double>(period) -
                        static_cast<double>(counted)) / kScenes;
    f.giveUps = lane.controller.GiveUps();
    f.repeatedPct = 100.0 * static_cast<double>(repeated) / static_cast<double>(all);
    f.repeatedOutsidePct = 100.0 * static_cast<double>(repeatedOutside) / static_cast<double>(outside);
    return f;
}

} // namespace

TEST_CASE("Frame grid: a stall leaves deadlines out and keeps the phase", "[frame-grid]")
{
    const int64_t deadline = 1000 * kSecond;
    for (int64_t period : kPeriods)
    {
        const std::chrono::nanoseconds p(period);
        for (int64_t stall : {3 * period, 10 * period, 100 * period, 2 * kSecond, 5 * kSecond, int64_t(9'900'000'000)})
        {
            for (int64_t phase = 1; phase <= 64; ++phase)
            {
                const int64_t back = deadline + stall + period * phase / 64;
                INFO("period " << period << " stall " << stall << " phase " << phase << "/64");
                const Next next = Advance(At(deadline), p, At(back), At(back), p, true);
                REQUIRE(next.skipped);
                REQUIRE_FALSE(next.seeded);
                REQUIRE((Ns(next.deadline) - deadline) % period == 0); // the same phase, to the nanosecond
                REQUIRE(Ns(next.deadline) > back);                     // no deadline in the past: no burst
                REQUIRE(Ns(next.deadline) <= back + period);
                REQUIRE(next.late.count() == back - deadline);
            }
        }
        // An app that waits, and one a little late: every deadline stays, as before.
        for (int64_t late : {-period / 2, int64_t(0), period / 2, 3 * period})
        {
            const Next next = Advance(At(deadline), p, At(deadline + late), At(deadline + std::max<int64_t>(late, 0)), p, true);
            CHECK_FALSE(next.skipped);
            CHECK_FALSE(next.seeded);
            CHECK(Ns(next.deadline) == deadline + period);
            CHECK(next.late.count() == std::max<int64_t>(late, 0));
        }
    }
}

TEST_CASE("Frame grid: how late a frame is", "[frame-grid]")
{
    const int64_t deadline = 1000 * kSecond;
    for (int64_t period : kPeriods)
    {
        const std::chrono::nanoseconds p(period);
        // The app was in time and the Mac's sleep woke it 2.5 ms late: that is the wait's, not the app's.
        CHECK(Advance(At(deadline), p, At(deadline - 1), At(deadline + 2'500'000), p, true).late.count() == 0);
        // Woken so late that deadlines were missed: its picture is as late as an app's that stalled.
        const Next woken = Advance(At(deadline), p, At(deadline - 1), At(deadline + 4 * period), p, true);
        CHECK(woken.skipped);
        CHECK(woken.late.count() == 4 * period);
        // With the grid of before the lock is not told: it is the lock of before.
        CHECK(Advance(At(deadline), p, At(deadline + 5'000'000), At(deadline + 5'000'000), p, false).late.count() == 0);
    }
}

TEST_CASE("Frame grid: only a pause over 10 s, another refresh rate or the first frame seed a new grid", "[frame-grid]")
{
    const int64_t deadline = 1000 * kSecond;
    for (int64_t period : kPeriods)
    {
        const std::chrono::nanoseconds p(period);
        auto after = [&](int64_t back, std::chrono::nanoseconds gridPeriod, bool keepPhase) {
            const Next next = Advance(At(deadline), gridPeriod, At(back), At(back), p, keepPhase);
            if (next.seeded)
            {
                CHECK(Ns(next.deadline) == back + period); // from now
                CHECK(next.late.count() == 0);             // the first frame of the new grid is on it
                CHECK_FALSE(next.skipped);
            }
            return next.seeded;
        };
        const int64_t longest = deadline + period + 10 * kSecond;
        CHECK_FALSE(after(longest, p, true));
        CHECK(after(longest + 1, p, true));
        CHECK(after(deadline + 300 * kSecond, p, true)); // the app was paused for minutes
        // Another rate than the grid's: always, also in a stall that would keep the phase.
        const std::chrono::nanoseconds other(period == kPeriods[0] ? kPeriods[1] : kPeriods[0]);
        CHECK(after(deadline, other, true));
        CHECK(after(deadline + kSecond, other, true));
        CHECK(after(deadline, std::chrono::nanoseconds(0), true)); // the first frame
        // phase_sync or phase_sync_keep_over_stall off: any stall, from the same length on as before.
        CHECK(after(deadline + 3 * period + 1, p, false));
        CHECK_FALSE(after(deadline + 3 * period, p, false));
        CHECK(after(deadline + kSecond, p, false));
    }
}

namespace
{

// A report about a frame that began at `began`, decoded this long before the wake that showed it.
Report About(int64_t began, int64_t decodedBeforeWakeNs, int64_t period, uint32_t refreshes = 1, int64_t wakeLeadNs = 0)
{
    Report report;
    report.presentationTimeNs = began + 1'000'000;
    report.decodedBeforeWakeNs = decodedBeforeWakeNs;
    report.displayPeriodNs = period;
    report.refreshes = refreshes;
    report.wakeLeadNs = wakeLeadNs;
    return report;
}

} // namespace

TEST_CASE("Pacer hands each frame to the lock as Session::WaitFrame does", "[frame-grid][phase-lock][stall]")
{
    for (int64_t period : kPeriods)
    {
        const std::chrono::nanoseconds p(period);
        for (bool keepPhase : {true, false})
        {
            // An app that always comes 3 ms late: the lock is told so, or, with the grid of before, it is not.
            Pacer pacer;
            Controller lock;
            int64_t began = kSecond;
            for (int i = 0; i < 20; ++i)
            {
                REQUIRE_FALSE(pacer.Waits(At(began), p));
                pacer.Begin(At(began), At(began), p, ConfigWith(keepPhase));
                pacer.Steer(lock);
                lock.Push(About(began, 4'000'000, period));
                began = Ns(pacer.Deadline()) + 3'000'000;
            }
            const auto stats = lock.TakeStats();
            CHECK(stats.frames == 20);
            CHECK(stats.offGrid == (keepPhase ? 18 : 0)); // the first frame is on its new grid, the last report not read
            CHECK(stats.used == (keepPhase ? 1 : 19));

            // In time until the lock has moved the grid. A frame waits for the deadline as it was moved.
            for (int i = 0; i < 100; ++i)
            {
                REQUIRE(pacer.Waits(pacer.Deadline() - std::chrono::nanoseconds(1), p));
                REQUIRE_FALSE(pacer.Waits(pacer.Deadline(), p));
                const int64_t deadline = Ns(pacer.Deadline());
                const int64_t offset = lock.OffsetNs();
                pacer.Begin(At(deadline - 1), At(deadline), p, ConfigWith(keepPhase));
                pacer.Steer(lock);
                REQUIRE(Ns(pacer.Deadline()) == deadline + period + lock.OffsetNs() - offset);
                lock.Push(About(deadline, 4'000'000 - lock.OffsetNs(), period));
            }
            REQUIRE(lock.OffsetNs() > 1'000'000);

            // A stall: the lock goes on where it was, or starts anew with the new grid.
            CHECK(pacer.TakeSkips() == 0);
            const int64_t before = Ns(pacer.Deadline());
            const int64_t offset = lock.OffsetNs();
            pacer.Begin(At(before + 10 * period + 1), At(before + 10 * period + 1), p, ConfigWith(keepPhase));
            pacer.Steer(lock);
            CHECK(pacer.TakeSkips() == (keepPhase ? 1 : 0));
            CHECK(pacer.TakeSkips() == 0);
            if (keepPhase)
            {
                CHECK(std::llabs(lock.OffsetNs() - offset) <= Settings{}.maxStepNs);
                CHECK(Ns(pacer.Deadline()) == before + 11 * period + lock.OffsetNs() - offset);
            }
            else
            {
                CHECK(lock.OffsetNs() == 0);
                CHECK(lock.CurrentState() == State::NoData);
                CHECK(Ns(pacer.Deadline()) == before + 11 * period + 1);
            }
        }

        // Another refresh rate: a new grid, and a lock that starts anew.
        const std::chrono::nanoseconds other(period == kPeriods[0] ? kPeriods[1] : kPeriods[0]);
        Pacer pacer;
        Controller lock;
        int64_t began = kSecond;
        for (int i = 0; i < 40; ++i)
        {
            pacer.Begin(At(began), At(began), p, ConfigWith(true));
            pacer.Steer(lock);
            lock.Push(About(began, 4'000'000 - lock.OffsetNs(), period));
            began = Ns(pacer.Deadline());
        }
        REQUIRE(lock.OffsetNs() > 1'000'000);
        CHECK_FALSE(pacer.Waits(At(began - 1), other));
        pacer.Begin(At(began), At(began), other, ConfigWith(true));
        pacer.Steer(lock);
        CHECK(lock.OffsetNs() == 0);
        CHECK(Ns(pacer.Deadline()) == began + other.count());

        // Without phase_sync the lock moves nothing, and a stall gets a new grid whatever phase_sync_keep_over_stall says.
        for (int i = 0; i < 40; ++i)
        {
            const int64_t deadline = Ns(pacer.Deadline());
            lock.Push(About(deadline - other.count(), 4'000'000, other.count()));
            pacer.Begin(At(deadline), At(deadline), other, ConfigWith(true, false));
            pacer.Steer(lock);
            REQUIRE(Ns(pacer.Deadline()) == deadline + other.count());
        }
        const int64_t late = Ns(pacer.Deadline()) + 10 * other.count() + 1;
        CHECK(pacer.Begin(At(late), At(late), other, ConfigWith(true, false)).seeded);
        CHECK(Ns(pacer.Deadline()) == late + other.count());
    }
}

TEST_CASE("Pacer tells the lock when a frame began, not when the app came for it", "[frame-grid][phase-lock][stall]")
{
    // While a frame waits for its deadline, the picture of the one before is submitted. Its report is about that frame,
    // which began 3 ms late and gives no phase, not about the one that waits.
    for (int64_t period : kPeriods)
    {
        const std::chrono::nanoseconds p(period);
        Pacer pacer;
        Controller lock;
        pacer.Begin(At(kSecond), At(kSecond), p, ConfigWith(true));
        pacer.Steer(lock);
        for (int i = 0; i < 20; ++i)
        {
            const int64_t late = Ns(pacer.Deadline()) + 3'000'000;
            pacer.Begin(At(late), At(late), p, ConfigWith(true));
            pacer.Steer(lock);
            const int64_t deadline = Ns(pacer.Deadline());
            const int64_t arrived = deadline - 2'000'000;
            REQUIRE(pacer.Waits(At(arrived), p));
            Report report = About(late, 4'000'000, period);
            report.presentationTimeNs = arrived + 1'000'000;
            pacer.Begin(At(arrived), At(deadline + 100'000), p, ConfigWith(true));
            pacer.Steer(lock);
            lock.Push(report);
        }
        const int64_t last = Ns(pacer.Deadline());
        pacer.Begin(At(last), At(last), p, ConfigWith(true));
        pacer.Steer(lock);
        const auto stats = lock.TakeStats();
        CHECK(stats.offGrid == 20);
        CHECK(stats.used == 0);
        CHECK(stats.unmatched == 0);
    }
}

TEST_CASE("Phase lock's settings come from the settings file", "[phase-lock][config]")
{
    using oxrsys::phase_lock::FromConfig;
    ConfigValues config;
    config.phaseSyncTargetMs = 1.5f;
    config.phaseSyncTargetFixed = true;
    config.phaseMarginExtraUs = 2000;
    config.phaseSyncLateLimitUs = 3000;
    Settings settings = FromConfig(config);
    CHECK(settings.targetNs == 1'500'000);
    CHECK(settings.targetFixed);
    CHECK(settings.targetExtraNs == 2'000'000);
    CHECK(settings.maxLateNs == 3'000'000);
    CHECK(settings.minTargetNs == Settings{}.minTargetNs);
    CHECK(settings.maxTargetNs == Settings{}.maxTargetNs);

    // A target outside the range in which it adapts widens the range.
    config.phaseSyncTargetMs = 0.5f;
    CHECK(FromConfig(config).minTargetNs == 500'000);
    config.phaseSyncTargetMs = 7.0f;
    CHECK(FromConfig(config).maxTargetNs == 7'000'000);

    // A file without these keys.
    settings = FromConfig(ConfigValues{});
    CHECK_FALSE(settings.targetFixed);
    CHECK(settings.targetExtraNs == 0);
    CHECK(settings.maxLateNs == Settings{}.maxLateNs);
}

TEST_CASE("Phase lock goes on after a stall where it was", "[phase-lock][stall]")
{
    // Stalls of 3, 10 and 100 periods and of 5 and 9 s, from every phase of the grid, at 90 and 120 Hz.
    for (int64_t period : kPeriods)
    for (int64_t stall : {3 * period, 10 * period, 100 * period, 5 * kSecond, 9 * kSecond})
    for (int phase = 0; phase < 16; ++phase)
    {
        const int64_t at = 25 * kSecond;
        World world;
        world.period = period;
        world.workNs = period / 2;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 16;
        // More than 3 periods after the frame's own deadline: a stall for WaitFrame, whatever the frame's wake jitter.
        world.slow = OneStall(at, period + stall + period * phase / 16 + 1'000'000);
        Lane lane(world);
        lane.Run(at - period);
        lane.controller.TakeStats();
        REQUIRE(lane.controller.CurrentState() == State::Locked);
        REQUIRE_FALSE(lane.controller.InHold());
        const size_t before = lane.frames.size();
        std::vector<int64_t> errors;
        for (size_t i = before - 90; i < before; ++i)
        {
            errors.push_back(lane.frames[i].errorNs);
        }
        std::nth_element(errors.begin(), errors.begin() + 45, errors.end());
        const int64_t usual = errors[45];
        lane.Run(at + stall + 5 * kSecond);

        int skips = 0;
        size_t stalled = 0;
        int64_t worst = 0;
        size_t notLocked = 0;
        for (size_t i = before; i < lane.frames.size(); ++i)
        {
            const Frame& f = lane.frames[i];
            REQUIRE_FALSE(f.seeded);
            skips += f.skipped ? 1 : 0;
            stalled = f.skipped ? i : stalled;
            worst = std::max<int64_t>(worst, std::llabs(f.errorNs - usual));
            notLocked += f.state != State::Locked ? 1 : 0;
        }
        INFO("period " << period << " stall " << stall << " phase " << phase << ": worst " << worst << " ns, " << notLocked
                       << " frames not locked");
        REQUIRE(skips == 1);
        // As far as a lock may wander and still be one (Settings::unlockedNs), at every frame from before the stall on.
        CHECK(worst <= Settings{}.unlockedNs);
        CHECK(notLocked == 0);
        CHECK(lane.controller.GiveUps() == 0);
        // Pictures from before the stall whose reports came during it, and all later ones, have their frame.
        const auto stats = lane.controller.TakeStats();
        CHECK(stats.unmatched == 0);
        // No burst: from the stalled frame on, never more frames than deadlines, and one for the stalled frame itself.
        for (size_t n = 1; n <= 20; ++n)
        {
            const int64_t took = lane.frames[stalled + n].began - lane.frames[stalled].began;
            CHECK(took > static_cast<int64_t>(n - 1) * (period - 100'000));
        }
    }
}

TEST_CASE("Phase lock finds a display that drifted through a long stall", "[phase-lock][stall]")
{
    // The longest stall that keeps the phase, with the largest drift the guard believes (200 ppm): 2 ms off after it.
    for (int64_t period : kPeriods)
    for (double ppm : {-200.0, 200.0})
    for (int phase = 0; phase < 8; ++phase)
    {
        const int64_t at = 40 * kSecond;
        World world;
        world.period = period;
        world.workNs = period / 2;
        world.driftPpm = ppm;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 8;
        world.slow = OneStall(at, int64_t(9'900'000'000));
        Lane lane(world);
        lane.Run(at + 20 * kSecond);
        INFO("period " << period << " drift " << ppm << " phase " << phase);
        CHECK(lane.controller.GiveUps() == 0);
        const int64_t back = at + int64_t(9'900'000'000);
        for (const Frame& f : lane.frames)
        {
            if (f.began > kSecond)
            {
                REQUIRE_FALSE(f.seeded);
            }
            if (f.began > back + kSecond) // 2 ms at 0.1 ms per frame, and the 31 reports of the median: under a second
            {
                REQUIRE(f.state == State::Locked);
                REQUIRE(std::llabs(f.errorNs) <= 1'500'000);
            }
        }
    }
}

TEST_CASE("Phase lock keeps its phase over a tour of scenes that load", "[phase-lock][stall]")
{
    // 24 scenes, one every 20 s, each with a long picture and then 0.8 to 1.8 s of slow ones: about 40 pictures in a row that
    // begin off the grid, and several stalls. The scenes' own load is the same, so the grid must stay where it is.
    for (int64_t period : kPeriods)
    for (uint32_t seed = 1; seed <= 4; ++seed)
    {
        const Figures f = RunTour(period, seed, false);
        INFO("period " << period << " seed " << seed << ": give-ups " << f.giveUps << ", worst " << f.worstNs << " ns, skips "
                       << f.skips);
        CHECK(f.seeds == 0);
        CHECK(f.skips >= kScenes);
        CHECK(f.giveUps == 0);
        // At every frame, also while a scene loads: as far as a lock may wander and still be one. (The lock's own wobble
        // is up to 0.5 ms here.)
        CHECK(f.worstNs <= Settings{}.unlockedNs);
    }
}

TEST_CASE("Phase lock does not give up in a tour whose scenes differ in load", "[phase-lock][stall]")
{
    // The tour of 22 December: the grid has to follow the scenes' load, and in the hard scenes the app is behind it for
    // seconds. There the lock gave up in the headset (5 of 48 scene changes), and here it does with a grid that starts anew.
    for (int64_t period : kPeriods)
    {
        uint32_t giveUps = 0, giveUpsBefore = 0;
        double far = 0, farBefore = 0;
        for (uint32_t seed = 1; seed <= 8; ++seed)
        {
            const Figures f = RunTour(period, seed, true);
            const Figures before = RunTour(period, seed, true, false);
            giveUps += f.giveUps;
            giveUpsBefore += before.giveUps;
            far += f.farOutsideSeconds;
            farBefore += before.farOutsideSeconds;
        }
        INFO("period " << period << ": give-ups " << giveUps << " (before " << giveUpsBefore << "), grid off " << far
                       << " s after the scenes' first 2 s (before " << farBefore << " s)");
        CHECK(giveUps == 0);
        CHECK(giveUpsBefore > 0); // else the model does not show the fault
        CHECK(far < farBefore / 3);
    }
}

TEST_CASE("Phase lock takes no phase from a picture whose frame began late", "[phase-lock][stall]")
{
    // The app starts 3 ms behind the grid: its reports move nothing and start no hold, but count as repeats. Then it comes
    // in time (or late by no more than maxLateNs), and the eighth such report moves the grid.
    for (int64_t period : kPeriods)
    {
        Controller controller;
        int64_t t = kSecond;
        auto frame = [&](int64_t lateNs) {
            const int64_t step = controller.OnFrame(t, period, lateNs);
            Report report;
            report.presentationTimeNs = t + 1'000'000;
            report.decodedBeforeWakeNs = 4'000'000;
            report.displayPeriodNs = period;
            report.refreshes = 2;
            controller.Push(report);
            t += period;
            return step;
        };
        for (int i = 0; i < 40; ++i)
        {
            CHECK(frame(3'000'000) == 0);
        }
        CHECK_FALSE(controller.InHold());
        const auto late = controller.TakeStats();
        CHECK(late.offGrid == 39); // the last one is not read yet
        CHECK(late.used == 0);
        CHECK(late.unmatched == 0);
        CHECK(late.repeatedRefreshes == 39);
        for (int i = 0; i < 8; ++i)
        {
            CHECK(frame(i % 2 == 0 ? 0 : Settings{}.maxLateNs) == 0);
        }
        CHECK(controller.InHold());
        CHECK(frame(0) == 100'000);
        CHECK(controller.TakeStats().used == 8);
    }
}

TEST_CASE("Phase lock: a late picture is one that began more than 2 ms late, unless set otherwise", "[phase-lock][stall]")
{
    for (int64_t period : kPeriods)
    for (int64_t limit : {int64_t(2'000'000), int64_t(4'000'000)})
    {
        Settings settings;
        if (limit != 2'000'000)
        {
            settings.maxLateNs = limit;
        }
        for (int64_t late : {limit - 100'000, limit, limit + 1, limit + 100'000})
        {
            Controller controller(settings);
            controller.OnFrame(kSecond, period, late);
            controller.Push(About(kSecond, 4'000'000, period));
            controller.OnFrame(kSecond + period, period, 0);
            const auto stats = controller.TakeStats();
            CHECK(stats.offGrid == (late > limit ? 1 : 0));
            CHECK(stats.used == (late > limit ? 0 : 1));
        }
    }
}

TEST_CASE("Phase lock: late pictures do not keep the lock's phase fresh, but their wake leads count", "[phase-lock][stall]")
{
    for (int64_t period : kPeriods)
    {
        Controller controller;
        int64_t t = kSecond;
        auto frames = [&](int64_t ns, int64_t lateNs, int64_t leadNs) {
            for (const int64_t end = t + ns; t < end; t += period)
            {
                controller.OnFrame(t, period, lateNs);
                // In time: at the lock's aim. Late: 4 ms off it, which would move the grid.
                controller.Push(About(t, controller.AimNs() + (lateNs != 0 ? 4'000'000 : 0), period, 1, leadNs));
            }
        };
        frames(5 * kSecond, 0, 27'000'000);
        REQUIRE(controller.CurrentState() == State::Locked);
        const int64_t offset = controller.OffsetNs();
        frames(400'000'000, 5'000'000, 26'500'000);
        CHECK(controller.CurrentState() == State::Locked);
        CHECK(controller.TakeStats().leadMs == 26.5); // the headset's wake is the headset's, whatever the app does
        frames(200'000'000, 5'000'000, 26'500'000);
        CHECK(controller.CurrentState() == State::Holding); // no phase for staleNs
        frames(3 * kSecond, 5'000'000, 26'500'000);
        CHECK(controller.CurrentState() == State::NoData); // for forgetNs
        CHECK(controller.OffsetNs() == offset);
    }
}

TEST_CASE("Phase lock's hold ends in time although a picture comes late now and then", "[phase-lock][stall]")
{
    // Every half a second one frame begins 3 ms late. The phase is flat, so the start-up hold takes its 2 s and the late
    // frames' few periods, not the 12 s it takes at most.
    for (int64_t period : kPeriods)
    {
        Controller controller;
        int64_t t = kSecond;
        for (int i = 0; t < kSecond + 3 * kSecond; t += period, ++i)
        {
            const bool late = i % 45 == 44;
            controller.OnFrame(t, period, late ? 3'000'000 : 0);
            controller.Push(About(t, controller.AimNs(), period));
            if (t > kSecond + kSecond && t < kSecond + 2 * kSecond)
            {
                REQUIRE(controller.InHold());
            }
        }
        CHECK_FALSE(controller.InHold());
    }
}

TEST_CASE("Phase lock's start-up hold goes on after a stall where it was", "[phase-lock][stall]")
{
    // A stall after 1.5 of the 2 s in which the phase must be flat: the hold ends half a second after it, not 2 s.
    for (int64_t period : kPeriods)
    {
        Controller controller;
        int64_t t = kSecond;
        auto frames = [&](int64_t ns) {
            for (const int64_t end = t + ns; t < end; t += period)
            {
                controller.OnFrame(t, period);
                controller.Push(About(t, controller.AimNs(), period));
            }
        };
        frames(1'500'000'000);
        REQUIRE(controller.InHold());
        t += 10 * period;
        controller.OnFrame(t, period, 10 * period);
        t += period;
        frames(300'000'000);
        CHECK(controller.InHold());
        frames(700'000'000);
        CHECK_FALSE(controller.InHold());
        CHECK(controller.CurrentState() == State::Locked);
        CHECK(controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock's misses are not judged over a stall", "[phase-lock][stall]")
{
    // Two refreshes in three without a new picture cost more than no lock does. For 18 s the lock gives up, as it should; with
    // a stall in the middle it does not: neither the window of misses nor the 10 s they must last reach over it.
    for (int64_t period : kPeriods)
    for (bool stall : {false, true})
    {
        Controller controller(Everyday());
        int64_t t = kSecond;
        auto frames = [&](int64_t ns, uint32_t refreshes) {
            for (const int64_t end = t + ns; t < end; t += period)
            {
                controller.OnFrame(t, period);
                controller.Push(About(t, controller.AimNs(), period, refreshes));
            }
        };
        frames(5 * kSecond, 1);
        REQUIRE(controller.CurrentState() == State::Locked);
        REQUIRE_FALSE(controller.InHold());
        frames(9 * kSecond, 3);
        CHECK(controller.GiveUps() == 0);
        CHECK_FALSE(controller.AdaptationIdle());
        if (stall)
        {
            t += 4 * period;
            controller.OnFrame(t, period, 4 * period);
            CHECK(controller.AdaptationIdle());
            t += period;
        }
        frames(9 * kSecond, 3);
        CHECK(controller.GiveUps() == (stall ? 0 : 1));
    }
}

TEST_CASE("Phase lock is there again when a spell of overload ends", "[phase-lock][stall]")
{
    // The app takes longer than a period for a picture, for 20 s or 3 minutes, and then every picture is in time again, with
    // another load than before. The grid of before had its lock again at once. Held against the lock were: the repeats of the
    // overload (+1 ms), and the headset's drift while no picture was in time and the grid stood still (+3 ms, 3 minutes).
    for (int64_t period : kPeriods)
    for (const auto& [over, lasts] : {std::pair{int64_t(1'000'000), 20 * kSecond}, std::pair{int64_t(1'000'000), 180 * kSecond},
                                      std::pair{int64_t(3'000'000), 180 * kSecond}})
    for (int phase = 0; phase < 12; ++phase)
    {
        const int64_t from = 30 * kSecond, until = from + lasts;
        World world;
        world.period = period;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 12;
        world.workNs = period * 6 / 10;
        world.moreWork = [until, more = period * (phase * 5 % 12 - 6) / 20](int64_t t) { return t < until ? 0 : more; };
        world.slow = [=, over = over](int64_t t, std::mt19937& rng) {
            std::normal_distribution<double> gauss(0.0, 0.7e6);
            return t >= from && t < until ? period + over + static_cast<int64_t>(gauss(rng)) : int64_t(0);
        };
        Lane lane(world);
        lane.Run(until + 60 * kSecond);
        INFO("period " << period << " over by " << over << " ns for " << lasts / kSecond << " s, phase " << phase);
        CHECK(lane.controller.GiveUps() == 0);
        CHECK(std::all_of(lane.frames.begin(), lane.frames.end(), [until = until](const Frame& f) {
            return f.began < until + 3 * kSecond || f.state == State::Locked;
        }));
    }
}

TEST_CASE("Phase lock is there again when an app was behind the grid for minutes", "[phase-lock][stall]")
{
    // An app that comes at ticks of its own, 9 ms after the grid's: no stall, and no picture in time for 5 minutes.
    for (int64_t period : kPeriods)
    for (int phase = 0; phase < 12; ++phase)
    {
        const int64_t from = 30 * kSecond, until = from + 300 * kSecond;
        World world;
        world.period = period;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 12;
        world.workNs = period * 6 / 10;
        world.moreWork = [until, more = period * (phase * 5 % 12 - 6) / 20](int64_t t) { return t < until ? 0 : more; };
        world.slow = [=, tick = int64_t(0)](int64_t t, std::mt19937&) mutable {
            if (t < from || t >= until)
            {
                return int64_t(0);
            }
            tick = tick == 0 ? t + period + 9'000'000 : tick + period;
            return tick - t;
        };
        Lane lane(world);
        lane.Run(until);
        INFO("period " << period << " phase " << phase);
        REQUIRE(lane.controller.CurrentState() == State::NoData);
        REQUIRE(std::none_of(lane.frames.begin(), lane.frames.end(), [](const Frame& f) { return f.skipped; }));
        lane.Run(until + 60 * kSecond);
        CHECK(lane.controller.GiveUps() == 0);
        CHECK(std::all_of(lane.frames.begin(), lane.frames.end(), [until](const Frame& f) {
            return f.began < until + 3 * kSecond || f.state == State::Locked;
        }));
    }
}

TEST_CASE("Phase lock does not run out of budget where scenes take the grid round", "[phase-lock][stall]")
{
    // Every 10 s a scene with another load, 0.25, 0.58 and 0.91 of a period in turn, and a stall of 60 ms before each: the lock
    // goes a third of a period the same way each time, a whole one every three scenes.
    for (int64_t period : kPeriods)
    for (int phase = 0; phase < 6; ++phase)
    {
        World world;
        world.period = period;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 6;
        world.workNs = period / 4;
        world.moreWork = [period](int64_t t) { return t / (10 * kSecond) % 3 * period / 3; };
        world.slow = [scene = int64_t(0)](int64_t t, std::mt19937&) mutable {
            return std::exchange(scene, t / (10 * kSecond)) != t / (10 * kSecond) ? int64_t(60'000'000) : int64_t(0);
        };
        Lane lane(world);
        lane.Run(200 * kSecond);
        INFO("period " << period << " phase " << phase);
        CHECK(std::llabs(lane.controller.OffsetNs()) > 3 * period);
        CHECK(lane.controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock with version 1 reports rides out a reconnect in a stall", "[phase-lock][stall]")
{
    // The headset connects anew while the app stalls for a second, and moves the app's wake later by 8 ms in 8 s; it does not
    // report its wake lead. The hold that follows a stall is what the new grid gave before.
    for (int64_t period : kPeriods)
    for (int phase = 0; phase < 16; ++phase)
    {
        const int64_t at = 40 * kSecond;
        World world;
        world.period = period;
        world.workNs = period * 6 / 10;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 16;
        world.wakeRampNs = 8'000'000;
        world.rampAt = at;
        world.tamper = [](Report& report, int64_t) { report.wakeLeadNs = 0; };
        world.slow = OneStall(at, kSecond);
        Lane lane(world);
        lane.Run(at);
        lane.controller.ForgetReports();
        lane.Run(at + 60 * kSecond);
        INFO("period " << period << " phase " << phase);
        CHECK(lane.controller.GiveUps() == 0);
        CHECK(lane.controller.CurrentState() == State::Locked);
    }
}

TEST_CASE("Phase lock's budget is renewed by a stall, not by a peer that reconnects", "[phase-lock][stall]")
{
    for (int64_t period : kPeriods)
    {
        Controller controller;
        int64_t t = kSecond;
        auto frame = [&](int64_t lateNs) {
            controller.OnFrame(t, period, lateNs);
            controller.Push(About(t, controller.AimNs(), period));
            t += period;
        };
        auto lock = [&] {
            for (const int64_t end = t + 5 * kSecond; t < end;)
            {
                frame(0);
            }
            REQUIRE(controller.CurrentState() == State::Locked);
            REQUIRE_FALSE(controller.InHold());
        };
        lock();
        const int64_t anchor = controller.References().anchorNs;
        REQUIRE(anchor != 0);
        // Ten new connections, each after a few frames without a report and with pictures that begin late, up to 3 periods,
        // before its first report is used: for a moment the lock knows no report at all.
        for (int i = 0; i < 10; ++i)
        {
            for (int n = 0; n < 5; ++n, t += period)
            {
                controller.OnFrame(t, period);
            }
            controller.ForgetReports();
            for (int n = 0; n < 5; ++n)
            {
                frame(3 * period - n);
            }
            CHECK_FALSE(controller.InHold());
            lock();
            CHECK(controller.References().anchorNs == anchor);
        }
        frame(3 * period + 1); // a stall
        lock();
        CHECK(controller.References().anchorNs > anchor);
        CHECK(controller.GiveUps() == 0);
    }
}

TEST_CASE("Phase lock judges anew after 3 s without a frame in time, not earlier", "[phase-lock][stall]")
{
    // Every frame 5 ms late, which is no stall. A second or two of it, as after a scene that loads, renews no budget.
    for (int64_t period : kPeriods)
    for (int64_t lasts : {int64_t(600'000'000), int64_t(1'500'000'000), int64_t(2'900'000'000), int64_t(3'100'000'000)})
    {
        Controller controller;
        int64_t t = kSecond;
        auto frames = [&](int64_t ns, int64_t lateNs) {
            for (const int64_t end = t + ns; t < end; t += period)
            {
                controller.OnFrame(t, period, lateNs);
                controller.Push(About(t, controller.AimNs(), period));
            }
        };
        frames(5 * kSecond, 0);
        REQUIRE(controller.CurrentState() == State::Locked);
        REQUIRE_FALSE(controller.InHold());
        const int64_t anchor = controller.References().anchorNs;
        REQUIRE(anchor != 0);
        frames(lasts, 5'000'000);
        frames(5 * kSecond, 0);
        INFO("period " << period << ", late for " << lasts << " ns");
        CHECK(controller.CurrentState() == State::Locked);
        CHECK((controller.References().anchorNs == anchor) == (lasts < 3 * kSecond));
    }
}

TEST_CASE("Phase lock with an adaptive target repeats no more in a tour than with new grids", "[phase-lock][stall]")
{
    for (int64_t period : kPeriods)
    {
        double repeated = 0, before = 0;
        for (uint32_t seed = 1; seed <= 10; ++seed)
        {
            repeated += RunTour(period, seed, true, true, true, true).repeatedOutsidePct / 10;
            before += RunTour(period, seed, true, false, true, true).repeatedOutsidePct / 10;
        }
        INFO("period " << period << ": repeated after the scenes' first 2 s " << repeated << " %, before " << before << " %");
        CHECK(repeated <= before + 0.3);
    }
}

TEST_CASE("Phase lock's give-up stays as it is over a stall", "[phase-lock][stall]")
{
    // Reports that do not follow the grid (a stuck stamp) make the lock give up; then stalls come. The grid stays where it
    // was held, the retry comes when it was due, and it locks then.
    for (int64_t period : kPeriods)
    for (int phase = 0; phase < 8; ++phase)
    {
        auto stuck = std::make_shared<bool>(false);
        World world;
        world.period = period;
        world.workNs = period / 2;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 8;
        world.tamper = [stuck](Report& report, int64_t) {
            report.decodedBeforeWakeNs = *stuck ? 7'000'000 : report.decodedBeforeWakeNs;
        };
        auto stallNs = std::make_shared<int64_t>(0);
        world.slow = [stallNs](int64_t, std::mt19937&) { return std::exchange(*stallNs, 0); };
        Lane lane(world);
        int64_t t = 25 * kSecond;
        lane.Run(t);
        REQUIRE(lane.controller.CurrentState() == State::Locked);
        *stuck = true;
        for (; lane.controller.CurrentState() != State::GaveUp && t < 60 * kSecond; t += kSecond / 10)
        {
            lane.Run(t);
        }
        *stuck = false;
        INFO("period " << period << " phase " << phase);
        REQUIRE(lane.controller.CurrentState() == State::GaveUp);
        REQUIRE(lane.controller.GiveUps() == 1);
        const int64_t retryAt = lane.controller.TakeStats().retryAtNs;
        const Frame held = lane.frames.back();
        for (int64_t stall : {4 * period + period * phase / 8, 10 * period, 100 * period, 5 * kSecond})
        {
            *stallNs = stall;
            t += stall + kSecond;
            lane.Run(t);
            const Frame& f = lane.frames.back();
            CHECK(f.state == State::GaveUp);
            CHECK(f.offset == held.offset);
            CHECK((f.deadline - held.deadline) % period == 0); // the grid is held: to the nanosecond
            CHECK(lane.controller.TakeStats().retryAtNs == retryAt);
        }
        lane.Run(retryAt + 5 * kSecond);
        CHECK(lane.controller.CurrentState() == State::Locked);
        CHECK(std::llabs(lane.frames.back().errorNs) <= Settings{}.unlockedNs);
        CHECK(lane.controller.GiveUps() == 1);
    }
}

TEST_CASE("Phase lock waits longer before each retry, also when the app stalls", "[phase-lock][stall]")
{
    // A headset whose stamps are stuck and an app that stalls for 60 ms every 5 s: 30 s, then 60, 120 and 240 s. Were the
    // wait back to 30 s after a stall, such a headset could move the grid again every half a minute.
    for (int64_t period : kPeriods)
    for (int phase = 0; phase < 4; ++phase)
    {
        World world;
        world.period = period;
        world.workNs = period / 2;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 4;
        world.tamper = [](Report& report, int64_t t) {
            report.decodedBeforeWakeNs = t > 25 * kSecond ? 7'000'000 : report.decodedBeforeWakeNs;
        };
        world.slow = [next = 5 * kSecond](int64_t t, std::mt19937&) mutable {
            if (t < next)
            {
                return int64_t(0);
            }
            next += 5 * kSecond;
            return int64_t(60'000'000);
        };
        Lane lane(world);
        std::vector<int64_t> waits;
        for (int64_t t = 0; waits.size() < 4 && t < 900 * kSecond; t += kSecond / 10)
        {
            lane.Run(t);
            if (lane.controller.GiveUps() > waits.size())
            {
                waits.push_back(lane.controller.TakeStats().retryAtNs - t);
            }
        }
        INFO("period " << period << " phase " << phase);
        REQUIRE(waits.size() == 4);
        for (int i = 0; i < 4; ++i)
        {
            const int64_t wait = (30 * kSecond) << i;
            CHECK(std::llabs(waits[i] - wait) <= kSecond / 5); // read every 0.1 s, and a frame may take 60 ms
        }
    }
}

TEST_CASE("Phase lock's holds go on after a stall", "[phase-lock][stall]")
{
    // The headset moves the app's wake later by 7 ms in 8 s, at the start (start-up hold) or later (lead hold), and the app
    // stalls for 2.5 s in the middle of it: longer than a hold needs the phase flat. The phase was not flat, only not seen.
    for (int64_t period : kPeriods)
    for (int64_t rampAt : {int64_t(0), 40 * kSecond})
    for (int phase = 0; phase < 8; ++phase)
    {
        const int64_t at = rampAt + 1'500'000'000;
        const int64_t stall = 2'500'000'000 + period * phase / 8;
        World world;
        world.period = period;
        world.workNs = period / 2;
        world.seed = static_cast<uint32_t>(phase + 1);
        world.firstWake = period * phase / 8;
        world.wakeRampNs = 7'000'000;
        world.rampAt = rampAt;
        world.slow = OneStall(at, stall);
        Lane lane(world);
        lane.Run(at);
        INFO("period " << period << " ramp at " << rampAt << " phase " << phase);
        REQUIRE(lane.controller.InHold());
        lane.Run(at + stall + kSecond);
        CHECK(lane.controller.InHold());
        lane.Run(rampAt + 40 * kSecond);
        CHECK_FALSE(lane.controller.InHold());
        CHECK(lane.controller.GiveUps() == 0);
        CHECK(lane.controller.CurrentState() == State::Locked);
        CHECK(std::llabs(lane.frames.back().errorNs) <= Settings{}.unlockedNs);
        CHECK(std::none_of(lane.frames.begin() + 1, lane.frames.end(), [](const Frame& f) { return f.seeded; }));
    }
}

TEST_CASE("Frame grid: figures of the tour, old against new", "[.][stall-report]")
{
    struct Way
    {
        const char* name;
        bool keep;
        bool tellLate;
    };
    for (bool adaptive : {false, true})
    for (int64_t period : kPeriods)
    {
        for (const Way way : {Way{"old", false, false}, Way{"skip only", true, false}, Way{"new", true, true}})
        {
            Figures sum;
            int tours = 0, withGiveUp = 0;
            for (uint32_t seed = 1; seed <= 20; ++seed)
            {
                const Figures f = RunTour(period, seed, true, way.keep, way.tellLate, adaptive);
                ++tours;
                withGiveUp += f.giveUps > 0 ? 1 : 0;
                sum.lockedShare += f.lockedShare;
                sum.farSeconds += f.farSeconds;
                sum.farOutsideSeconds += f.farOutsideSeconds;
                sum.worstOutsideNs = std::max(sum.worstOutsideNs, f.worstOutsideNs);
                sum.giveUps += f.giveUps;
                sum.gaveUpSeconds += f.gaveUpSeconds;
                sum.repeatedPct += f.repeatedPct;
                sum.repeatedOutsidePct += f.repeatedOutsidePct;
                sum.missedPerScene += f.missedPerScene;
                sum.seeds += f.seeds;
                sum.skips += f.skips;
            }
            const double n = tours;
            printf("%3.0f Hz %s target, %-9s per tour of 480 s, 24 scenes: locked %5.1f %%  grid > 1 ms off %6.1f s (after the first 2 s "
                   "of a scene %6.1f s, worst %5.2f ms)  give-ups %4.2f (%d of %d tours, %5.1f s)  repeated %5.2f %% (after "
                   "2 s: %5.2f %%)  new grids %5.1f  skips %5.1f  deadlines without a frame %4.1f a scene\n",
                   1e9 / static_cast<double>(period), adaptive ? "adaptive" : "fixed", way.name,
                   100 * sum.lockedShare / n, sum.farSeconds / n,
                   sum.farOutsideSeconds / n, static_cast<double>(sum.worstOutsideNs) / 1e6, sum.giveUps / n, withGiveUp,
                   tours, sum.gaveUpSeconds / n, sum.repeatedPct / n, sum.repeatedOutsidePct / n, sum.seeds / n,
                   sum.skips / n, sum.missedPerScene / n);
        }
    }
}
