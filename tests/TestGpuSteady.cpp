// SPDX-License-Identifier: MPL-2.0

// keep_gpu_steady with stand-ins for the chip, the heat and the power: nothing here touches the Mac's graphics chip.

#include <catch2/catch_test_macros.hpp>
#include "GpuSteady.h"

#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <memory>
#include <poll.h>
#include <spawn.h>
#include <sstream>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace std::chrono_literals;
namespace gs = oxrsys::gpu_steady;

extern char** environ;

namespace
{

// The policy with a clock of its own, a step every 10 ms.
struct Simulation
{
    explicit Simulation(const gs::Limits& limits = {}) : policy(limits) {}

    gs::Policy policy;
    gs::Clock::time_point now = gs::Clock::time_point{} + 1h;
    gs::Conditions conditions;
    uint64_t pictures = 0;
    double begun = 0.0; // the part of the next picture
    bool rested = false; // at any step of the last Run

    gs::Rest Run(std::chrono::milliseconds time, double picturesPerSecond)
    {
        gs::Rest rest = gs::Rest::NoPictures;
        rested = false;
        for (auto done = 0ms; done < time; done += 10ms)
        {
            now += 10ms;
            begun += picturesPerSecond * 0.01;
            while (begun >= 1.0)
            {
                begun -= 1.0;
                ++pictures;
            }
            rest = policy.Step(now, pictures, 90, conditions);
            rested = rested || rest != gs::Rest::None;
        }
        return rest;
    }
};

// What the stand-in chip was asked for. Outlives the worker.
struct Board
{
    std::atomic<int> prepared{0};
    std::atomic<uint64_t> commands{0};
    std::atomic<int> drained{0};
    std::atomic<int> unfinished{0}; // so many of the next waits end with commands still in the chip
    std::atomic<bool> destroyed{false};
    std::atomic<bool> preparable{true};
    std::atomic<bool> fails{false};
    std::atomic<bool> late{false};
};

class StandInChip final : public gs::Chip
{
public:
    explicit StandInChip(Board& board) : board_(board) {}
    ~StandInChip() override { board_.destroyed = true; }
    bool Prepare(std::string& error) override
    {
        ++board_.prepared;
        error = "stand-in";
        return board_.preparable;
    }
    Result Submit(std::chrono::milliseconds) override
    {
        std::this_thread::sleep_for(200us);
        if (board_.fails)
        {
            return Result::Failed;
        }
        if (board_.late)
        {
            return Result::Late;
        }
        ++board_.commands;
        return Result::Submitted;
    }
    bool Drain(std::chrono::milliseconds) override
    {
        ++board_.drained;
        if (board_.unfinished > 0)
        {
            --board_.unfinished;
            return false;
        }
        return true;
    }
    Totals TakeTotals() override { return {}; }

private:
    Board& board_;
};

// A thread that reports pictures like the one that sends them, about 200 a second. 0 Hz: the worker does not judge the
// rate, so that a busy Mac cannot change a test.
class Pictures
{
public:
    explicit Pictures(gs::Worker& worker, uint32_t refreshHz = 0)
        : thread_([this, &worker, refreshHz] {
              while (!stop_)
              {
                  worker.OnPicture(refreshHz);
                  std::this_thread::sleep_for(5ms);
              }
          })
    {
    }
    ~Pictures()
    {
        stop_ = true;
        thread_.join();
    }

private:
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

template <typename Condition>
bool Within(std::chrono::milliseconds time, Condition condition)
{
    const auto end = std::chrono::steady_clock::now() + time;
    while (!condition())
    {
        if (std::chrono::steady_clock::now() >= end)
        {
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

gs::Limits QuickLimits()
{
    gs::Limits limits;
    limits.silence = 300ms;
    limits.conditionsEvery = 5ms;
    limits.coolFor = 100ms;
    limits.firstPause = 100ms;
    limits.rateWindow = 20ms;
    limits.restPoll = 5ms;
    limits.logEvery = 50ms;
    return limits;
}

gs::Conditions AllWell()
{
    return {};
}

} // namespace

TEST_CASE("GpuSteady: runs from the first picture until none came for half a second", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(5s, 0) == gs::Rest::NoPictures); // a session without a headset
    CHECK(s.Run(20ms, 90) == gs::Rest::None);    // the first picture
    CHECK(s.Run(60s, 90) == gs::Rest::None);
    CHECK_FALSE(s.rested);
    CHECK(s.Run(480ms, 0) == gs::Rest::None); // a hiccup
    CHECK(s.Run(40ms, 0) == gs::Rest::NoPictures);
    CHECK(s.Run(60s, 0) == gs::Rest::NoPictures);
    CHECK(s.Run(20ms, 90) == gs::Rest::None); // the headset is back
}

TEST_CASE("GpuSteady: serious heat stops it, and only a minute of cooler air brings it back", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(5s, 90) == gs::Rest::None);
    s.conditions.heat = gs::Conditions::Heat::Fair; // warm is normal
    CHECK(s.Run(5s, 90) == gs::Rest::None);
    s.conditions.heat = gs::Conditions::Heat::Serious;
    CHECK(s.Run(10ms, 90) == gs::Rest::Heat); // at once
    CHECK(s.Run(300s, 90) == gs::Rest::Heat);
    s.conditions.heat = gs::Conditions::Heat::Fair;
    CHECK(s.Run(50s, 90) == gs::Rest::Heat);
    s.conditions.heat = gs::Conditions::Heat::Serious;
    CHECK(s.Run(10ms, 90) == gs::Rest::Heat); // the minute starts again
    s.conditions.heat = gs::Conditions::Heat::Nominal;
    CHECK(s.Run(59s, 90) == gs::Rest::Heat);
    CHECK(s.Run(2s, 90) == gs::Rest::None);
}

TEST_CASE("GpuSteady: heat that comes back ends it for the session, critical heat at once", "[gpusteady]")
{
    using Heat = gs::Conditions::Heat;
    Simulation s;
    CHECK(s.Run(10s, 90) == gs::Rest::None);
    SECTION("the second serious heat while it ran")
    {
        s.conditions.heat = Heat::Serious;
        CHECK(s.Run(60s, 90) == gs::Rest::Heat);
        s.conditions.heat = Heat::Nominal;
        CHECK(s.Run(61s, 90) == gs::Rest::None);
        s.conditions.heat = Heat::Serious;
        CHECK(s.Run(10ms, 90) == gs::Rest::HeatAgain);
        s.conditions.heat = Heat::Nominal;
        CHECK(s.Run(3600s, 90) == gs::Rest::HeatAgain);
        CHECK(s.Run(10s, 0) == gs::Rest::HeatAgain);
        CHECK(s.Run(10s, 90) == gs::Rest::HeatAgain); // the headset was away: still the same session
    }
    SECTION("heat while it rests is not its doing")
    {
        s.conditions.onBattery = true;
        CHECK(s.Run(1s, 90) == gs::Rest::Battery);
        for (int i = 0; i < 3; ++i)
        {
            s.conditions.heat = Heat::Serious;
            CHECK(s.Run(10s, 90) == gs::Rest::Heat);
            s.conditions.heat = Heat::Nominal;
            CHECK(s.Run(61s, 90) == gs::Rest::Battery);
        }
        s.conditions.onBattery = false;
        CHECK(s.Run(10ms, 90) == gs::Rest::None);
        s.conditions.heat = Heat::Serious;
        CHECK(s.Run(10ms, 90) == gs::Rest::Heat); // the first that counts
        s.conditions.heat = Heat::Nominal;
        CHECK(s.Run(61s, 90) == gs::Rest::None);
    }
    SECTION("critical once")
    {
        s.conditions.heat = Heat::Critical;
        CHECK(s.Run(10ms, 90) == gs::Rest::HeatAgain);
        s.conditions.heat = Heat::Nominal;
        CHECK(s.Run(3600s, 90) == gs::Rest::HeatAgain);
    }
}

TEST_CASE("GpuSteady: rests on battery and in Low Power Mode", "[gpusteady]")
{
    Simulation s;
    s.conditions.onBattery = true;
    CHECK(s.Run(5s, 90) == gs::Rest::Battery); // never started
    s.conditions.onBattery = false;
    CHECK(s.Run(10ms, 90) == gs::Rest::None); // the charger is in
    s.conditions.lowPowerMode = true;
    CHECK(s.Run(10ms, 90) == gs::Rest::LowPowerMode);
    s.conditions.lowPowerMode = false;
    CHECK(s.Run(10ms, 90) == gs::Rest::None);
    s.conditions.onBattery = true;
    CHECK(s.Run(10ms, 90) == gs::Rest::Battery);
}

TEST_CASE("GpuSteady: leaves the chip to an application that misses its rate", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(10s, 90) == gs::Rest::None);

    // Two seconds under 90 % of the refreshes: off, and off for as long as the rate is low.
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFull);
    CHECK(s.Run(60s, 70) == gs::Rest::ChipFull);
    // Without it the application has its rate again: back after a whole good second.
    CHECK(s.Run(2100ms, 90) == gs::Rest::None);

    // Low again: the pause is twice as long.
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFull);
    CHECK(s.Run(15s, 90) == gs::Rest::ChipFull);
    CHECK(s.Run(6s, 90) == gs::Rest::None);

    // The third time, however long it ran well in between: off for the rest of the session.
    CHECK(s.Run(600s, 90) == gs::Rest::None);
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFullAgain);
    CHECK(s.Run(3600s, 90) == gs::Rest::ChipFullAgain);
    CHECK(s.Run(10s, 0) == gs::Rest::ChipFullAgain);
    CHECK(s.Run(10s, 90) == gs::Rest::ChipFullAgain); // the headset was away: still the same session
}

TEST_CASE("GpuSteady: a full chip is not forgotten when the headset was away", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(10s, 90) == gs::Rest::None);
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFull);
    CHECK(s.Run(30s, 90) == gs::Rest::None);
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFull);
    CHECK(s.Run(30s, 90) == gs::Rest::None);
    CHECK(s.Run(10s, 0) == gs::Rest::NoPictures);
    CHECK(s.Run(20s, 90) == gs::Rest::None);
    CHECK(s.Run(3s, 70) == gs::Rest::ChipFullAgain);
}

TEST_CASE("GpuSteady: 78 pictures of 90 mean a full chip, 84 do not", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(10s, 90) == gs::Rest::None);
    CHECK(s.Run(10s, 84) == gs::Rest::None);
    CHECK_FALSE(s.rested);
    CHECK(s.Run(4s, 78) == gs::Rest::ChipFull);
}

TEST_CASE("GpuSteady: has a limit of running time", "[gpusteady]")
{
    CHECK(gs::Limits{}.runAtMost == 120min);
    Simulation s;
    CHECK(s.Run(119min, 90) == gs::Rest::None);
    CHECK(s.Run(2min, 90) == gs::Rest::TimeOver);
    CHECK(s.Run(10s, 0) == gs::Rest::TimeOver);
    CHECK(s.Run(10min, 90) == gs::Rest::TimeOver);

    // Only the time in which it runs counts: not a sleeping headset, a rest on battery or the sleep of the Mac.
    gs::Limits limits;
    limits.runAtMost = 10min;
    Simulation rests(limits);
    CHECK(rests.Run(6min, 90) == gs::Rest::None);
    CHECK(rests.Run(60min, 0) == gs::Rest::NoPictures);
    rests.conditions.onBattery = true;
    CHECK(rests.Run(60min, 90) == gs::Rest::Battery);
    rests.conditions.onBattery = false;
    CHECK(rests.Run(1min, 90) == gs::Rest::None);
    rests.now += 8h;
    CHECK(rests.Run(2min, 90) == gs::Rest::None);
    CHECK(rests.Run(2min, 90) == gs::Rest::TimeOver);
}

TEST_CASE("GpuSteady: a charger that is too weak ends it for the session", "[gpusteady]")
{
    Simulation s;
    s.conditions.hasBattery = true;
    s.conditions.chargePercent = 100;
    CHECK(s.Run(10min, 90) == gs::Rest::None); // full, so it does not charge
    s.conditions.chargePercent = 98;           // macOS lets a full battery sink a little
    CHECK(s.Run(10min, 90) == gs::Rest::None);

    SECTION("the battery loses charge although the charger is there")
    {
        s.conditions.chargePercent = 97;
        CHECK(s.Run(10ms, 90) == gs::Rest::WeakCharger);
        s.conditions.chargePercent = 100;
        s.conditions.charging = true;
        CHECK(s.Run(10min, 90) == gs::Rest::WeakCharger);
    }
    SECTION("what was lost on battery does not count")
    {
        s.conditions.onBattery = true;
        s.conditions.chargePercent = 60;
        CHECK(s.Run(1min, 90) == gs::Rest::Battery);
        s.conditions.onBattery = false;
        CHECK(s.Run(1min, 90) == gs::Rest::None);
        s.conditions.chargePercent = 63; // it charges
        CHECK(s.Run(1min, 90) == gs::Rest::None);
        s.conditions.chargePercent = 60;
        CHECK(s.Run(10ms, 90) == gs::Rest::WeakCharger);
    }
    SECTION("low and not charging for a minute")
    {
        s.conditions.onBattery = true;
        s.conditions.chargePercent = 29;
        CHECK(s.Run(1min, 90) == gs::Rest::Battery);
        s.conditions.onBattery = false;
        CHECK(s.Run(50s, 90) == gs::Rest::None); // just connected
        s.conditions.charging = true;
        CHECK(s.Run(10min, 90) == gs::Rest::None);
        s.conditions.charging = false;
        CHECK(s.Run(50s, 90) == gs::Rest::None);
        CHECK(s.Run(20s, 90) == gs::Rest::WeakCharger);
    }
    SECTION("a Mac without a battery")
    {
        s.conditions.hasBattery = false;
        s.conditions.chargePercent = 0;
        CHECK(s.Run(10min, 90) == gs::Rest::None);
    }
}

TEST_CASE("GpuSteady: what macOS says about heat and power means what it should", "[gpusteady]")
{
    using Heat = gs::Conditions::Heat;
    CHECK(gs::HeatFromThermalState(0) == Heat::Nominal);
    CHECK(gs::HeatFromThermalState(1) == Heat::Fair);
    CHECK(gs::HeatFromThermalState(2) == Heat::Serious);
    CHECK(gs::HeatFromThermalState(3) == Heat::Critical);
    CHECK(gs::HeatFromThermalState(4) == Heat::Critical); // one that a later macOS may have

    struct Row
    {
        gs::PowerReading reading;
        bool onBattery, hasBattery;
        int chargePercent;
        bool charging;
    };
    const Row rows[] = {
        {{"AC Power", true, 100, 100, false}, false, true, 100, false},
        {{"AC Power", true, 45, 90, true}, false, true, 50, true},
        {{"Battery Power", true, 80, 100, false}, true, true, 80, false},
        {{"UPS Power", false, 0, 0, false}, true, false, 100, false},
        {{"AC Power", false, 0, 0, false}, false, false, 100, false}, // a Mac without a battery
        {{"", false, 0, 0, false}, false, false, 100, false},         // macOS did not say
        {{"AC Power", true, 50, 0, true}, false, false, 100, false},  // nonsense
    };
    for (const Row& row : rows)
    {
        INFO("providing '" << row.reading.providing << "', " << row.reading.current << " of " << row.reading.max);
        gs::Conditions conditions;
        gs::SetPower(conditions, row.reading);
        CHECK(conditions.onBattery == row.onBattery);
        CHECK(conditions.hasBattery == row.hasBattery);
        CHECK(conditions.chargePercent == row.chargePercent);
        CHECK(conditions.charging == row.charging);
    }
}

TEST_CASE("GpuSteady: the filler is as small as it was measured", "[gpusteady]")
{
    // 0.31 ms a command and one core of the chip on an M3 Pro. A larger one needs a new measurement of the application's
    // pictures, the delay and the power, and then a new number here.
    STATIC_REQUIRE(gs::kLoad.threadsPerGroup == 32);
    STATIC_REQUIRE(gs::kLoad.groups == 1);
    STATIC_REQUIRE(gs::kLoad.loops == 20'000);
    STATIC_REQUIRE(gs::kLoad.inFlight == 2);
}

TEST_CASE("GpuSteady: a slow start and one slow second do not stop it", "[gpusteady]")
{
    Simulation slowStart;
    CHECK(slowStart.Run(20ms, 100) == gs::Rest::None);
    CHECK(slowStart.Run(2900ms, 50) == gs::Rest::None);
    CHECK(slowStart.Run(10s, 90) == gs::Rest::None);
    CHECK_FALSE(slowStart.rested);

    Simulation slowSecond;
    CHECK(slowSecond.Run(5020ms, 90) == gs::Rest::None); // to the end of a window
    CHECK(slowSecond.Run(1s, 40) == gs::Rest::None);
    CHECK(slowSecond.Run(10s, 90) == gs::Rest::None);
    CHECK_FALSE(slowSecond.rested);
}

TEST_CASE("GpuSteady: an application that hangs or loads for three seconds and goes on", "[gpusteady]")
{
    // Nothing comes: it rests after half a second and is back with the first picture, without a pause. For the second
    // after it the grace of a new stream holds, whatever the rate.
    for (const auto before : {10s + 0ms, 10s + 250ms, 10s + 500ms, 10s + 750ms}) // anywhere in a window
    {
        CAPTURE(before.count());
        Simulation hangs;
        CHECK(hangs.Run(before, 90) == gs::Rest::None);
        CHECK(hangs.Run(480ms, 0) == gs::Rest::None);
        CHECK(hangs.Run(2520ms, 0) == gs::Rest::NoPictures);
        CHECK(hangs.Run(20ms, 90) == gs::Rest::None);
        CHECK(hangs.Run(1s, 60) == gs::Rest::None);
        CHECK(hangs.Run(60s, 90) == gs::Rest::None);
        CHECK_FALSE(hangs.rested);
    }

    // A picture every quarter of a second while it loads: that is no silence but a rate missed. It rests as for a full
    // chip, and is back 10 s later if the rate is good by then.
    Simulation trickles;
    CHECK(trickles.Run(10s, 90) == gs::Rest::None);
    CHECK(trickles.Run(1s, 4) == gs::Rest::None);
    CHECK(trickles.Run(2s, 4) == gs::Rest::ChipFull);
    CHECK(trickles.Run(8s, 90) == gs::Rest::ChipFull);
    CHECK(trickles.Run(3s, 90) == gs::Rest::None);
}

TEST_CASE("GpuSteady: a late command is a full chip, a failed one ends it for the stream", "[gpusteady]")
{
    Simulation s;
    CHECK(s.Run(10s, 90) == gs::Rest::None);
    s.policy.OnCommandLate(s.now);
    CHECK(s.Run(9s, 90) == gs::Rest::ChipFull);
    CHECK(s.Run(2s, 90) == gs::Rest::None);
    s.policy.OnCommandFailed();
    CHECK(s.Run(10ms, 90) == gs::Rest::CommandFailed);
    CHECK(s.Run(600s, 90) == gs::Rest::CommandFailed);
    CHECK(s.Run(10s, 0) == gs::Rest::CommandFailed);
    CHECK(s.Run(10s, 90) == gs::Rest::CommandFailed);
}

TEST_CASE("GpuSteady: without a start there is no thread, and a picture changes nothing", "[gpusteady]")
{
    gs::Worker worker;
    worker.OnPicture(90);
    CHECK_FALSE(worker.Running());
    CHECK_FALSE(worker.Filling());
    worker.Stop();
    CHECK_FALSE(worker.Start(nullptr, AllWell));
    CHECK_FALSE(worker.Running());
}

TEST_CASE("GpuSteady: the worker leaves the chip alone until the first picture, follows the stream and stops", "[gpusteady]")
{
    Board board;
    std::atomic<int> reads{0};
    gs::Worker worker;
    const auto counted = [&] {
        ++reads;
        return gs::Conditions{};
    };
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), counted, QuickLimits()));
    CHECK(worker.Running());
    std::this_thread::sleep_for(50ms);
    CHECK(board.prepared.load() == 0);
    CHECK(board.commands.load() == 0);
    CHECK(reads.load() == 0);
    {
        Board second;
        CHECK_FALSE(worker.Start(std::make_unique<StandInChip>(second), AllWell, QuickLimits())); // it runs already
        CHECK(second.destroyed.load());
    }

    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return worker.Filling() && board.commands > 20; }));
        CHECK(board.prepared.load() == 1);
        CHECK(worker.Starts() >= 1);
    }
    // The pictures stop: the headset sleeps, or the application hangs. The worker's thread lives on, without commands.
    REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
    CHECK(board.drained.load() >= 1);
    const uint64_t commands = board.commands;
    std::this_thread::sleep_for(50ms);
    CHECK(board.commands.load() == commands);
    CHECK(worker.Running());

    Pictures pictures(worker);
    REQUIRE(Within(2s, [&] { return board.commands > commands + 20; }));
    CHECK(board.prepared.load() == 1); // the program is compiled once
    CHECK(worker.Starts() >= 2);

    // The stream stops while pictures still come.
    const int drained = board.drained;
    const auto stopStart = std::chrono::steady_clock::now();
    worker.Stop();
    CHECK(std::chrono::steady_clock::now() - stopStart < 500ms);
    CHECK(board.drained.load() > drained);
    CHECK(board.destroyed.load());
    CHECK_FALSE(worker.Running());
    CHECK_FALSE(worker.Filling());
    const uint64_t atStop = board.commands;
    std::this_thread::sleep_for(50ms);
    CHECK(board.commands.load() == atStop);
    worker.Stop(); // again: nothing to do

    // The next stream.
    Board next;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(next), AllWell, QuickLimits()));
    CHECK(Within(2s, [&] { return next.commands > 20; }));
    worker.Stop(); // before next goes
    CHECK(next.destroyed.load());
}

TEST_CASE("GpuSteady: the worker obeys heat and power while it runs", "[gpusteady]")
{
    Board board;
    std::atomic<bool> hot{false}, battery{false};
    gs::Worker worker;
    REQUIRE(worker.Start(
        std::make_unique<StandInChip>(board),
        [&] {
            gs::Conditions conditions;
            conditions.heat = hot ? gs::Conditions::Heat::Serious : gs::Conditions::Heat::Nominal;
            conditions.onBattery = battery;
            return conditions;
        },
        QuickLimits()));
    Pictures pictures(worker);
    REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    for (std::atomic<bool>* trouble : {&hot, &battery})
    {
        *trouble = true;
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        CHECK(worker.Resting() == (trouble == &hot ? gs::Rest::Heat : gs::Rest::Battery));
        const uint64_t commands = board.commands;
        std::this_thread::sleep_for(50ms);
        CHECK(board.commands.load() == commands);
        *trouble = false;
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    }
}

TEST_CASE("GpuSteady: the setting stops it while it runs, and lets it go on", "[gpusteady]")
{
    Board board, next;
    gs::Worker worker;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
        worker.SetWanted(false);
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        CHECK(worker.Resting() == gs::Rest::SwitchedOff);
        const uint64_t commands = board.commands;
        std::this_thread::sleep_for(50ms);
        CHECK(board.commands.load() == commands);
        CHECK(worker.Running());
        worker.SetWanted(true);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
        CHECK(worker.Resting() == gs::Rest::None);
        worker.SetWanted(false);
        worker.Stop();
        CHECK(worker.Resting() == gs::Rest::StreamEnded);
    }
    // The next stream does not remember it.
    REQUIRE(worker.Start(std::make_unique<StandInChip>(next), AllWell, QuickLimits()));
    Pictures pictures(worker);
    CHECK(Within(2s, [&] { return worker.Filling(); }));
    worker.Stop();
}

TEST_CASE("GpuSteady: the worker judges the rate against the refreshes that it was told", "[gpusteady]")
{
    // About 200 pictures a second against 1000 refreshes. With another number than the one reported, 0 above all, the
    // rule would be dead and nothing else would show it.
    Board board;
    gs::Worker worker;
    gs::Limits limits = QuickLimits();
    limits.grace = 50ms;
    limits.silence = 2s; // a busy Mac may hold the pictures up for more than 300 ms, and silence is not the subject
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, limits));
    Pictures pictures(worker, 1000);
    REQUIRE(Within(2s, [&] { return worker.Starts() > 0; }));
    REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
    CHECK(worker.Resting() == gs::Rest::ChipFull);
    std::this_thread::sleep_for(300ms); // longer than the pause: the rate is still low
    CHECK(worker.Resting() == gs::Rest::ChipFull);
    CHECK(worker.Starts() == 1);
    worker.Stop();
}

TEST_CASE("GpuSteady: after the limit of time only the next stream starts it again", "[gpusteady]")
{
    Board board, next;
    gs::Worker worker;
    gs::Limits limits = QuickLimits();
    limits.runAtMost = 100ms;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, limits));
    Pictures pictures(worker);
    REQUIRE(Within(2s, [&] { return worker.Starts() > 0; }));
    REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
    CHECK(worker.Resting() == gs::Rest::TimeOver);
    worker.SetWanted(false);
    worker.SetWanted(true);
    std::this_thread::sleep_for(100ms);
    CHECK_FALSE(worker.Filling());
    CHECK(worker.Starts() == 1);
    worker.Stop();
    REQUIRE(worker.Start(std::make_unique<StandInChip>(next), AllWell, limits));
    CHECK(Within(2s, [&] { return worker.Starts() > 0; }));
    worker.Stop();
}

TEST_CASE("GpuSteady: a chip that cannot, a failed command and a late one end without harm", "[gpusteady]")
{
    Board board;
    gs::Worker worker;
    SECTION("the program does not compile")
    {
        board.preparable = false;
        REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return board.prepared == 1; }));
        std::this_thread::sleep_for(50ms);
        CHECK(board.prepared.load() == 1); // no second try
        CHECK(board.commands.load() == 0);
        CHECK_FALSE(worker.Filling());
        worker.Stop();
    }
    SECTION("a command fails")
    {
        REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return board.commands > 20; }));
        board.fails = true;
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        board.fails = false;
        const uint64_t commands = board.commands;
        std::this_thread::sleep_for(300ms); // longer than any pause here
        CHECK(board.commands.load() == commands);
        worker.Stop();
    }
    SECTION("a command is late")
    {
        REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return board.commands > 20; }));
        board.late = true;
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        board.late = false;
        CHECK(Within(2s, [&] { return worker.Filling(); })); // after the pause
        worker.Stop();
    }
    CHECK(board.destroyed.load());
}

TEST_CASE("GpuSteady: the end waits for every command, and gives the chip up only when one never comes back",
          "[gpusteady]")
{
    Board board;
    gs::Worker worker;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
    SECTION("a rest left a command behind, the end gets it back")
    {
        board.unfinished = 1;
        {
            Pictures pictures(worker);
            REQUIRE(Within(2s, [&] { return worker.Filling(); }));
        }
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        const int drained = board.drained;
        CHECK(drained >= 1);
        CHECK(worker.Stop());
        CHECK(board.drained.load() > drained); // asked again, although it rested
        CHECK(board.destroyed.load());
    }
    SECTION("a command never comes back")
    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
        board.unfinished = 1000;
        const auto stopStart = std::chrono::steady_clock::now();
        CHECK_FALSE(worker.Stop());
        CHECK(std::chrono::steady_clock::now() - stopStart < 500ms); // the stand-in answers at once
        CHECK_FALSE(worker.Running());
        CHECK_FALSE(worker.Filling());
        CHECK_FALSE(board.destroyed.load()); // left alone: the command may still need it
        CHECK(worker.Stop());                // nothing left to stop

        // The next stream has a chip of its own.
        Board next;
        REQUIRE(worker.Start(std::make_unique<StandInChip>(next), AllWell, QuickLimits()));
        CHECK(Within(2s, [&] { return next.commands > 20; }));
        CHECK(worker.Stop());
        CHECK(next.destroyed.load());
    }
    SECTION("there never was a command")
    {
        board.unfinished = 1000;
        CHECK(worker.Stop());
        CHECK(board.drained.load() == 0);
        CHECK(board.destroyed.load());
    }
}

TEST_CASE("GpuSteady: a worker that goes out of scope while it fills ends its thread", "[gpusteady]")
{
    Board board;
    {
        gs::Worker worker;
        REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    }
    CHECK(board.destroyed.load());
}

// ─── The application crashes ─────────────────────────────────────────────────

namespace
{

// Writes an x for every command, so that another process sees whether the filler still works.
class WritingChip final : public gs::Chip
{
public:
    bool Prepare(std::string&) override { return true; }
    Result Submit(std::chrono::milliseconds) override
    {
        std::this_thread::sleep_for(200us);
        return write(STDOUT_FILENO, "x", 1) == 1 ? Result::Submitted : Result::Failed;
    }
    bool Drain(std::chrono::milliseconds) override { return true; }
    Totals TakeTotals() override { return {}; }
};

} // namespace

// Hidden: only as the second process of the test below. Ends by itself after 20 s, or when nobody reads.
TEST_CASE("GpuSteady: the application of the crash test", "[.gpusteady-child]")
{
    gs::Worker worker;
    REQUIRE(worker.Start(std::make_unique<WritingChip>(), AllWell, QuickLimits()));
    Pictures pictures(worker);
    std::this_thread::sleep_for(20s);
}

TEST_CASE("GpuSteady: nothing stays behind when the application is killed", "[gpusteady]")
{
    char self[4096];
    uint32_t size = sizeof(self);
    REQUIRE(_NSGetExecutablePath(self, &size) == 0);
    int ends[2];
    REQUIRE(pipe(ends) == 0);
    fcntl(ends[0], F_SETFD, FD_CLOEXEC);
    fcntl(ends[1], F_SETFD, FD_CLOEXEC);

    posix_spawn_file_actions_t actions;
    REQUIRE(posix_spawn_file_actions_init(&actions) == 0);
    posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
    char filter[] = "[gpusteady-child]";
    char* arguments[] = {self, filter, nullptr};
    pid_t application = -1;
    const int spawned = posix_spawn(&application, self, &actions, nullptr, arguments, environ);
    posix_spawn_file_actions_destroy(&actions);
    close(ends[1]); // from here on only the application holds the writing end
    if (spawned != 0)
    {
        close(ends[0]);
        FAIL("the second process did not start: " << spawned);
    }

    // Reads what there is within the time: the number of commands, or -1 at the end of the pipe.
    const auto read_commands = [&](int milliseconds) {
        pollfd ready{ends[0], POLLIN, 0};
        if (poll(&ready, 1, milliseconds) <= 0)
        {
            return 0;
        }
        char bytes[4096];
        const ssize_t count = read(ends[0], bytes, sizeof(bytes));
        return count <= 0 ? -1 : static_cast<int>(std::count(bytes, bytes + count, 'x'));
    };
    int commands = 0;
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (commands < 100 && std::chrono::steady_clock::now() < deadline)
    {
        const int more = read_commands(100);
        if (more < 0)
        {
            break;
        }
        commands += more;
    }
    // As a crash: no destructor, no Stop.
    kill(application, SIGKILL);
    int status = 0;
    waitpid(application, &status, 0);

    // What was written before is still in the pipe; then it ends, because no process is left that could write.
    bool ended = false;
    const auto lastMoment = std::chrono::steady_clock::now() + 2s;
    while (!ended && std::chrono::steady_clock::now() < lastMoment)
    {
        ended = read_commands(100) < 0;
    }
    close(ends[0]);
    CHECK(commands >= 100);
    CHECK(WIFSIGNALED(status));
    CHECK(ended);
}

// ---- keep_gpu_steady = auto ----

namespace
{

struct RecordedRun
{
    const char* name;
    int firesAt; // the second of the stream, -1 = never
    const char* seconds;
};

const RecordedRun kRecorded[] = {
#include "GpuSteadySeconds.inc"
};

std::vector<gs::CopySecond> SecondsOf(const RecordedRun& run)
{
    std::vector<gs::CopySecond> seconds;
    std::istringstream input(run.seconds);
    std::string word;
    double length = 1.0;
    while (input >> word)
    {
        if (word[0] == '+')
        {
            length = std::stod(word.substr(1));
            continue;
        }
        std::istringstream entry(word);
        double average = 0, p95 = 0;
        size_t pictures = 0;
        uint32_t repeats = 0;
        char slash = 0;
        entry >> average >> slash >> p95 >> slash >> pictures >> slash >> repeats;
        REQUIRE(entry);
        seconds.push_back({average / 100, p95 / 100, pictures, std::chrono::duration<double>(length), repeats});
        length = 1.0;
    }
    return seconds;
}

gs::CopySecond Second(double ratio, size_t pictures = 90, double length = 1.0, uint32_t repeats = 0)
{
    return {1.0, ratio, pictures, std::chrono::duration<double>(length), repeats};
}

// Feeds the same second so many times. The number of the one with which it fired, 0 = none.
int Feed(gs::SwingRule& rule, int times, const gs::CopySecond& second)
{
    for (int i = 1; i <= times; ++i)
    {
        if (rule.Step(second))
        {
            return i;
        }
    }
    return 0;
}

// A rule behind the first seconds of its stream, with five even ones judged.
gs::SwingRule Streaming()
{
    gs::SwingRule rule;
    CHECK(Feed(rule, 1 + 2 + 5, Second(1.1)) == 0);
    CHECK(rule.Judged() == 5);
    return rule;
}

// What the runtime says while it lives.
class Said
{
public:
    Said() : before_(spdlog::default_logger())
    {
        auto logger = std::make_shared<spdlog::logger>("said", std::make_shared<spdlog::sinks::ostream_sink_mt>(text_));
        logger->set_pattern("%v");
        spdlog::set_default_logger(logger);
    }
    ~Said()
    {
        spdlog::set_default_logger(before_);
        // The runtime has spdlog flush every logger it knows once a second, from a thread of its own: not this one
        // any more when text_ goes.
        spdlog::drop("said");
    }
    // Only when no thread of the test logs any more.
    int Count(const std::string& words) const
    {
        const std::string all = text_.str();
        int count = 0;
        for (size_t at = all.find(words); at != std::string::npos; at = all.find(words, at + 1))
        {
            ++count;
        }
        return count;
    }

private:
    std::ostringstream text_;
    std::shared_ptr<spdlog::logger> before_;
};

gs::Limits AutoLimits()
{
    gs::Limits limits = QuickLimits();
    limits.automatic = true;
    limits.rampFor = 0ms;
    return limits;
}

// The start of a stream and then seconds that swing: the rule fires with the last one.
void Swing(gs::Worker& worker)
{
    for (int i = 0; i < 1 + 2 + 4; ++i)
    {
        worker.OnSecond(Second(1.5));
    }
}

} // namespace

TEST_CASE("GpuSteady auto: the rule on the recorded runs", "[gpusteady][auto]")
{
    int cars = 0, settled = 0;
    for (const RecordedRun& run : kRecorded)
    {
        INFO(run.name);
        const std::string name = run.name;
        gs::SwingRule rule;
        double at = -1; // the stream begins with the first second's end
        int fired = -1;
        for (const gs::CopySecond& second : SecondsOf(run))
        {
            at += second.length.count();
            if (rule.Step(second))
            {
                CHECK(fired == -1); // once
                fired = static_cast<int>(at + 0.5);
                CHECK(rule.Last().size() == gs::SwingRule::kOf - (fired == 6 ? 1 : 0));
                CHECK(std::count_if(rule.Last().begin(), rule.Last().end(), gs::SwingRule::Swings) == 4);
            }
        }
        CHECK(rule.Fired() == (fired != -1)); // also after a drop-out, and when the chip settles later
        CHECK(fired == run.firesAt);
        if (name.starts_with("car"))
        {
            ++cars;
            CHECK(fired != -1);
            CHECK(fired <= 16);
        }
        settled += fired == -1 ? 1 : 0;
    }
    CHECK(cars == 21);
    // The terrace, the lab player and the corner on a quiet evening. One corner (corner 5) was counted as settled too
    // when the limits were chosen; second by second it swings for a while after a minute, and it repeated 3.5 %.
    CHECK(settled == 14);
}

TEST_CASE("GpuSteady auto: four of five seconds above 1.25, not fewer and not less", "[gpusteady][auto]")
{
    gs::SwingRule rule = Streaming();
    SECTION("four in a row")
    {
        CHECK(Feed(rule, 10, Second(1.26)) == 4);
        CHECK(rule.Fired());
        CHECK(Feed(rule, 10, Second(1.26)) == 0); // says it once
    }
    SECTION("one even second between them")
    {
        CHECK(Feed(rule, 2, Second(1.4)) == 0);
        CHECK(Feed(rule, 1, Second(1.0)) == 0);
        CHECK(Feed(rule, 10, Second(1.4)) == 2);
    }
    SECTION("three of five, for ever")
    {
        for (int i = 0; i < 100; ++i)
        {
            CHECK(Feed(rule, 3, Second(3.0)) == 0);
            CHECK(Feed(rule, 2, Second(1.0)) == 0);
        }
    }
    SECTION("exactly 1.25")
    {
        CHECK(Feed(rule, 100, Second(1.25)) == 0);
    }
    SECTION("it stays")
    {
        CHECK(Feed(rule, 10, Second(1.4)) == 4);
        CHECK(Feed(rule, 300, Second(1.0)) == 0); // the filler makes the copies even
        CHECK(Feed(rule, 1, Second(1.0, 1, 60.0)) == 0);
        CHECK(Feed(rule, 300, Second(1.0)) == 0);
        CHECK(rule.Fired());
    }
}

TEST_CASE("GpuSteady auto: the start of a stream and a gap are no swinging", "[gpusteady][auto]")
{
    gs::SwingRule rule;
    SECTION("the first seconds")
    {
        CHECK(Feed(rule, 1, Second(9.0, 90, 40.0)) == 0); // since the application's start
        CHECK(Feed(rule, 2, Second(9.0)) == 0);
        CHECK(rule.Judged() == 0);
        CHECK(Feed(rule, 3, Second(1.4)) == 0); // three that count, six that swing
        CHECK(Feed(rule, 100, Second(1.1)) == 0);
    }
    SECTION("a drop-out or an application without pictures, again and again")
    {
        rule = Streaming();
        for (int i = 0; i < 50; ++i)
        {
            CHECK(Feed(rule, 3, Second(1.4)) == 0);
            CHECK(Feed(rule, 1, Second(9.0, 90, i % 2 == 0 ? 11.2 : 1.6)) == 0);
            CHECK(Feed(rule, 2, Second(9.0)) == 0);
            CHECK(rule.Last().empty());
        }
        CHECK(Feed(rule, 10, Second(1.4)) == 4); // and then it still works
    }
}

TEST_CASE("GpuSteady auto: a second with too few pictures says nothing", "[gpusteady][auto]")
{
    gs::SwingRule rule = Streaming();
    CHECK(Feed(rule, 100, Second(3.0, 44)) == 0);
    CHECK(Feed(rule, 100, Second(3.0, 1)) == 0);
    CHECK(Feed(rule, 100, gs::CopySecond{0.0, 0.0, 0, 1s, 0}) == 0);
    CHECK(rule.Swung() == 0);
    CHECK(Feed(rule, 10, Second(3.0, 45)) == 4);
}

TEST_CASE("GpuSteady auto: the headset's repeats decide nothing", "[gpusteady][auto]")
{
    // They have many causes, and the filler helps against one. In the recorded corners there were some without it.
    gs::SwingRule rule = Streaming();
    CHECK(Feed(rule, 300, Second(1.1, 90, 1.0, 20)) == 0);
    CHECK(Feed(rule, 10, Second(1.4, 90, 1.0, 0)) == 4);
}

TEST_CASE("GpuSteady auto: the policy keeps every stop above it", "[gpusteady][auto]")
{
    Simulation s;
    s.conditions.notNeeded = true;
    CHECK(s.Run(60s, 90) == gs::Rest::NotNeeded);
    s.conditions.notNeeded = false; // the rule has fired
    CHECK(s.Run(5s, 90) == gs::Rest::None);
    SECTION("heat, and off for good after the second time")
    {
        s.conditions.heat = gs::Conditions::Heat::Serious;
        CHECK(s.Run(10ms, 90) == gs::Rest::Heat);
        s.conditions.heat = gs::Conditions::Heat::Nominal;
        CHECK(s.Run(61s, 90) == gs::Rest::None);
        s.conditions.heat = gs::Conditions::Heat::Serious;
        CHECK(s.Run(10ms, 90) == gs::Rest::HeatAgain);
    }
    SECTION("the battery")
    {
        s.conditions.onBattery = true;
        CHECK(s.Run(10ms, 90) == gs::Rest::Battery);
    }
    SECTION("a full chip")
    {
        CHECK(s.Run(3s, 60) == gs::Rest::ChipFull);
    }
    SECTION("false in the settings file")
    {
        s.conditions.switchedOff = true;
        CHECK(s.Run(10ms, 90) == gs::Rest::SwitchedOff);
        s.conditions.notNeeded = true;
        CHECK(s.Run(10ms, 90) == gs::Rest::SwitchedOff);
    }
}

TEST_CASE("GpuSteady auto: the worker waits for the rule, then fills until the session ends", "[gpusteady][auto]")
{
    Said said;
    Board board, next;
    std::atomic<bool> hot{false};
    gs::Worker worker;
    const auto conditions = [&] {
        gs::Conditions now;
        now.heat = hot ? gs::Conditions::Heat::Serious : gs::Conditions::Heat::Nominal;
        return now;
    };
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), conditions, AutoLimits()));
    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return board.prepared == 1; })); // compiled before it is needed
        for (int i = 0; i < 20; ++i)
        {
            worker.OnSecond(Second(1.1));
        }
        std::this_thread::sleep_for(100ms);
        CHECK(worker.Resting() == gs::Rest::NotNeeded);
        CHECK(board.commands.load() == 0);
        worker.OnEncoded(8.0);
        Swing(worker);
        CHECK(worker.Swung());
        REQUIRE(Within(2s, [&] { return board.commands > 20; }));
        worker.OnEncoded(9.0);

        hot = true;
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        CHECK(worker.Resting() == gs::Rest::Heat);
        hot = false;
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    }
    REQUIRE(Within(2s, [&] { return !worker.Filling(); })); // a drop-out
    CHECK(worker.Resting() == gs::Rest::NoPictures);
    {
        Pictures pictures(worker);
        worker.OnSecond(Second(1.0, 1, 11.2));
        REQUIRE(Within(2s, [&] { return worker.Filling(); })); // at once, the rule is not asked again

        worker.SetWanted(false, false);
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        CHECK(worker.Resting() == gs::Rest::SwitchedOff);
        const uint64_t commands = board.commands;
        std::this_thread::sleep_for(50ms);
        CHECK(board.commands.load() == commands);
        worker.SetWanted(true, true);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    }
    worker.Stop();
    CHECK(board.prepared.load() == 1);

    // The next session begins without it, and says at its end that it was never wanted.
    REQUIRE(worker.Start(std::make_unique<StandInChip>(next), conditions, AutoLimits()));
    CHECK_FALSE(worker.Swung());
    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return next.prepared == 1; }));
        for (int i = 0; i < 1 + 2 + 11; ++i)
        {
            worker.OnSecond(Second(i == 7 ? 1.4 : 1.1));
        }
        std::this_thread::sleep_for(100ms);
        worker.Stop();
    }
    CHECK(next.commands.load() == 0);
    worker.OnSecond(Second(1.5)); // nobody listens any more
    worker.OnEncoded(5.0);

    CHECK(said.Count("GpuSteady: auto: the clock swings, the filler is wanted until the session ends; p95/average of the "
                     "copy in the last 5 seconds: 1.10 (1.10/1.00 ms, 90 pictures, 0 repeated), 1.50 (1.50/1.00 ms, 90 "
                     "pictures, 0 repeated), 1.50") == 1);
    CHECK(said.Count("auto: the clock swings") == 1);
    CHECK(said.Count("GpuSteady: auto: switched on; longest picture 9.0 ms, ") == 1);
    CHECK(said.Count("GpuSteady: auto: the filler was never wanted; 11 seconds judged, 1 of them above 1.25") == 1);
    CHECK(said.Count("never wanted") == 1);
}

TEST_CASE("GpuSteady auto: true fills at once and false never, whatever the copies do", "[gpusteady][auto]")
{
    Said said;
    Board board;
    gs::Worker worker;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, QuickLimits()));
    {
        Pictures pictures(worker);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
        Swing(worker);
        CHECK_FALSE(worker.Swung());
        worker.SetWanted(false);
        REQUIRE(Within(2s, [&] { return !worker.Filling(); }));
        Swing(worker);
        std::this_thread::sleep_for(50ms);
        CHECK_FALSE(worker.Filling());
        worker.SetWanted(true, true); // now auto: nothing has swung yet
        std::this_thread::sleep_for(50ms);
        CHECK_FALSE(worker.Filling());
        worker.SetWanted(true);
        REQUIRE(Within(2s, [&] { return worker.Filling(); }));
    }
    worker.Stop();
    CHECK(said.Count("auto: ") == 0);
}

TEST_CASE("GpuSteady auto: it begins with pauses that get shorter", "[gpusteady][auto]")
{
    Board board;
    gs::Worker worker;
    gs::Limits limits = AutoLimits();
    limits.rampFor = 400ms;
    limits.rampPause = 40ms;
    REQUIRE(worker.Start(std::make_unique<StandInChip>(board), AllWell, limits));
    Pictures pictures(worker);
    REQUIRE(Within(2s, [&] { return board.prepared == 1; }));
    Swing(worker);
    REQUIRE(Within(2s, [&] { return board.commands > 0; }));
    const auto begin = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(100ms);
    const uint64_t early = board.commands;
    if (std::chrono::steady_clock::now() - begin < 200ms) // else the Mac was too busy to say anything
    {
        CHECK(early < 15); // without the pauses about 300
    }
    CHECK(Within(5s, [&] { return board.commands > early + 500; }));
    worker.Stop();
}

TEST_CASE("GpuSteady auto: the report on the switch looks two seconds back and forth", "[gpusteady][auto]")
{
    using ms = std::chrono::milliseconds;
    const gs::Clock::time_point zero = gs::Clock::time_point{} + 1h;
    gs::SwitchOnReport report;
    const auto pictures = [&](int from, int to, double took) {
        for (int at = from; at < to; at += 10)
        {
            report.OnPicture(zero + ms(at), took);
        }
    };
    pictures(0, 1000, 50.0); // too long ago
    pictures(3000, 4000, 7.0);
    pictures(4030, 5000, 8.0);
    CHECK_FALSE(report.Take(zero + 5000ms));
    report.OnSwitch(zero + 5000ms);
    SECTION("two seconds later")
    {
        pictures(5020, 6000, 9.0);
        report.OnSwitch(zero + 5500ms); // a second start is not the one
        pictures(6000, 6900, 21.0);
        CHECK_FALSE(report.Take(zero + 6990ms));
        const auto told = report.Take(zero + 7000ms);
        REQUIRE(told);
        CHECK(told->before.longestMs == 8.0);
        CHECK(told->before.longestGapMs == 40.0);
        CHECK(told->before.pictures == 197);
        CHECK(told->after.longestMs == 21.0);
        CHECK(told->after.longestGapMs == 30.0); // from the last one before the switch
        CHECK(told->after.pictures == 188);
        CHECK_FALSE(report.Take(zero + 7010ms));
    }
    SECTION("the stream ends before")
    {
        pictures(5000, 5100, 9.0);
        const auto told = report.Take(zero + 5100ms, true);
        REQUIRE(told);
        CHECK(told->after.pictures == 10);
        CHECK(told->after.longestGapMs == 10.0);
        CHECK_FALSE(report.Take(zero + 9000ms, true));
    }
}
