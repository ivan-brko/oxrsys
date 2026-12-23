// SPDX-License-Identifier: MPL-2.0

// keep_gpu_steady on this Mac's real graphics chip, for about three seconds. TestGpuSteady.cpp tests everything else with
// stand-ins. In this program, because it is the one that works with the real chip and the real encoder.

#include <catch2/catch_test_macros.hpp>
#include "GpuSteady.h"

#import <IOKit/ps/IOPowerSources.h>
#import <Metal/Metal.h>
#include <mach/mach.h>
#include <pthread.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <utility>

using namespace std::chrono_literals;
namespace gs = oxrsys::gpu_steady;

namespace
{

// What went into the real chip and what came out. Outlives the worker.
struct Count
{
    std::atomic<int> prepared{0};
    std::atomic<uint64_t> submitted{0};
    std::atomic<uint64_t> completed{0};
    std::atomic<uint64_t> late{0};
    std::atomic<uint64_t> failed{0};
    std::atomic<int> unfinishedDrains{0};
    std::atomic<double> commandSeconds{0.0};
    std::atomic<double> coveredSeconds{0.0};
};

// The real chip, with a count of everything the worker does with it.
class CountedChip final : public gs::Chip
{
public:
    CountedChip(std::unique_ptr<gs::Chip> chip, Count& count) : chip_(std::move(chip)), count_(count) {}
    bool Prepare(std::string& error) override
    {
        ++count_.prepared;
        return chip_->Prepare(error);
    }
    Result Submit(std::chrono::milliseconds timeout) override
    {
        const Result result = chip_->Submit(timeout);
        ++(result == Result::Submitted ? count_.submitted : result == Result::Late ? count_.late : count_.failed);
        return result;
    }
    bool Drain(std::chrono::milliseconds timeout) override
    {
        const bool empty = chip_->Drain(timeout);
        count_.unfinishedDrains += empty ? 0 : 1;
        return empty;
    }
    Totals TakeTotals() override
    {
        const Totals totals = chip_->TakeTotals();
        count_.completed += totals.commands;
        count_.commandSeconds = count_.commandSeconds + totals.commandSeconds;
        count_.coveredSeconds = count_.coveredSeconds + totals.coveredSeconds;
        return totals;
    }

private:
    std::unique_ptr<gs::Chip> chip_;
    Count& count_;
};

// The threads of this process with the filler's name.
int FillerThreads()
{
    thread_act_array_t threads = nullptr;
    mach_msg_type_number_t count = 0;
    if (task_threads(mach_task_self(), &threads, &count) != KERN_SUCCESS)
    {
        return -1;
    }
    int found = 0;
    for (mach_msg_type_number_t i = 0; i < count; ++i)
    {
        char name[64] = {};
        if (pthread_t thread = pthread_from_mach_thread_np(threads[i]))
        {
            pthread_getname_np(thread, name, sizeof(name));
        }
        found += std::strcmp(name, "oxrsys.gpusteady") == 0 ? 1 : 0;
        mach_port_deallocate(mach_task_self(), threads[i]);
    }
    vm_deallocate(mach_task_self(), reinterpret_cast<vm_address_t>(threads), count * sizeof(*threads));
    return found;
}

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

// Pictures at about 90 a second, as the thread that sends them reports them.
class Pictures
{
public:
    explicit Pictures(gs::Worker& worker)
        : thread_([this, &worker] {
              while (!stop_)
              {
                  worker.OnPicture(90);
                  std::this_thread::sleep_for(11ms);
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

} // namespace

TEST_CASE("GpuSteady on the real chip: starts, rests without pictures, starts again, and leaves nothing behind",
          "[gpusteady][metal]")
{
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    if (device == nil)
    {
        SKIP("no Metal device here");
    }
    [device release];

    Count count;
    gs::Worker worker;
    // The real size and times. Heat and power of this Mac must not decide the test.
    REQUIRE(worker.Start(std::make_unique<CountedChip>(gs::MakeMetalChip(), count), [] { return gs::Conditions{}; }));
    std::this_thread::sleep_for(100ms);
    CHECK(count.prepared.load() == 0);
    CHECK(FillerThreads() == 1);

    // Another program can keep the whole chip for longer than the filler waits; then it rests, as it should, but there is
    // nothing to see here.
    const auto chipTaken = [&] { return count.late.load() > 0; };
    const auto running = std::chrono::steady_clock::now();
    {
        Pictures pictures(worker);
        const bool filled = Within(5s, [&] { return count.submitted.load() > 20 || chipTaken(); });
        CHECK(filled);
        std::this_thread::sleep_for(1s);
    }
    const auto lastPicture = std::chrono::steady_clock::now();
    CHECK(count.prepared.load() == 1);
    CHECK(count.failed.load() == 0);
    if (chipTaken())
    {
        worker.Stop();
        SKIP("another program keeps the chip busy");
    }
    CHECK(worker.Filling());

    // No picture for 500 ms. (The last one may be 11 ms older than this clock.)
    REQUIRE(Within(3s, [&] { return !worker.Filling(); }));
    const auto rested = std::chrono::steady_clock::now() - lastPicture;
    CHECK(rested >= 480ms);
    CHECK(rested < 1s);
    const uint64_t submitted = count.submitted.load();
    CHECK(count.unfinishedDrains.load() == 0);
    CHECK(count.completed.load() == submitted); // each command came back from the chip
    const std::chrono::duration<double> time = std::chrono::steady_clock::now() - running;
    const double share = count.coveredSeconds.load() / time.count();
    const double mean = 1000.0 * count.commandSeconds.load() / static_cast<double>(submitted);
    // Ten times what was measured on an M3 Pro (0.31): a filler that has grown shows here, a slow or shared chip not yet.
    CHECK(mean < 3.0);
    std::this_thread::sleep_for(200ms);
    CHECK(count.submitted.load() == submitted); // none while it rests
    CHECK(FillerThreads() == 1);

    // The application goes on, and the stream ends in the middle of it.
    Pictures pictures(worker);
    REQUIRE(Within(3s, [&] { return count.submitted.load() > submitted + 20 || chipTaken(); }));
    const auto stopStart = std::chrono::steady_clock::now();
    const bool allBack = worker.Stop();
    const auto stopTook = std::chrono::steady_clock::now() - stopStart;
    CHECK(allBack);
    CHECK(stopTook < 600ms);
    CHECK(count.prepared.load() == 1);
    CHECK(count.failed.load() == 0);
    CHECK(count.unfinishedDrains.load() == 0);
    CHECK(count.completed.load() == count.submitted.load());
    CHECK(FillerThreads() == 0);
    const uint64_t atStop = count.submitted.load();
    std::this_thread::sleep_for(200ms);
    CHECK(count.submitted.load() == atStop);
    const double stopMs = std::chrono::duration<double, std::milli>(stopTook).count();
    WARN("figures: " << submitted << " commands in the first run, mean " << mean << " ms, at least one running "
                     << 100.0 * share << " % of the time from the first picture to the rest; Stop took "
                     << stopMs << " ms");
}

TEST_CASE("GpuSteady keeps a library in memory, and says when it cannot", "[gpusteady][metal]")
{
    CHECK(gs::KeepLibraryLoaded(reinterpret_cast<const void*>(&gs::MakeMetalChip)));           // this program
    CHECK(gs::KeepLibraryLoaded(reinterpret_cast<const void*>(&MTLCreateSystemDefaultDevice))); // a library
    CHECK_FALSE(gs::KeepLibraryLoaded(nullptr));
}

TEST_CASE("GpuSteady reads heat and power of this Mac", "[gpusteady][metal]")
{
    const gs::Conditions conditions = gs::ReadMacConditions();
    CHECK(static_cast<int>(conditions.heat) >= 0);
    CHECK(static_cast<int>(conditions.heat) <= 3);
    // The same question asked in another way: "unlimited" is macOS' word for an external source without a limit of time.
    CHECK(conditions.onBattery == (IOPSGetTimeRemainingEstimate() != kIOPSTimeRemainingUnlimited));
    CHECK(std::string(kIOPMACPowerKey) == "AC Power"); // the name that SetPower compares with
    CHECK(conditions.chargePercent >= 0);
    CHECK(conditions.chargePercent <= 100);
    WARN("figures: heat " << static_cast<int>(conditions.heat) << " of 3, on battery " << conditions.onBattery
                          << ", has a battery " << conditions.hasBattery << ", charge " << conditions.chargePercent
                          << " %, charging " << conditions.charging << ", Low Power Mode " << conditions.lowPowerMode);
}
