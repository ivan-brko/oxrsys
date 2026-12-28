// SPDX-License-Identifier: MPL-2.0
//
// The rules after a hang of the Mac's video encoder (EncoderHang.h), with a stand-in for the encoder.

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "EncoderHang.h"
#include "OneEncoder.h"

#include <spdlog/sinks/ringbuffer_sink.h>

#include <unistd.h>
#include <crt_externs.h>
#include <mach-o/dyld.h>
#include <spawn.h>
#include <sys/wait.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

using namespace oxrsys::encoder_hang;

namespace
{
constexpr int64_t kMs = 1'000'000;

struct Folder
{
    std::string path = (std::filesystem::temp_directory_path() /
                        ("oxrsys-hang-" + std::to_string(getpid()) + "-" + std::to_string(NowNs()))).string();
    ~Folder()
    {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
    void Put(const std::string& text) const
    {
        std::filesystem::create_directories(path);
        std::ofstream(MarkerPath(path)) << text;
    }
};

// Looks every 10 ms, as the runtime does with every picture of the application.
bool HungAfter(Watch& watch, int64_t& nowNs, int64_t durationNs)
{
    bool hung = false;
    for (const int64_t end = nowNs + durationNs; nowNs < end;)
    {
        nowNs += 10 * kMs;
        hung = watch.Hung(nowNs);
    }
    return hung;
}

struct StandIn
{
    bool drains = false;
    int* closed;
    int* released;
    int* destroyed;
    ~StandIn() { ++*destroyed; }
    bool Shutdown(std::chrono::nanoseconds)
    {
        *closed += drains;
        return drains;
    }
    void ReleaseFrameSources() { ++*released; }
};
} // namespace

TEST_CASE("Encoder hang: a picture without an answer is late after 0.5 s and a hang after 2 s", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 1000 * kMs;
    CHECK_FALSE(watch.Hung(now)); // nothing in the encoder
    watch.Submitted(now);
    CHECK_FALSE(HungAfter(watch, now, 490 * kMs));
    CHECK_FALSE(watch.Late(now));
    CHECK_FALSE(HungAfter(watch, now, 10 * kMs));
    CHECK(watch.Late(now));
    CHECK_FALSE(HungAfter(watch, now, 1490 * kMs));
    CHECK(watch.TakeChange() == Watch::Change::None);
    CHECK(HungAfter(watch, now, 10 * kMs));
    CHECK(watch.TakeChange() == Watch::Change::Hung);
    CHECK(watch.TakeChange() == Watch::Change::None); // told once
}

TEST_CASE("Encoder hang: an encoder that is slow but answers does not hang", "[encoder][hang]")
{
    // The worst slow state measured: 340 ms a picture, three pictures in it all the time.
    Watch watch;
    int64_t now = 0;
    uint64_t pictures[3] = {watch.Submitted(now), watch.Submitted(now), watch.Submitted(now)};
    for (int i = 0; i < 60; ++i)
    {
        REQUIRE_FALSE(HungAfter(watch, now, 340 * kMs));
        REQUIRE_FALSE(watch.Late(now));
        watch.Answered(pictures[i % 3], now, true);
        pictures[i % 3] = watch.Submitted(now);
    }
}

TEST_CASE("Encoder hang: an answer to a later picture does not excuse the oldest", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    watch.Submitted(now);
    for (int i = 0; i < 19; ++i)
    {
        const uint64_t later = watch.Submitted(now);
        REQUIRE_FALSE(HungAfter(watch, now, 100 * kMs));
        watch.Answered(later, now, true);
    }
    CHECK(HungAfter(watch, now, 100 * kMs));
}

TEST_CASE("Encoder hang: a process that was stopped for a minute did not see a hang", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    HungAfter(watch, now, 10 * kMs);
    now += 60'000 * kMs;
    CHECK_FALSE(watch.Hung(now));
    watch.Answered(picture, now, true);
    CHECK_FALSE(HungAfter(watch, now, 5000 * kMs));
}

TEST_CASE("Encoder hang: the time the Mac sleeps does not count, the 2 s after waking do", "[encoder][hang][sleep]")
{
    // Made-up time. The clock of NowNs stands still during 8 hours of sleep; another clock would jump, and that counts at most
    // one step. The picture that macOS lost meanwhile is a hang 2 s after waking, also when nobody but the watcher looks.
    const bool jumps = GENERATE(false, true);
    INFO((jumps ? "the clock jumps" : "the clock stands still"));
    Watch watch;
    int64_t now = 1000 * kMs;
    watch.Submitted(now);
    REQUIRE_FALSE(HungAfter(watch, now, 100 * kMs));
    now += jumps ? 8 * 3'600'000 * kMs : 0;
    CHECK_FALSE(watch.Hung(now));
    CHECK_FALSE(HungAfter(watch, now, 1200 * kMs));
    CHECK(HungAfter(watch, now, 800 * kMs));
}

TEST_CASE("Encoder hang: a hang is told and marked also when its picture is back before anybody told it", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    watch.Answered(picture, now, true); // between the look that found it and the line
    CHECK_FALSE(Hung(watch, folder.path, now));
    CHECK(MarkerCounts(folder.path, BootId()));
    CHECK(watch.TakeChange() == Watch::Change::None); // both are told, each once
}

TEST_CASE("Encoder hang: a hang and its end are told in this order", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    watch.Answered(picture, now, true);
    CHECK(watch.TakeChange() == Watch::Change::Hung);
    CHECK(watch.TakeChange() == Watch::Change::Over);
    CHECK(watch.TakeChange() == Watch::Change::None);
}

TEST_CASE("Encoder hang: over only when every picture comes back encoded", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    const uint64_t first = watch.Submitted(now), second = watch.Submitted(now);
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    REQUIRE(watch.TakeChange() == Watch::Change::Hung);
    watch.Answered(first, now, true);
    CHECK(watch.Hung(now));

    SECTION("encoded")
    {
        watch.Answered(second, now, true);
        CHECK_FALSE(watch.Hung(now));
        CHECK(watch.TakeChange() == Watch::Change::Over);
    }
    SECTION("with an error")
    {
        watch.Answered(second, now, false);
        CHECK(watch.Hung(now));
        CHECK(watch.TakeChange() == Watch::Change::None);
        CHECK(watch.HoldLeftNs(now) == 0); // nothing is in the encoder: the process may end
    }
}

TEST_CASE("Encoder hang: a helper that ends with a late picture counts as a hang, one that crashes does not",
          "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    const bool late = GENERATE(false, true);
    REQUIRE_FALSE(HungAfter(watch, now, late ? 600 * kMs : 50 * kMs));
    watch.HelperEnded(now);
    watch.Answered(picture, now, false); // the runtime takes its pictures back
    CHECK(watch.Hung(now) == late);
}

TEST_CASE("Encoder hang: the end of the process is held until 4 minutes after the hang", "[encoder][hang]")
{
    Watch watch;
    int64_t now = 0;
    watch.Submitted(now);
    CHECK(watch.HoldLeftNs(now) == 0);
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    CHECK(watch.HoldLeftNs(now) == 240'000 * kMs);
    CHECK(watch.HoldLeftNs(now + 239'000 * kMs) == 1000 * kMs);
    CHECK(watch.HoldLeftNs(now + 241'000 * kMs) == 0);
}

TEST_CASE("Encoder hang: the marker stops the next start until the Mac is restarted", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    REQUIRE_FALSE(BootId().empty());
    CHECK(BootId() == BootId());
    CHECK(BootId().find_first_of(" \n") == std::string::npos); // the file is read by words
    CHECK(MayOpenSession(watch, folder.path, "boot-a", 0));

    WriteMarker(folder.path, "boot-a");
    CHECK_FALSE(MayOpenSession(watch, folder.path, "boot-a", 0));
    CHECK(MayOpenSession(watch, folder.path, "boot-b", 0)); // after a restart
    CHECK(MayOpenSession(watch, folder.path, "", 0));       // macOS does not say which start this is: no lock

    std::filesystem::remove(MarkerPath(folder.path)); // the way out that the file itself names
    CHECK(MayOpenSession(watch, folder.path, "boot-a", 0));
}

TEST_CASE("Encoder hang: the marker is there whole or not at all while it is written again", "[encoder][hang]")
{
    Folder folder;
    WriteMarker(folder.path, "boot-a");

    SECTION("read while it is written")
    {
        std::atomic<bool> done{false};
        std::atomic<int> missing{0}, reads{0};
        std::thread reader([&] {
            while (!done)
            {
                missing += MarkerCounts(folder.path, "boot-a") ? 0 : 1;
                ++reads;
            }
        });
        for (int i = 0; i < 2000 || reads < 1000; ++i)
        {
            WriteMarker(folder.path, "boot-a");
        }
        done = true;
        reader.join();
        CHECK(missing == 0);
    }
    SECTION("it cannot be written: the old one stays")
    {
        using std::filesystem::perms;
        std::filesystem::permissions(folder.path, perms::owner_read | perms::owner_exec); // no new file in it
        WriteMarker(folder.path, "boot-b");
        std::filesystem::permissions(folder.path, perms::owner_all);
        CHECK(MarkerCounts(folder.path, "boot-a"));
    }
    SECTION("nothing is left beside it")
    {
        int files = 0;
        for ([[maybe_unused]] const auto& entry : std::filesystem::directory_iterator(folder.path))
        {
            ++files;
        }
        CHECK(files == 1);
    }
}

TEST_CASE("Encoder hang: a damaged marker locks nobody out", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    for (const char* text : {"", "\n", "boot-a", "boot-a x", "12 boot-a", "\x01\x02"})
    {
        folder.Put(text);
        INFO("marker: " << text);
        CHECK(MayOpenSession(watch, folder.path, "boot-a", 0));
    }
    std::filesystem::remove(MarkerPath(folder.path));
    std::filesystem::create_directories(MarkerPath(folder.path)); // a folder in its place
    CHECK(MayOpenSession(watch, folder.path, "boot-a", 0));
}

TEST_CASE("Encoder hang: a hang writes the marker, and its end leaves it there", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    CHECK(Hung(watch, folder.path, now));
    CHECK(MarkerCounts(folder.path, BootId()));
    CHECK_FALSE(MayOpenSession(watch, folder.path, BootId(), now));

    watch.Answered(picture, now, true);
    CHECK_FALSE(Hung(watch, folder.path, now));
    CHECK(MarkerCounts(folder.path, BootId())); // a session of this process may still be open
    Watch another; // as another process has it
    CHECK_FALSE(MayOpenSession(another, folder.path, BootId(), now));
    CHECK(MayOpenSession(another, folder.path, "after the next start of the Mac", now));
}

TEST_CASE("Encoder hang: after a hang this process opens no session any more, also when the pictures come back", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    CHECK_FALSE(watch.OpensNoMore());
    REQUIRE(HungAfter(watch, now, 2000 * kMs));
    REQUIRE(watch.OpensNoMore());
    watch.Answered(picture, now, true);
    CHECK_FALSE(Hung(watch, folder.path, now)); // the session that is open goes on
    CHECK_FALSE(watch.Late(now));
    std::filesystem::remove(MarkerPath(folder.path)); // not because of the file
    now += 600'000 * kMs;
    CHECK_FALSE(MayOpenSession(watch, folder.path, BootId(), now));
}

TEST_CASE("Encoder hang: a helper that ends with a late picture in it closes the encoder for this process", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    HungAfter(watch, now, 600 * kMs);
    watch.HelperEnded(now);
    watch.Answered(picture, now, false);
    CHECK_FALSE(MayOpenSession(watch, folder.path, "boot-a", now));
}

TEST_CASE("Encoder hang: no new session while a picture is late", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    int64_t now = 0;
    const uint64_t picture = watch.Submitted(now);
    HungAfter(watch, now, 600 * kMs);
    CHECK_FALSE(MayOpenSession(watch, folder.path, "boot-a", now));
    watch.Answered(picture, now, true);
    CHECK(MayOpenSession(watch, folder.path, "boot-a", now));
}

TEST_CASE("Encoder hang: a caller that asks with every picture gets one answer a second", "[encoder][hang]")
{
    Folder folder;
    Watch watch;
    Retry retry;
    int64_t now = 1000 * kMs;
    WriteMarker(folder.path, "boot-a");
    CHECK_FALSE(retry.May(watch, folder.path, "boot-a", now));
    std::filesystem::remove(MarkerPath(folder.path));
    for (int i = 0; i < 89; ++i)
    {
        now += 11 * kMs;
        REQUIRE_FALSE(retry.May(watch, folder.path, "boot-a", now)); // the file is not read again
    }
    now += 21 * kMs;
    CHECK(retry.May(watch, folder.path, "boot-a", now));
    CHECK(retry.May(watch, folder.path, "boot-a", now)); // no wait after a yes
    retry.Failed(now);
    CHECK_FALSE(retry.May(watch, folder.path, "boot-a", now + 999 * kMs));
    CHECK(retry.May(watch, folder.path, "boot-a", now + 1000 * kMs));
}

TEST_CASE("Encoder hang: the log says what became of pictures in the encoder when the Mac slept", "[encoder][hang][sleep]")
{
    constexpr int64_t kSlept = 3'600'000 * kMs; // from before the first picture: not of interest
    SleepLog log;
    log.Submitted(1, 100 * kMs, kSlept);
    log.Submitted(2, 111 * kMs, kSlept);

    SECTION("no sleep, no line")
    {
        CHECK_FALSE(log.Look(5000 * kMs, kSlept));
        CHECK_FALSE(log.Answered(1, 5000 * kMs, kSlept + 999 * kMs, true));
        CHECK_FALSE(log.Answered(2, 5001 * kMs, kSlept + 999 * kMs, true));
    }
    SECTION("asleep with an empty encoder: no line")
    {
        log.Answered(1, 120 * kMs, kSlept, true);
        log.Answered(2, 120 * kMs, kSlept, true);
        log.Submitted(3, 130 * kMs, kSlept + 60'000 * kMs);
        CHECK_FALSE(log.Look(5000 * kMs, kSlept + 60'000 * kMs));
        CHECK_FALSE(log.Answered(3, 5001 * kMs, kSlept + 60'000 * kMs, true));
    }
    SECTION("given back after waking")
    {
        const int64_t slept = kSlept + 60'000 * kMs;
        CHECK_FALSE(log.Look(120 * kMs, slept));
        log.Submitted(3, 125 * kMs, slept); // a new one is not counted
        CHECK_FALSE(log.Answered(1, 130 * kMs, slept, true));
        const auto line = log.Answered(2, 140 * kMs, slept, false);
        REQUIRE(line);
        CHECK(line->back);
        CHECK(line->pictures == 2);
        CHECK(line->failed == 1);
        CHECK(line->awakeMs == 20);
        CHECK_FALSE(log.Answered(3, 141 * kMs, slept, true));
        CHECK_FALSE(log.Look(9000 * kMs, slept));
    }
    SECTION("the answer itself is the first to see the sleep")
    {
        CHECK_FALSE(log.Answered(1, 120 * kMs, kSlept + 60'000 * kMs, true));
        const auto line = log.Answered(2, 121 * kMs, kSlept + 60'000 * kMs, true);
        REQUIRE(line);
        CHECK(line->pictures == 2);
    }
    SECTION("lost: one line after 2 s, and another if they come after all")
    {
        const int64_t slept = kSlept + 60'000 * kMs;
        CHECK_FALSE(log.Look(120 * kMs, slept));
        CHECK_FALSE(log.Look(2119 * kMs, slept));
        const auto line = log.Look(2120 * kMs, slept);
        REQUIRE(line);
        CHECK_FALSE(line->back);
        CHECK(line->pictures == 2);
        CHECK_FALSE(log.Look(3000 * kMs, slept));
        log.Answered(1, 9000 * kMs, slept, true);
        const auto late = log.Answered(2, 9120 * kMs, slept, true);
        REQUIRE(late);
        CHECK(late->back);
        CHECK(late->awakeMs == 9000);
    }
}

TEST_CASE("Encoder hang: a hanging encoder is left behind, not closed and not destroyed", "[encoder][hang]")
{
    Folder folder;
    Watch watch({.hungNs = 1, .maxStepNs = 10'000 * kMs});
    int closed = 0, released = 0, destroyed = 0;
    auto slot = std::make_shared<StandIn>(false, &closed, &released, &destroyed);

    SECTION("drained")
    {
        slot->drains = true;
        CHECK(DrainOrLeave(slot, std::chrono::seconds(0), watch, folder.path));
        CHECK(slot == nullptr);
        CHECK(closed == 1);
        CHECK(destroyed == 1);
        CHECK(MayOpenSession(watch, folder.path, BootId(), NowNs()));
    }
    SECTION("not drained, no hang: kept for another try")
    {
        CHECK_FALSE(DrainOrLeave(slot, std::chrono::seconds(0), watch, folder.path));
        CHECK(slot != nullptr);
        CHECK(MayOpenSession(watch, folder.path, BootId(), NowNs()));
    }
    SECTION("hang")
    {
        watch.Submitted(NowNs() - 1000 * kMs);
        CHECK(DrainOrLeave(slot, std::chrono::seconds(0), watch, folder.path));
        CHECK(slot == nullptr);
        CHECK(released == 1);
        CHECK(closed == 0);
        CHECK(destroyed == 0);
    }
    SECTION("no hang, but a destructor cannot try again: left behind, so that it does not abort")
    {
        CHECK(TryToEnd([&] { return DrainOrLeave(slot, std::chrono::seconds(0), watch, folder.path); }, watch));
        CHECK(slot == nullptr);
        CHECK(released == 1);
        CHECK(destroyed == 0);
        CHECK_FALSE(MarkerCounts(folder.path, BootId())); // that was no hang
        CHECK_FALSE(watch.Late(NowNs()));
        CHECK_FALSE(MayOpenSession(watch, folder.path, BootId(), NowNs())); // but its session may still be open
    }
    SECTION("empty slot")
    {
        slot.reset();
        CHECK(DrainOrLeave(slot, std::chrono::seconds(0), watch, folder.path));
    }
}

TEST_CASE("Encoder hang: a destructor tries again, and waits before it gives up", "[encoder][hang]")
{
    Watch watch({.hungNs = 1, .maxStepNs = 10'000 * kMs, .holdNs = 300 * kMs});
    int tries = 0;

    SECTION("the third try works")
    {
        CHECK(TryToEnd([&] { return ++tries == 3; }, watch));
        CHECK(tries == 3);
    }
    SECTION("no hang: gives up without waiting")
    {
        const int64_t started = NowNs();
        CHECK_FALSE(TryToEnd([&] { return ++tries < 0; }, watch));
        CHECK(tries == 9); // the last one is allowed to leave encoders behind
        CHECK_FALSE(LastTry());
        CHECK(NowNs() - started < 100 * kMs);
    }
    SECTION("a hang: waits for the time to hold")
    {
        const int64_t started = NowNs();
        watch.Submitted(started - 1000 * kMs);
        REQUIRE(watch.Hung(started));
        CHECK_FALSE(TryToEnd([&] { return ++tries < 0; }, watch));
        CHECK(NowNs() - started >= 300 * kMs);
    }
    SECTION("a hang that ends: does not wait any longer")
    {
        const int64_t started = NowNs();
        const uint64_t picture = watch.Submitted(started - 1000 * kMs);
        REQUIRE(watch.Hung(started));
        watch.Answered(picture, started, true);
        HoldBeforeEnd(watch);
        CHECK(NowNs() - started < 200 * kMs);
    }
}

TEST_CASE("Encoder hang: the end of the process waits until it is clear whether something hangs", "[encoder][hang]")
{
    Watch watch({.lateNs = 50 * kMs, .hungNs = 300 * kMs, .holdNs = 300 * kMs});

    SECTION("a setup or a closing that nobody left behind: found to hang, then held")
    {
        REQUIRE(watch.TakePlace() != 0);
        const int64_t started = NowNs();
        watch.Submitted(started);
        HoldBeforeEnd(watch);
        CHECK(watch.OpensNoMore());
        CHECK(NowNs() - started >= 590 * kMs);
    }
    SECTION("left behind: the same")
    {
        REQUIRE(watch.TakePlace() != 0);
        const int64_t started = NowNs();
        watch.Submitted(started);
        LeftBehind(watch);
        HoldBeforeEnd(watch);
        CHECK(NowNs() - started >= 590 * kMs);
    }
    SECTION("it comes back in time: no hold")
    {
        REQUIRE(watch.TakePlace() != 0);
        const uint64_t picture = watch.Submitted(NowNs());
        std::atomic<bool> back{false};
        std::thread chip([&] {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            back = true;
            watch.Answered(picture, NowNs(), true);
        });
        HoldBeforeEnd(watch);
        CHECK(back);
        CHECK_FALSE(watch.OpensNoMore());
        chip.join();
    }
    SECTION("nobody has the place: does not wait")
    {
        const int64_t started = NowNs();
        watch.Submitted(started);
        HoldBeforeEnd(watch);
        CHECK(NowNs() - started < 200 * kMs);
        CHECK_FALSE(watch.OpensNoMore());
    }
}

namespace
{
// A watcher whose look stops until it is told to go on. Never destroyed: a fault may leave its thread behind.
struct SlowLook
{
    Folder folder;
    Watch watch{Settings{.hungNs = 1, .maxStepNs = 10'000 * kMs}};
    std::atomic<bool> looks{false}, goOn{false};
    std::atomic<int> count{0};
    Place place{watch, [] { return true; },
                [this] {
                    ++count;
                    looks = true;
                    for (int i = 0; i < 5000 && !goOn; ++i)
                    {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    Hung(watch, folder.path, NowNs());
                },
                std::chrono::milliseconds(1)};

    void WaitForLook()
    {
        for (int i = 0; i < 5000 && !looks; ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};
} // namespace

TEST_CASE("Encoder hang: the place is given back while the watcher tells a hang: first the marker, then the place", "[encoder][hang]")
{
    SlowLook& slow = *new SlowLook();
    const uint64_t number = slow.place.Take();
    REQUIRE(number != 0);
    slow.watch.Submitted(NowNs() - 1000 * kMs);
    slow.WaitForLook();
    REQUIRE(slow.looks);
    std::atomic<bool> given{false};
    std::thread closing([&] {
        slow.place.GiveBack(number);
        given = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_FALSE(given);
    CHECK(slow.watch.PlaceTaken()); // not free before the watcher has ended
    slow.goOn = true;
    closing.join();
    CHECK(MarkerCounts(slow.folder.path, BootId()));
    CHECK_FALSE(slow.watch.PlaceTaken());
    const int count = slow.count;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(slow.count == count); // it does not look any more

    const uint64_t next = slow.place.Take(); // and the place can be had again, with a new watcher
    CHECK(next != 0);
    CHECK(slow.watch.TakePlace() == 0);
    slow.place.GiveBack(number); // an old number does not give it back
    CHECK(slow.watch.PlaceTaken());
    slow.place.GiveBack(next);
    CHECK_FALSE(slow.watch.PlaceTaken());
    std::error_code error;
    std::filesystem::remove_all(slow.folder.path, error);
}

TEST_CASE("Encoder hang: at the end of the process the watcher ends, also when something was left behind", "[encoder][hang]")
{
    SlowLook& slow = *new SlowLook();
    const uint64_t number = slow.place.Take();
    REQUIRE(number != 0);
    slow.WaitForLook();
    LeftBehind(slow.watch);
    std::atomic<bool> stopped{false};
    std::thread end([&] {
        slow.place.StopLooking();
        stopped = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_FALSE(stopped); // it waits for the look that is under way: the logger must still be there for it
    slow.goOn = true;
    end.join();
    const int count = slow.count;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(slow.count == count);
    slow.place.GiveBack(number);
    CHECK(slow.watch.PlaceTaken()); // left behind: never again
}

TEST_CASE("Encoder hang: the place is had by one only", "[encoder][hang]")
{
    Watch watch; // without a thread: only the numbers
    const uint64_t first = watch.TakePlace();
    CHECK(first != 0);
    CHECK(watch.TakePlace() == 0);
    CHECK(watch.MayFreePlace(first)); // the refusal did not touch it
    watch.FreePlace(first);
    const uint64_t second = watch.TakePlace();
    CHECK(second != 0);
    CHECK(second != first);
}

TEST_CASE("Encoder hang: a hang that the watcher did not get to tell is told before the place is free", "[encoder][hang]")
{
    Folder folder;
    Watch watch({.hungNs = 1, .maxStepNs = 10'000 * kMs});
    bool takenThen = false;
    Place place(watch, [] { return true; },
                [&] {
                    takenThen = watch.PlaceTaken();
                    Hung(watch, folder.path, NowNs());
                },
                std::chrono::hours(1)); // it never comes to a look of its own
    const uint64_t number = place.Take();
    REQUIRE(number != 0);
    const uint64_t closing = watch.Submitted(NowNs() - 1000 * kMs);
    REQUIRE(watch.Hung(NowNs()));
    watch.Answered(closing, NowNs(), true);
    REQUIRE_FALSE(MarkerCounts(folder.path, BootId()));
    place.GiveBack(number);
    CHECK(MarkerCounts(folder.path, BootId()));
    CHECK(takenThen);
    CHECK_FALSE(watch.PlaceTaken());
}

namespace
{
std::atomic<int> gLoaderCalls{0};
std::atomic<bool> gLoaderElsewhere{false};
std::thread::id gThisThread;
} // namespace

TEST_CASE("Encoder hang: the watcher never asks the loader; who leaves something behind and the end of the process do", "[encoder][hang]")
{
    Folder folder;
    Watch watch({.hungNs = 1, .maxStepNs = 10'000 * kMs, .holdNs = 1});
    gThisThread = std::this_thread::get_id();
    gLoaderCalls = 0;
    gLoaderElsewhere = false;
    LoaderHookForTesting() = [] {
        ++gLoaderCalls;
        gLoaderElsewhere = gLoaderElsewhere || std::this_thread::get_id() != gThisThread;
    };
    {
        Place place(watch, [] { return true; }, [&] { Hung(watch, folder.path, NowNs()); }, std::chrono::milliseconds(1));
        REQUIRE(place.Take() != 0);
        watch.Submitted(NowNs() - 1000 * kMs);
        for (int i = 0; i < 5000 && !MarkerCounts(folder.path, BootId()); ++i)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        REQUIRE(MarkerCounts(folder.path, BootId()));
        std::this_thread::sleep_for(std::chrono::milliseconds(50)); // what follows the marker
        CHECK(gLoaderCalls == 0);

        SECTION("the end of the process")
        {
            HoldBeforeEnd(watch);
            CHECK(gLoaderCalls == 1);
        }
        SECTION("left behind")
        {
            LeftBehind(watch);
            CHECK(gLoaderCalls == 1);
        }
    }
    CHECK_FALSE(gLoaderElsewhere);
    LoaderHookForTesting() = nullptr;
}

TEST_CASE("Encoder hang: the place asks before it is had for good", "[encoder][hang]")
{
    Watch watch;
    bool may = false;
    Place place(watch, [&] { return may; }, [] {});
    CHECK(place.Take() == 0);
    CHECK_FALSE(watch.PlaceTaken()); // a refusal keeps nothing
    may = true;
    const uint64_t number = place.Take();
    CHECK(number != 0);
    place.GiveBack(number);
}

TEST_CASE("One encoder: none of the four wishes for a second one is granted, and each says so once", "[encoder][hang]")
{
    using oxrsys::one_encoder::Wish;
    auto lines = std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(100);
    spdlog::default_logger()->sinks().push_back(lines);
    const Wish wishes[] = {Wish::Renewal, Wish::ResizeInStream, Wish::AlphaInStream, Wish::HelperProcess};
    const char* const texts[] = {"encoder_renewal has no effect", "the size of the picture stays",
                                 "passthrough of the application is not available", "helper process is not started"};
    for (int i = 0; i < 4; ++i)
    {
        INFO(texts[i]);
        for (int asked = 0; asked < 3; ++asked)
        {
            CHECK_FALSE(oxrsys::one_encoder::Allowed(wishes[i]));
        }
        int told = 0;
        for (const auto& line : lines->last_raw())
        {
            told += std::string(line.payload.data(), line.payload.size()).find(texts[i]) != std::string::npos;
        }
        CHECK(told == 1);
    }
    spdlog::default_logger()->sinks().pop_back();
}

TEST_CASE("Two consecutive late setups stop only this process until restart", "[guests1]")
{
    Watch watch;
    watch.SetupFinished(true);
    CHECK_FALSE(watch.OpensNoMore());
    watch.EncodedPicture();
    watch.SetupFinished(true);
    CHECK_FALSE(watch.OpensNoMore());
    watch.SetupFinished(false);
    watch.SetupFinished(true);
    CHECK_FALSE(watch.OpensNoMore());
    watch.SetupFinished(true);
    CHECK(watch.OpensNoMore());
    CHECK_FALSE(MayOpenSession(watch, "", "", 0));
    CHECK(std::string(Refusal(watch)).find("late") != std::string::npos);
    CHECK_FALSE(watch.Hung(0));
    CHECK(watch.TakeChange() == Watch::Change::None);
    CHECK(watch.HoldLeftNs(0) == 0);
    watch.EncodedPicture();
    CHECK(watch.OpensNoMore());
}

TEST_CASE("Exit seals setup, close and submit without losing either side of a callback", "[guests2]")
{
    Watch watch;
    REQUIRE(watch.TakePlace());
    Call submit(watch);
    REQUIRE(static_cast<bool>(submit));
    watch.Seal(); // after grant but before publication
    CHECK_FALSE(static_cast<bool>(Call(watch)));
    CHECK(watch.Undecided(NowNs()));
    const auto picture = watch.Submitted(NowNs());
    SECTION("synchronous answer with a call still on the stack")
    {
        watch.Answered(picture, NowNs(), true);
        CHECK(watch.Undecided(NowNs()));
        submit.Finish();
    }
    SECTION("asynchronous answer published after seal")
    {
        submit.Finish();
        CHECK(watch.Undecided(NowNs()));
        watch.Answered(picture, NowNs(), true);
    }
    CHECK_FALSE(watch.Outstanding());
    Watch idle;
    HoldBeforeEnd(idle);
    CHECK_FALSE(idle.TakePlace());
    CHECK_FALSE(idle.Admit(NowNs()));
}

TEST_CASE("Encoder place child", "[.guest-owner]")
{
    const char* directory = getenv("OXRSYS_TEST_PLACE");
    REQUIRE(directory != nullptr);
    Watch watch;
    bool asked = false;
    Place place(watch, [&] { asked = true; return true; }, [] {}, std::chrono::hours(1), directory);
    const auto number = place.Take();
    // Simulate process death without running a single destructor.
    _exit(number ? 11 : asked ? 12 : 10);
}

TEST_CASE("The device lock survives a retained owner and dies with the process", "[guests3]")
{
    Folder folder;
    auto child = [&] {
        char path[4096]{};
        uint32_t size = sizeof(path);
        REQUIRE(_NSGetExecutablePath(path, &size) == 0);
        char name[] = "Encoder place child";
        char* argv[] = {path, name, nullptr};
        pid_t pid{};
        setenv("OXRSYS_TEST_PLACE", folder.path.c_str(), 1);
        const int error = posix_spawn(&pid, path, nullptr, nullptr, argv, *_NSGetEnviron());
        unsetenv("OXRSYS_TEST_PLACE");
        REQUIRE(error == 0);
        int status{};
        REQUIRE(waitpid(pid, &status, 0) == pid);
        REQUIRE(WIFEXITED(status));
        return WEXITSTATUS(status);
    };
    Watch watch;
    Place place(watch, [] { return true; }, [] {}, std::chrono::hours(1), folder.path);
    const auto first = place.Take();
    REQUIRE(first != 0);
    CHECK(child() == 10); // refused before even the permission probe
    place.GiveBack(first);
    CHECK(child() == 11); // dies holding the lock
    const auto next = place.Take();
    REQUIRE(next != 0);
    CHECK(child() == 10);
    place.GiveBack(next);
    CHECK(std::filesystem::exists(folder.path + "/encoder.lock"));
}

TEST_CASE("A duplicate return never stops the next watcher", "[guests4]")
{
    Watch watch;
    std::atomic<int> looks{0};
    Place place(watch, [] { return true; }, [&] { ++looks; }, std::chrono::hours(1));
    const auto first = place.Take();
    REQUIRE(first != 0);
    static uint64_t next;
    next = 0;
    Place::ReturnHookForTesting() = [](Place& owner, uint64_t number) {
        owner.GiveBack(number);
        next = owner.Take();
    };
    place.GiveBack(first); // another return and a new take happen inside the old return
    REQUIRE(next != 0);
    CHECK(looks == 1);
    CHECK(watch.MayFreePlace(next));
    place.GiveBack(next);
    CHECK(looks == 2);
    place.StopLooking();
    CHECK(place.Take() == 0);
}

TEST_CASE("A failed watcher start returns both locks", "[guests4]")
{
    Folder folder;
    Watch watch;
    Place place(watch, [] { return true; }, [] {}, std::chrono::hours(1), folder.path);
    LaunchHookForTesting() = [](Worker worker) {
        if (worker == Worker::Watcher)
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    };
    const auto failed = place.Take();
    LaunchHookForTesting() = nullptr;
    CHECK(failed == 0);
    CHECK_FALSE(watch.PlaceTaken());
    const auto next = place.Take();
    REQUIRE(next != 0);
    place.GiveBack(next);
}

TEST_CASE("The actual watch clock excludes sleep", "[guests4]")
{
    ClockHookForTesting() = [](int clock) -> uint64_t {
        return clock == CLOCK_UPTIME_RAW ? 42 : clock == CLOCK_MONOTONIC_RAW ? 10042 : 0;
    };
    CHECK(NowNs() == 42);
    CHECK(SleptNs() == 10000);
    ClockHookForTesting() = nullptr;
}

namespace
{
int64_t awake, asleep;
struct GuestClock
{
    GuestClock()
    {
        awake = asleep = 0;
        ClockHookForTesting() = [](int clock) -> uint64_t {
            return awake + (clock == CLOCK_MONOTONIC_RAW ? asleep : 0);
        };
    }
    ~GuestClock() { ClockHookForTesting() = nullptr; }
    void Advance(Watch& watch, int ticks)
    {
        while (ticks-- > 0)
        {
            awake += 100 * kMs;
            watch.Hung(NowNs());
        }
    }
};
}

TEST_CASE("Only driver work can hang an admitted call", "[guests5]")
{
    GuestClock clock;
    Watch watch({}, SleptNs);
    REQUIRE(watch.TakePlace());
    Call call(watch);
    clock.Advance(watch, 25); // worker queue, marker read or log
    CHECK(watch.Outstanding());
    CHECK_FALSE(watch.Late(NowNs()));
    for (int i = 0; i < 10; ++i)
    {
        call.Device()([&] { clock.Advance(watch, 3); });
        clock.Advance(watch, 21);
    }
    CHECK(watch.Late(NowNs())); // cumulative driver time exceeded the setup budget
    CHECK_FALSE(watch.Hung(NowNs())); // every individual call returned
    call.Finish();
    Call submit(watch);
    submit.Device()([&] {
        const auto picture = watch.Submitted(NowNs());
        clock.Advance(watch, 2);
        {
            Driver::Callback callback;
            watch.Answered(picture, NowNs(), true);
            clock.Advance(watch, 25); // copying on the synchronous callback stack
            CHECK_FALSE(watch.Late(NowNs()));
            CHECK(watch.Undecided(NowNs()));
        }
        clock.Advance(watch, 17); // driver still has not returned
        CHECK_FALSE(watch.Hung(NowNs()));
        awake += 100 * kMs; // threshold between watcher polls, caught on return
    });
    CHECK(watch.OpensNoMore());
    CHECK(watch.TakeChange() == Watch::Change::Hung);
    CHECK(watch.HoldLeftNs(NowNs()) > 0);
    submit.Finish();
    CHECK_FALSE(watch.Outstanding());
    CHECK(watch.TakeChange() == Watch::Change::Over);
}

TEST_CASE("A sleep restarts the full wait for both promises and calls", "[guests5]")
{
    const int before = GENERATE(0, 14, 19);
    const bool submit = GENERATE(false, true);
    GuestClock clock;
    Watch watch({}, SleptNs);
    auto stall = [&] {
        clock.Advance(watch, before);
        asleep += 8LL * 3600 * 1000 * kMs;
        CHECK_FALSE(watch.Hung(NowNs()));
        CHECK_FALSE(watch.Late(NowNs()));
        clock.Advance(watch, 19);
        CHECK_FALSE(watch.Hung(NowNs()));
        clock.Advance(watch, 1);
        CHECK(watch.Hung(NowNs()));
        CHECK(watch.TakeChange() == Watch::Change::Hung);
    };
    if (submit)
    {
        Call call(watch);
        call.Device()(stall);
    }
    else
    {
        const auto picture = watch.Submitted(NowNs());
        stall();
        watch.Answered(picture, NowNs(), true);
    }
}
