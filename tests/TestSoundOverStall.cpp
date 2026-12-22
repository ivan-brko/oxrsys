// SPDX-License-Identifier: MPL-2.0
// headset_audio together with the frame grid over a stall of the app (phase_sync_keep_over_stall). Both have tests of
// their own (TestHeadsetAudio.cpp, TestFrameGrid.cpp); here they run side by side, in real time.

#include <catch2/catch_test_macros.hpp>

#include "FrameGrid.h"
#include "PhaseLock.h"
#include "PhaseLockConfig.h"
#include "SoundTestSupport.h"

#include <chrono>
#include <thread>

using oxrsys::frame_grid::Next;
using oxrsys::frame_grid::Pacer;
using oxrsys::frame_grid::TimePoint;
using sound_test::Clock;

TEST_CASE("A stall of the app costs the sound nothing, and the sound costs the grid nothing", "[audio][frame-grid][stall]")
{
    constexpr std::chrono::nanoseconds kPeriod(11'111'111); // 90 Hz
    constexpr int kStallFrame = 45, kFrames = 110;
    for (const bool keep : {false, true})
    // A scene that loads holds the thread that draws; what stops the whole application holds its audio thread too.
    for (const bool soundStopsToo : {false, true})
    {
        INFO("phase_sync_keep_over_stall " << keep << ", the sound stops too " << soundStopsToo);
        ConfigValues config;
        config.phaseSync = true;
        config.phaseSyncKeepOverStall = keep;
        oxrsys::phase_lock::Controller lock(oxrsys::phase_lock::FromConfig(config));
        Pacer pacer;
        sound_test::Sound sound;

        TimePoint gridBefore, stallBegan, stallEnded, began;
        Next after;
        for (int frame = 0; frame < kFrames; ++frame)
        {
            // Session::WaitFrame.
            const TimePoint arrived = Clock::now();
            if (pacer.Waits(arrived, kPeriod))
            {
                std::this_thread::sleep_until(pacer.Deadline());
            }
            began = Clock::now();
            const Next next = pacer.Begin(arrived, began, kPeriod, config);
            pacer.Steer(lock);
            if (frame == kStallFrame)
            {
                gridBefore = pacer.Deadline();
                stallBegan = Clock::now();
                sound.Hold(soundStopsToo);
                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                sound.Hold(false);
                stallEnded = Clock::now();
            }
            else if (frame == kStallFrame + 1)
            {
                after = next;
                // Without reports from a headset the lock moves nothing: this is the grid's own doing.
                CHECK(pacer.Deadline() > began);
                if (keep)
                {
                    CHECK((pacer.Deadline() - gridBefore) % kPeriod == std::chrono::nanoseconds(0));
                }
                else
                {
                    CHECK(pacer.Deadline() == began + kPeriod);
                }
            }
        }
        const TimePoint end = Clock::now();
        const sound_test::Result heard = sound.End();

        CHECK(after.skipped == keep);
        CHECK(after.seeded == !keep);
        sound_test::CheckWhole(heard);
        // While the app stood still the sound went on (a third of it may be missing on a busy Mac), or was not there.
        const uint64_t inStall = heard.Between(stallBegan, stallEnded);
        if (soundStopsToo)
        {
            CHECK(inStall <= 2 * sound_test::Result::kBlockFrames); // handed over just before and after
        }
        else
        {
            CHECK(inStall > 48'000 * 2 / 10);
        }
        CHECK(heard.Between(stallEnded, end) > 48'000 * 3 / 10); // and it goes on afterwards
    }
}
