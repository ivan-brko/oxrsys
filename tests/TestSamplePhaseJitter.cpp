// SPDX-License-Identifier: MPL-2.0
// Sample phase (SamplePhase.h) with the display period that a Quest reports: xrWaitFrame's predictedDisplayPeriod
// differs by a few hundred ns from frame to frame, and the client hands it to the Scheduler with every report and plan.
// Such a period is the same refresh rate; only another rate (72 at the start, 90 <-> 120) makes the phases of no use.

#include <catch2/catch_test_macros.hpp>

#include <SamplePhase.h>

#include <array>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <vector>

using oxr::protocol::SamplePhase;
using oxr::sample_phase::Scheduler;

namespace
{

constexpr int64_t kPeriod72 = 13'888'889;
constexpr int64_t kPeriod90 = 11'111'111;
constexpr int64_t kPeriod120 = 8'333'333;
constexpr int64_t kMargin = 300'000;

// The first 240 predictedDisplayPeriod values (display_period_ns of the lab records) of a headset run at 120 Hz (bench
// run B1, 20 December 2026), in order: six at 72 Hz before the switch, then 234 at 120 Hz with 171 different values
// from 8 333 907 to 8 334 580 ns, never three equal in a row.
constexpr std::array<int64_t, 240> kQuestPeriods = {
    13'887'957, 13'888'157, 13'888'157, 13'888'038, 13'887'907, 13'887'895, 8'333'907, 8'333'907,
    8'334'054, 8'334'054, 8'334'111, 8'334'161, 8'334'050, 8'334'169, 8'334'147, 8'334'062,
    8'334'297, 8'334'171, 8'334'359, 8'334'327, 8'334'364, 8'334'210, 8'334'185, 8'334'193,
    8'334'362, 8'334'362, 8'334'515, 8'334'267, 8'334'411, 8'334'372, 8'334'402, 8'334'323,
    8'334'258, 8'334'449, 8'334'528, 8'334'442, 8'334'524, 8'334'527, 8'334'460, 8'334'349,
    8'334'442, 8'334'514, 8'334'475, 8'334'304, 8'334'407, 8'334'288, 8'334'469, 8'334'402,
    8'334'436, 8'334'304, 8'334'531, 8'334'486, 8'334'473, 8'334'270, 8'334'265, 8'334'262,
    8'334'297, 8'334'297, 8'334'507, 8'334'532, 8'334'510, 8'334'375, 8'334'336, 8'334'310,
    8'334'428, 8'334'505, 8'334'333, 8'334'283, 8'334'299, 8'334'347, 8'334'429, 8'334'311,
    8'334'400, 8'334'462, 8'334'320, 8'334'511, 8'334'436, 8'334'418, 8'334'424, 8'334'367,
    8'334'303, 8'334'446, 8'334'503, 8'334'473, 8'334'532, 8'334'526, 8'334'354, 8'334'282,
    8'334'537, 8'334'279, 8'334'509, 8'334'478, 8'334'328, 8'334'344, 8'334'300, 8'334'474,
    8'334'284, 8'334'507, 8'334'293, 8'334'510, 8'334'553, 8'334'356, 8'334'404, 8'334'486,
    8'334'287, 8'334'406, 8'334'527, 8'334'278, 8'334'457, 8'334'355, 8'334'531, 8'334'381,
    8'334'569, 8'334'437, 8'334'325, 8'334'550, 8'334'484, 8'334'525, 8'334'298, 8'334'131,
    8'334'334, 8'334'542, 8'334'429, 8'334'290, 8'334'553, 8'334'484, 8'334'329, 8'334'429,
    8'334'375, 8'334'414, 8'334'313, 8'334'306, 8'334'411, 8'334'580, 8'334'361, 8'334'351,
    8'334'464, 8'334'562, 8'334'286, 8'334'574, 8'334'514, 8'334'480, 8'334'452, 8'334'275,
    8'334'266, 8'334'340, 8'334'497, 8'334'334, 8'334'408, 8'334'370, 8'334'547, 8'334'361,
    8'334'351, 8'334'506, 8'334'497, 8'334'515, 8'334'472, 8'334'320, 8'334'476, 8'334'273,
    8'334'484, 8'334'434, 8'334'286, 8'334'316, 8'334'510, 8'334'519, 8'334'452, 8'334'446,
    8'334'486, 8'334'314, 8'334'470, 8'334'365, 8'334'309, 8'334'501, 8'334'366, 8'334'367,
    8'334'326, 8'334'274, 8'334'422, 8'334'334, 8'334'463, 8'334'496, 8'334'330, 8'334'320,
    8'334'477, 8'334'487, 8'334'537, 8'334'373, 8'334'369, 8'334'402, 8'334'339, 8'334'485,
    8'334'399, 8'334'266, 8'334'457, 8'334'416, 8'334'571, 8'334'397, 8'334'383, 8'334'517,
    8'334'496, 8'334'371, 8'334'287, 8'334'294, 8'334'469, 8'334'501, 8'334'447, 8'334'302,
    8'334'435, 8'334'530, 8'334'318, 8'334'310, 8'334'447, 8'334'361, 8'334'539, 8'334'446,
    8'334'348, 8'334'436, 8'334'342, 8'334'437, 8'334'425, 8'334'408, 8'334'366, 8'334'517,
    8'334'458, 8'334'303, 8'334'391, 8'334'485, 8'334'452, 8'334'371, 8'334'285, 8'334'475,
    8'334'451, 8'334'346, 8'334'340, 8'334'419, 8'334'394, 8'334'314, 8'334'401, 8'334'458,
};

// A client that sends the frame loop's sample of each refresh at its anchor, and a Mac whose read comes readAfterNs
// after that sample's arrival: the client should send phaseNs = readAfterNs - margin after the anchor. Each refresh:
// note the sample, take the report with the client's display period of now, plan.
struct Loop
{
    Scheduler scheduler;
    int64_t nowNs = 1'000'000'000;
    int64_t id = 0;

    // True when the refresh was phased.
    bool Refresh(int64_t displayPeriodNs, int64_t macPeriodNs, int64_t readAfterNs, int64_t* offsets)
    {
        ++id;
        nowNs += displayPeriodNs;
        scheduler.NoteSent(id, nowNs, nowNs, nowNs, false);
        SamplePhase report;
        report.sampleId = id;
        report.readAfterArrivalNs = static_cast<int32_t>(readAfterNs);
        report.marginNs = static_cast<int32_t>(kMargin);
        report.framePeriodNs = static_cast<uint32_t>(macPeriodNs);
        scheduler.OnReport(report, displayPeriodNs, nowNs);
        return scheduler.Plan(displayPeriodNs, nowNs, 3, offsets);
    }
};

} // namespace

TEST_CASE("Sample phase: a Quest's display period, a few hundred ns different each refresh, is one rate", "[sample-phase]")
{
    // The Mac at 120 Hz; the phase it wants is 2 ms after the anchor.
    Loop loop;
    int64_t offsets[2] = {};
    int phased = 0;
    int firstPhased = -1;
    for (size_t k = 0; k < kQuestPeriods.size(); ++k)
    {
        if (loop.Refresh(kQuestPeriods[k], kPeriod120, 2'000'000 + kMargin, offsets))
        {
            ++phased;
            firstPhased = firstPhased < 0 ? static_cast<int>(k) : firstPhased;
            CHECK(offsets[1] == 2'000'000);
            CHECK(offsets[0] == 1'000'000);
        }
    }
    // The six 72 Hz reports are refused (the Mac's period differs); from the 8th report at 120 Hz on, every refresh is
    // phased.
    CHECK(loop.scheduler.Stats().reportsRefused == 6);
    CHECK(loop.scheduler.Stats().reportsUsed == kQuestPeriods.size() - 6);
    CHECK(firstPhased == 6 + 7);
    CHECK(phased == static_cast<int>(kQuestPeriods.size()) - 13);
    CHECK(loop.scheduler.PhaseNs(kQuestPeriods.back(), loop.nowNs) == 2'000'000);
    // Asked with another value of the same rate, or the nominal one: the same phase.
    CHECK(loop.scheduler.PhaseNs(8'334'580, loop.nowNs) == 2'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == 2'000'000);
}

TEST_CASE("Sample phase: random jitter of the display period up to 1 us keeps the phase, at 90 and 120 Hz", "[sample-phase]")
{
    for (const int64_t period : {kPeriod90, kPeriod120})
    {
        std::mt19937 random(7);
        std::uniform_int_distribution<int64_t> jitter(-1'000, 1'000);
        Loop loop;
        int64_t offsets[2] = {};
        int phased = 0;
        for (int k = 0; k < 600; ++k)
        {
            phased += loop.Refresh(period + jitter(random), period, 5'000'000 + kMargin, offsets) ? 1 : 0;
        }
        CHECK(phased == 600 - 7);
        CHECK(offsets[1] == 5'000'000);
        CHECK(loop.scheduler.PhaseNs(period + jitter(random), loop.nowNs) == 5'000'000);
    }
}

TEST_CASE("Sample phase: another refresh rate still starts the phases again, with a jittered period", "[sample-phase]")
{
    std::mt19937 random(11);
    std::uniform_int_distribution<int64_t> jitter(-500, 500);
    Loop loop;
    int64_t offsets[2] = {};
    // 72 Hz at the start, the Mac already at 72 Hz too: phased after 8 reports.
    for (int k = 0; k < 30; ++k)
    {
        loop.Refresh(kPeriod72 + jitter(random), kPeriod72, 3'000'000 + kMargin, offsets);
    }
    REQUIRE(loop.scheduler.PhaseNs(kPeriod72, loop.nowNs) == 3'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == -1);

    // 72 -> 120 Hz, the Mac's read now 2 ms after the anchor: no phase until 8 reports of 120 Hz, none of 72 Hz kept.
    for (int k = 1; k <= 7; ++k)
    {
        CHECK_FALSE(loop.Refresh(kPeriod120 + jitter(random), kPeriod120, 2'000'000 + kMargin, offsets));
        CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == -1);
    }
    CHECK(loop.Refresh(kPeriod120 + jitter(random), kPeriod120, 2'000'000 + kMargin, offsets));
    CHECK(loop.scheduler.PhaseNs(kPeriod120 + jitter(random), loop.nowNs) == 2'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod72, loop.nowNs) == -1);
    CHECK(loop.scheduler.PhaseNs(kPeriod90, loop.nowNs) == -1);

    // 120 -> 90 Hz: the phases of 120 Hz are gone at once.
    for (int k = 1; k <= 7; ++k)
    {
        CHECK_FALSE(loop.Refresh(kPeriod90 + jitter(random), kPeriod90, 4'000'000 + kMargin, offsets));
    }
    CHECK(loop.Refresh(kPeriod90 + jitter(random), kPeriod90, 4'000'000 + kMargin, offsets));
    CHECK(loop.scheduler.PhaseNs(kPeriod90, loop.nowNs) == 4'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == -1);

    // 90 -> 120 Hz again: the same.
    for (int k = 1; k <= 7; ++k)
    {
        CHECK_FALSE(loop.Refresh(kPeriod120 + jitter(random), kPeriod120, 1'500'000 + kMargin, offsets));
    }
    CHECK(loop.Refresh(kPeriod120 + jitter(random), kPeriod120, 1'500'000 + kMargin, offsets));
    CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == 1'500'000);
}

TEST_CASE("Sample phase: a display period more than the tolerance away is another rate", "[sample-phase]")
{
    // periodTolerance 0.5 %: 8 333 333 +- 41 666 ns is the same rate, 1 % away is not.
    Loop loop;
    int64_t offsets[2] = {};
    for (int k = 0; k < 10; ++k)
    {
        loop.Refresh(kPeriod120, kPeriod120, 2'000'000 + kMargin, offsets);
    }
    REQUIRE(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == 2'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120 + 41'000, loop.nowNs) == 2'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120 - 41'000, loop.nowNs) == 2'000'000);
    CHECK(loop.scheduler.PhaseNs(kPeriod120 + 83'333, loop.nowNs) == -1);
    CHECK(loop.scheduler.PhaseNs(kPeriod120 - 83'333, loop.nowNs) == -1);
    // A report with such a period starts the phases again (the Mac's period is within its tolerance of it).
    loop.Refresh(kPeriod120 + 83'333, kPeriod120 + 83'333, 2'000'000 + kMargin, offsets);
    CHECK(loop.scheduler.PhaseNs(kPeriod120, loop.nowNs) == -1);
    CHECK(loop.scheduler.PhaseNs(kPeriod120 + 83'333, loop.nowNs) == -1);
}
