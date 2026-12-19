// SPDX-License-Identifier: MPL-2.0
// Sample phase (SamplePhase.h): the Mac's reports, the client's plan, and both together against a simulated headset
// whose frame grid the real phase lock keeps, with two clocks that drift, a cable with jitter, and late wake-ups.

#include <catch2/catch_test_macros.hpp>

#include "PhaseLock.h"

#include <SamplePhase.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <numeric>
#include <random>
#include <vector>

using oxr::protocol::SamplePhase;
using oxr::sample_phase::PoseRead;
using oxr::sample_phase::Reporter;
using oxr::sample_phase::Scheduler;
using oxr::sample_phase::SchedulerSettings;

namespace
{

constexpr int64_t kPeriod90 = 11'111'111;
constexpr int64_t kPeriod120 = 8'333'333;

SamplePhase MakeReport(int64_t sampleId, int64_t readAfterArrivalNs, int64_t marginNs = 300'000,
                       int64_t periodNs = kPeriod120)
{
    SamplePhase report;
    report.sampleId = sampleId;
    report.readAfterArrivalNs = static_cast<int32_t>(readAfterArrivalNs);
    report.marginNs = static_cast<int32_t>(marginNs);
    report.framePeriodNs = static_cast<uint32_t>(periodNs);
    return report;
}

// A client that has sent ids 1..n, one per period at the anchor + sentAfterAnchorNs, the anchors kPeriod120 apart.
Scheduler SentSamples(int n, int64_t sentAfterAnchorNs, SchedulerSettings settings = {})
{
    Scheduler scheduler(settings);
    for (int id = 1; id <= n; ++id)
    {
        const int64_t anchor = 1'000'000'000 + id * kPeriod120;
        scheduler.NoteSent(id, anchor + sentAfterAnchorNs, anchor, anchor, false);
    }
    return scheduler;
}

double Mean(const std::vector<int64_t>& v)
{
    return v.empty() ? NAN : static_cast<double>(std::accumulate(v.begin(), v.end(), int64_t{0})) / static_cast<double>(v.size());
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

} // namespace

TEST_CASE("Sample phase goes only to a client that asks, with the setting on", "[sample-phase]")
{
    using oxr::sample_phase::ClientAsks;
    using oxr::sample_phase::SendsReports;
    // A client of today asks for everything it knows, this lab bit not included.
    const uint32_t today = oxr::protocol::CLIENT_CAPABILITY_FOVEATED_ENCODING |
                           oxr::protocol::CLIENT_CAPABILITY_FOVEATION_EYE_CENTER |
                           oxr::protocol::CLIENT_CAPABILITY_CLIENT_UPSCALING |
                           oxr::protocol::CLIENT_CAPABILITY_STREAM_RECONFIGURE |
                           oxr::protocol::CLIENT_CAPABILITY_CONTROL_REPLIES;
    CHECK_FALSE(ClientAsks(today));
    CHECK_FALSE(ClientAsks(0));
    CHECK(ClientAsks(today | oxr::protocol::CLIENT_CAPABILITY_LAB_SAMPLE_PHASE));
    CHECK_FALSE(SendsReports(true, ClientAsks(today)));  // an old client gets nothing new
    CHECK_FALSE(SendsReports(false, true));              // the setting is off by default
    CHECK(SendsReports(true, true));
    // The lab bit is not one of the upstream sequence, which ends at 0x1000 today.
    CHECK((oxr::protocol::CLIENT_CAPABILITY_LAB_SAMPLE_PHASE & 0x0000ffffu) == 0);
}

TEST_CASE("Sample phase: a client without reports keeps its even spacing", "[sample-phase]")
{
    // An old Mac, or sample_phase off: the client plans as before, at a third and two thirds of the refresh.
    Scheduler scheduler = SentSamples(40, 100'000);
    int64_t offsets[2] = {};
    CHECK_FALSE(scheduler.Plan(kPeriod120, 2'000'000'000, 3, offsets));
    CHECK(offsets[0] == kPeriod120 / 3);
    CHECK(offsets[1] == 2 * kPeriod120 / 3);
    int64_t four[3] = {};
    CHECK_FALSE(scheduler.Plan(kPeriod90, 2'000'000'000, 4, four));
    CHECK(four[0] == kPeriod90 / 4);
    CHECK(four[2] == 3 * kPeriod90 / 4);
}

TEST_CASE("Sample phase reports once per frame, and only what says something", "[sample-phase]")
{
    Reporter reporter;
    SamplePhase report;
    PoseRead read{1000, 77, 5'000'000, 6'200'000};
    REQUIRE(reporter.OnPoseRead(read, kPeriod120, 300'000, &report));
    CHECK(report.type == oxr::protocol::ControlType::SamplePhase);
    CHECK(report.version == 1);
    CHECK(report.sequence == 0);
    CHECK(report.sampleId == 77);
    CHECK(report.readAfterArrivalNs == 1'200'000);
    CHECK(report.marginNs == 300'000);
    CHECK(report.framePeriodNs == kPeriod120);
    // A second xrLocateViews of the same frame: the first read counts.
    read.readNs = 6'400'000;
    CHECK_FALSE(reporter.OnPoseRead(read, kPeriod120, 300'000, &report));
    // The next frame.
    read.displayTime = 2000;
    REQUIRE(reporter.OnPoseRead(read, kPeriod120, 300'000, &report));
    CHECK(report.sequence == 1);
    // No sample yet, a read before the arrival, a stalled stream, or a margin out of range: nothing.
    CHECK_FALSE(reporter.OnPoseRead({3000, 0, 5'000'000, 6'000'000}, kPeriod120, 300'000, &report));
    CHECK_FALSE(reporter.OnPoseRead({4000, 78, 6'000'001, 6'000'000}, kPeriod120, 300'000, &report));
    CHECK_FALSE(reporter.OnPoseRead({5000, 78, 1'000'000, 1'000'000 + 4 * kPeriod120 + 1}, kPeriod120, 300'000, &report));
    CHECK_FALSE(reporter.OnPoseRead({6000, 78, 5'000'000, 6'000'000}, kPeriod120, kPeriod120 / 2 + 1, &report));
    CHECK_FALSE(reporter.OnPoseRead({7000, 78, 5'000'000, 6'000'000}, 0, 300'000, &report));
    REQUIRE(reporter.OnPoseRead({8000, 78, 5'000'000, 5'000'000}, kPeriod120, 0, &report));
    CHECK(report.sequence == 2);
    // A new connection starts the sequence again, and its first frame counts even with the same display time.
    reporter.Reset();
    REQUIRE(reporter.OnPoseRead({8000, 79, 5'000'000, 5'100'000}, kPeriod120, 300'000, &report));
    CHECK(report.sequence == 0);
}

TEST_CASE("Sample phase puts a sample where it arrives a margin before the read", "[sample-phase]")
{
    // Every sample went 0.1 ms after its anchor; the Mac read each 2 ms after the arrival of such a sample, and wants
    // 0.3 ms: a sample should go 0.1 + 2 - 0.3 = 1.8 ms after the anchor.
    Scheduler scheduler = SentSamples(40, 100'000);
    const int64_t now = 2'000'000'000;
    for (int id = 10; id < 17; ++id)
    {
        REQUIRE(scheduler.OnReport(MakeReport(id, 2'000'000), kPeriod120, now));
    }
    int64_t offsets[2] = {};
    CHECK(scheduler.PhaseNs(kPeriod120, now) == -1); // 7 reports: not yet
    CHECK_FALSE(scheduler.Plan(kPeriod120, now, 3, offsets));
    REQUIRE(scheduler.OnReport(MakeReport(17, 2'000'000), kPeriod120, now));
    CHECK(scheduler.PhaseNs(kPeriod120, now) == 1'800'000);
    REQUIRE(scheduler.Plan(kPeriod120, now, 3, offsets));
    // The backup 1 ms before it.
    CHECK(offsets[0] == 800'000);
    CHECK(offsets[1] == 1'800'000);
    // Nearer the frame loop's sample there is no room for a backup: the frame loop's sample is the backup, and the
    // other extra goes into the larger gap.
    for (int id = 18; id < 40; ++id)
    {
        REQUIRE(scheduler.OnReport(MakeReport(id, 1'000'000), kPeriod120, now));
    }
    REQUIRE(scheduler.Plan(kPeriod120, now, 3, offsets));
    CHECK(offsets[0] == 800'000);
    CHECK(offsets[1] == 800'000 + (kPeriod120 - 800'000) / 2);

    // Later in the refresh, the backup goes 1 ms before the phased sample.
    for (int id = 1; id < 40; ++id)
    {
        REQUIRE(scheduler.OnReport(MakeReport(id, 6'000'000), kPeriod120, now));
    }
    REQUIRE(scheduler.Plan(kPeriod120, now, 3, offsets));
    CHECK(offsets[1] == 5'800'000);
    CHECK(offsets[0] == 4'800'000);
    // Two samples per refresh: the phased one only. Four: two backups.
    int64_t one[1] = {};
    REQUIRE(scheduler.Plan(kPeriod120, now, 2, one));
    CHECK(one[0] == 5'800'000);
    int64_t three[3] = {};
    REQUIRE(scheduler.Plan(kPeriod120, now, 4, three));
    CHECK(three[0] == 3'800'000);
    CHECK(three[1] == 4'800'000);
    CHECK(three[2] == 5'800'000);

    // Stale: back to even spacing.
    CHECK_FALSE(scheduler.Plan(kPeriod120, now + 500'000'001, 3, offsets));
    CHECK(offsets[0] == kPeriod120 / 3);
    // A new connection forgets everything.
    scheduler.Reset();
    CHECK(scheduler.PhaseNs(kPeriod120, now) == -1);
}

TEST_CASE("Sample phase takes the median of phases on both sides of the anchor", "[sample-phase]")
{
    // Phases just before and just after the anchor (0) are near each other: their median is near 0, not half a period.
    Scheduler scheduler = SentSamples(40, 0);
    const int64_t now = 2'000'000'000;
    const int64_t margin = 300'000;
    for (int id = 1; id <= 31; ++id)
    {
        const int64_t phase = (id % 2 == 0 ? 1 : -1) * (id * 10'000); // -310 .. +300 us around the anchor
        REQUIRE(scheduler.OnReport(MakeReport(id, kPeriod120 + phase + margin, margin), kPeriod120, now));
    }
    const int64_t phase = scheduler.PhaseNs(kPeriod120, now);
    const int64_t distance = std::min(phase, kPeriod120 - phase);
    CHECK(distance <= 20'000);
    // Too close to the frame loop's sample: the phased sample goes as late as allowed in the refresh.
    int64_t offsets[2] = {};
    REQUIRE(scheduler.Plan(kPeriod120, now, 3, offsets));
    CHECK(offsets[1] == kPeriod120 - 300'000);
    CHECK(offsets[0] == kPeriod120 - 1'300'000);
}

TEST_CASE("Sample phase leaves out reports it cannot use", "[sample-phase]")
{
    Scheduler scheduler = SentSamples(300, 0);
    const int64_t now = 2'000'000'000;
    // Unknown samples: never sent, or pushed out of the history by 256 newer ones.
    CHECK_FALSE(scheduler.OnReport(MakeReport(1000, 1'000'000), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(44, 1'000'000), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(0, 1'000'000), kPeriod120, now));
    CHECK(scheduler.Stats().reportsUnknownSample == 3);
    // Another frame period (a Mac at 90 Hz, the display at 120), bad times, an unknown version.
    CHECK_FALSE(scheduler.OnReport(MakeReport(100, 1'000'000, 300'000, kPeriod90), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(100, -1), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(100, 4 * kPeriod120 + 1), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(100, 1'000'000, -1), kPeriod120, now));
    CHECK_FALSE(scheduler.OnReport(MakeReport(100, 1'000'000, kPeriod120 / 2 + 1), kPeriod120, now));
    SamplePhase unversioned = MakeReport(100, 1'000'000);
    unversioned.version = 0;
    CHECK_FALSE(scheduler.OnReport(unversioned, kPeriod120, now));
    CHECK(scheduler.Stats().reportsRefused == 6);
    CHECK(scheduler.Stats().reportsUsed == 0);
    // A Mac frame period within half a percent counts (1e9 / 120 against the display's 8333333).
    CHECK(scheduler.OnReport(MakeReport(100, 1'000'000, 300'000, 8'333'340), kPeriod120, now));
    // The display changes its rate: the old phases go.
    for (int id = 101; id < 110; ++id)
    {
        REQUIRE(scheduler.OnReport(MakeReport(id, 1'000'000), kPeriod120, now));
    }
    CHECK(scheduler.PhaseNs(kPeriod120, now) >= 0);
    REQUIRE(scheduler.OnReport(MakeReport(110, 1'000'000, 300'000, kPeriod90), kPeriod90, now));
    CHECK(scheduler.PhaseNs(kPeriod120, now) == -1);
    CHECK(scheduler.PhaseNs(kPeriod90, now) == -1); // one report of the new period is not enough
}

TEST_CASE("Sample phase plans earlier by what an extra sample takes to go out", "[sample-phase]")
{
    Scheduler scheduler = SentSamples(40, 0);
    const int64_t now = 2'000'000'000;
    // Extra samples went 250 us after they were due (late wake-up and locating them).
    for (int id = 41; id < 50; ++id)
    {
        const int64_t anchor = 1'000'000'000 + id * kPeriod120;
        scheduler.NoteSent(id, anchor + 4'250'000, anchor, anchor + 4'000'000, true);
    }
    CHECK(scheduler.SendCostNs() == 250'000);
    for (int id = 1; id < 20; ++id)
    {
        REQUIRE(scheduler.OnReport(MakeReport(id, 5'300'000), kPeriod120, now));
    }
    int64_t offsets[2] = {};
    REQUIRE(scheduler.Plan(kPeriod120, now, 3, offsets));
    CHECK(offsets[1] == 5'000'000 - 250'000);
}

// ─── Simulation ──────────────────────────────────────────────────────────────

namespace
{

struct Scenario
{
    int64_t period = kPeriod120;     // the Mac's frames and the headset's display, before the drift
    double driftPpm = 130.0;         // the headset's refresh is slower by this much on the Mac's clock (129.5 measured)
    double seconds = 60.0;
    double settleSeconds = 15.0;     // waits are counted after this (the phase lock acquires first)
    bool samplePhase = false;
    int64_t marginNs = 300'000;
    int samples = 3;                 // tracking samples per refresh
    uint32_t seed = 1;
    // Headset.
    int64_t firstQuestWake = 3'700'000;
    int64_t anchorAfterWakeNs = 300'000;  // the frame loop's sample after xrWaitFrame returns
    double anchorJitterUs = 60.0;         // normal
    int64_t frameSendNs = 100'000;        // the frame loop's sample goes this long after it was taken
    double extraLateUs = 80.0;            // the tracking thread wakes late by an exponential delay of this mean
    int64_t locateNs = 150'000;           // locating an extra sample before it goes
    // Cable up, fitted to the uplink of four USB 3 runs of 19 December 2026 (around the median: p1 -170, p5 -120,
    // p95 +210, p99 +450 us): normal plus a share with an exponential tail, plus rare spikes.
    int64_t transitNs = 400'000;
    double transitSdUs = 70.0;
    double tailShare = 0.2;
    double tailMeanUs = 150.0;
    double spikeShare = 0.003;
    double spikeMeanUs = 1500.0;
    // Reports down.
    int64_t reportDelayNs = 1'000'000;
    double reportLoss = 0.0;
    // The Mac: frame start to decoder output, its wake-up, and its pose read after the frame start.
    int64_t pipelineNs = 30'000'000;
    double pipelineJitterMs = 0.5;
    double macWakeJitterMs = 0.3;
    int64_t readAfterFrameStartNs = 250'000;
    double readJitterUs = 50.0;
    int64_t acquireAfterWakeNs = 400'000;
    int64_t timingDelayNs = 2'000'000;
};

struct Outcome
{
    std::vector<int64_t> waits;       // pose read minus arrival of the newest sample, after the settle time
    std::vector<int64_t> frameTimes;  // the Mac's frame starts
    int64_t refreshes = 0;
    int64_t repeats = 0;              // refreshes without a new picture (late frames)
    int64_t reads = 0;
    int64_t phasedRefreshes = 0;
    int64_t plannedRefreshes = 0;
    int64_t extrasDropped = 0;        // a newer refresh came before an extra sample was due
    int giveUps = 0;
};

struct Sample
{
    int64_t id;
    int64_t sent;     // Mac clock
    int64_t arrival;  // Mac clock
};

Outcome Run(const Scenario& s)
{
    Outcome out;
    // Separate streams: the pictures and the Mac's frames do not depend on the tracking, so that runs with and without
    // sample_phase have the same frames.
    std::mt19937 pipe(s.seed);
    std::mt19937 track(s.seed * 7919u + 13u);
    // One normal distribution per stream: a normal distribution keeps the second value of each pair it draws.
    std::normal_distribution<double> pipeNormal(0.0, 1.0);
    std::normal_distribution<double> unitNormal(0.0, 1.0); // the tracking stream's
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    auto exponential = [&](std::mt19937& rng, double mean) {
        return mean <= 0 ? 0.0 : std::exponential_distribution<double>(1.0 / mean)(rng);
    };

    const double scale = 1.0 + s.driftPpm * 1e-6;  // headset clock -> Mac clock
    const double questPeriod = static_cast<double>(s.period) * scale;
    const int64_t end = static_cast<int64_t>(s.seconds * 1e9);
    const int64_t settle = static_cast<int64_t>(s.settleSeconds * 1e9);
    auto questWake = [&](int64_t k) { return s.firstQuestWake + static_cast<int64_t>(std::llround(questPeriod * k)); };
    auto toQuest = [&](int64_t macNs) { return static_cast<int64_t>(std::llround(static_cast<double>(macNs) / scale)); };
    auto transit = [&]() {
        double t = static_cast<double>(s.transitNs) + unitNormal(track) * s.transitSdUs * 1e3;
        if (unit(track) < s.tailShare) t += exponential(track, s.tailMeanUs * 1e3);
        if (unit(track) < s.spikeShare) t += exponential(track, s.spikeMeanUs * 1e3);
        return static_cast<int64_t>(std::max(t, 50'000.0));
    };

    oxrsys::phase_lock::Controller controller;
    Reporter reporter;
    Scheduler scheduler;

    struct Picture
    {
        int64_t decodedAt;
        int64_t presentationTime;
    };
    std::deque<Picture> inFlight;
    std::deque<std::pair<int64_t, oxrsys::phase_lock::Report>> timings;
    std::deque<std::pair<int64_t, SamplePhase>> reports; // delivery time on the Mac's clock
    std::deque<Sample> sent;                             // by send time

    int64_t pickupIndex = 0;
    int64_t trackIndex = 0;
    uint32_t refreshesSinceShown = 0;
    int64_t deadline = 0;
    int64_t frame = 0;

    while (deadline < end)
    {
        const int64_t frameStart = deadline + static_cast<int64_t>(unit(pipe) * s.macWakeJitterMs * 1e6);

        // The headset's pick-ups up to this frame, and the FrameTiming reports of the pictures it shows.
        while (questWake(pickupIndex) + s.acquireAfterWakeNs <= frameStart)
        {
            const int64_t wake = questWake(pickupIndex);
            const int64_t acquire = wake + s.acquireAfterWakeNs;
            const Picture* newest = nullptr;
            for (const Picture& p : inFlight)
            {
                if (p.decodedAt <= acquire && (newest == nullptr || p.decodedAt > newest->decodedAt))
                {
                    newest = &p;
                }
            }
            ++refreshesSinceShown;
            const bool counted = wake >= settle;
            out.refreshes += counted ? 1 : 0;
            if (newest == nullptr)
            {
                out.repeats += counted ? 1 : 0;
            }
            else
            {
                oxrsys::phase_lock::Report report;
                report.presentationTimeNs = newest->presentationTime / 1000 * 1000;
                report.decodedBeforeWakeNs = static_cast<int64_t>(std::llround(static_cast<double>(wake - newest->decodedAt) / scale));
                report.displayPeriodNs = s.period;
                report.refreshes = refreshesSinceShown;
                refreshesSinceShown = 0;
                inFlight.erase(std::remove_if(inFlight.begin(), inFlight.end(),
                                              [&](const Picture& p) { return p.decodedAt <= acquire; }),
                               inFlight.end());
                timings.emplace_back(acquire + s.timingDelayNs, report);
            }
            ++pickupIndex;
        }
        while (!timings.empty() && timings.front().first <= frameStart)
        {
            controller.Push(timings.front().second);
            timings.pop_front();
        }
        const int64_t step = controller.OnFrame(frameStart, s.period);
        out.frameTimes.push_back(deadline);

        // The pose read of this frame.
        const int64_t read =
            frameStart + s.readAfterFrameStartNs + static_cast<int64_t>(std::fabs(unitNormal(track)) * s.readJitterUs * 1e3);

        // The headset's tracking samples up to the read: every refresh that woke before it.
        while (questWake(trackIndex) <= read)
        {
            const int64_t wake = questWake(trackIndex);
            const int64_t anchor = wake + s.anchorAfterWakeNs + static_cast<int64_t>(unitNormal(track) * s.anchorJitterUs * 1e3);
            const int64_t nextAnchor = questWake(trackIndex + 1) + s.anchorAfterWakeNs;
            const int64_t anchorQ = toQuest(anchor);
            // The reports that the client has by now.
            while (!reports.empty() && reports.front().first <= anchor)
            {
                scheduler.OnReport(reports.front().second, s.period, toQuest(reports.front().first));
                reports.pop_front();
            }
            const int64_t idBase = (trackIndex + 1) * 1000; // unique and growing, as the display times are
            const int64_t frameSent = anchor + s.frameSendNs;
            sent.push_back({idBase, frameSent, frameSent + transit()});
            scheduler.NoteSent(idBase, toQuest(frameSent), anchorQ, anchorQ, false);

            std::vector<int64_t> offsets(static_cast<size_t>(s.samples - 1));
            bool phased = false;
            if (s.samples > 1)
            {
                if (s.samplePhase)
                {
                    phased = scheduler.Plan(s.period, anchorQ, s.samples, offsets.data());
                }
                else
                {
                    for (int k = 1; k < s.samples; ++k)
                    {
                        offsets[static_cast<size_t>(k - 1)] = s.period * k / s.samples;
                    }
                }
            }
            out.plannedRefreshes += wake >= settle ? 1 : 0;
            out.phasedRefreshes += phased && wake >= settle ? 1 : 0;
            for (size_t k = 0; k < offsets.size(); ++k)
            {
                const int64_t due = anchor + static_cast<int64_t>(std::llround(static_cast<double>(offsets[k]) * scale));
                const int64_t woke = due + static_cast<int64_t>(exponential(track, s.extraLateUs * 1e3));
                if (woke >= nextAnchor)
                {
                    ++out.extrasDropped; // the next refresh came first: the series ends
                    break;
                }
                const int64_t at = woke + s.locateNs;
                sent.push_back({idBase + 1 + static_cast<int64_t>(k), at, at + transit()});
                scheduler.NoteSent(idBase + 1 + static_cast<int64_t>(k), toQuest(at), anchorQ, toQuest(due), true);
            }
            ++trackIndex;
        }
        while (!sent.empty() && sent.front().sent < read - 6 * s.period)
        {
            sent.pop_front();
        }
        const Sample* newest = nullptr;
        for (const Sample& sample : sent)
        {
            if (sample.arrival <= read && (newest == nullptr || sample.id > newest->id))
            {
                newest = &sample;
            }
        }
        if (newest != nullptr)
        {
            ++out.reads;
            if (frameStart >= settle)
            {
                out.waits.push_back(read - newest->arrival);
            }
            SamplePhase report;
            if (reporter.OnPoseRead({frame, newest->id, newest->arrival, read}, s.period, s.marginNs, &report) &&
                unit(track) >= s.reportLoss)
            {
                reports.emplace_back(read + s.reportDelayNs, report);
            }
        }

        // The picture of this frame.
        const double delay = static_cast<double>(s.pipelineNs) + pipeNormal(pipe) * s.pipelineJitterMs * 1e6;
        inFlight.push_back({frameStart + static_cast<int64_t>(delay), frameStart + 2'000'000});
        controller.NoteSent(frameStart + 2'000'000);
        deadline += s.period + step;
        ++frame;
    }
    out.giveUps = static_cast<int>(controller.GiveUps());
    return out;
}

struct Pair
{
    Outcome off;
    Outcome on;
};

Pair RunPair(Scenario s)
{
    s.samplePhase = false;
    Pair pair{Run(s), {}};
    s.samplePhase = true;
    pair.on = Run(s);
    return pair;
}

void PrintPair(const char* name, const Pair& p)
{
    std::printf("%-34s wait mean %.3f -> %.3f ms  p50 %.3f -> %.3f  p95 %.3f -> %.3f  p99 %.3f -> %.3f  "
                "phased %.3f  repeats %lld/%lld -> %lld/%lld  dropped %lld -> %lld\n",
                name, Mean(p.off.waits) / 1e6, Mean(p.on.waits) / 1e6, Quantile(p.off.waits, 0.5) / 1e6,
                Quantile(p.on.waits, 0.5) / 1e6, Quantile(p.off.waits, 0.95) / 1e6, Quantile(p.on.waits, 0.95) / 1e6,
                Quantile(p.off.waits, 0.99) / 1e6, Quantile(p.on.waits, 0.99) / 1e6,
                static_cast<double>(p.on.phasedRefreshes) / static_cast<double>(std::max<int64_t>(p.on.plannedRefreshes, 1)),
                static_cast<long long>(p.off.repeats), static_cast<long long>(p.off.refreshes),
                static_cast<long long>(p.on.repeats), static_cast<long long>(p.on.refreshes),
                static_cast<long long>(p.off.extrasDropped), static_cast<long long>(p.on.extrasDropped));
}

// The checks every simulated pair must pass: the same frames (the Mac's grid and its late frames do not depend on the
// tracking), a phase most of the time, and a mean wait near the margin, never worse than without.
void CheckPair(const Pair& p, const Scenario& s, double maxMeanOverMarginNs)
{
    REQUIRE(p.off.waits.size() > 1000);
    CHECK(p.on.frameTimes == p.off.frameTimes);
    CHECK(p.on.repeats == p.off.repeats);
    CHECK(p.on.giveUps == p.off.giveUps);
    CHECK(p.on.phasedRefreshes > 0.98 * static_cast<double>(p.on.plannedRefreshes));
    CHECK(Mean(p.on.waits) < static_cast<double>(s.marginNs) + maxMeanOverMarginNs);
    // Never worse than without (where the read happens to sit just after an evenly spaced sample, about as good).
    CHECK(Mean(p.on.waits) < Mean(p.off.waits) + 50'000);
}

} // namespace

TEST_CASE("Sample phase cuts the mean sample wait to near the margin at 120 Hz", "[sample-phase]")
{
    // Over every phase of the Mac's read against the headset's samples: the lock puts the read where the pipeline's
    // length says (the start phase does not matter), so the pipeline is lengthened in 12 steps over a period.
    std::vector<int64_t> allOff;
    std::vector<int64_t> allOn;
    for (int64_t start = 0; start < kPeriod120; start += kPeriod120 / 12)
    {
        Scenario s;
        s.pipelineNs += start;
        s.firstQuestWake = 1'000'000 + start;
        s.seed = static_cast<uint32_t>(1 + start / 1000);
        const Pair p = RunPair(s);
        INFO("start " << start << ": off " << Mean(p.off.waits) << " on " << Mean(p.on.waits) << " p99 on "
                      << Quantile(p.on.waits, 0.99) << " phased " << p.on.phasedRefreshes << "/" << p.on.plannedRefreshes);
        CheckPair(p, s, 450'000);
        allOff.insert(allOff.end(), p.off.waits.begin(), p.off.waits.end());
        allOn.insert(allOn.end(), p.on.waits.begin(), p.on.waits.end());
    }
    INFO("off mean " << Mean(allOff) << " on mean " << Mean(allOn));
    // Without: half the sample interval and the cable's spread (1.39 ms at 360 Hz). With: the margin and a little.
    CHECK(Mean(allOff) > 1.2e6);
    CHECK(Mean(allOff) < 1.6e6);
    CHECK(Mean(allOn) < 0.65e6);
    // The tail: a miss costs the backup's millisecond, less than the old worst case of a whole sample interval.
    CHECK(Quantile(allOn, 0.99) < Quantile(allOff, 0.99));
}

TEST_CASE("Sample phase at 90 Hz, with four samples, and with lost reports", "[sample-phase]")
{
    {
        Scenario s;
        s.period = kPeriod90;
        s.firstQuestWake = 6'000'000;
        const Pair p = RunPair(s);
        CheckPair(p, s, 450'000);
    }
    {
        Scenario s;
        s.samples = 4;
        s.firstQuestWake = 2'000'000;
        const Pair p = RunPair(s);
        CheckPair(p, s, 450'000);
    }
    {
        // Half the reports lost: the median needs fewer, the plan holds.
        Scenario s;
        s.reportLoss = 0.5;
        s.firstQuestWake = 5'000'000;
        const Pair p = RunPair(s);
        CheckPair(p, s, 450'000);
    }
}

TEST_CASE("Sample phase follows a drift of the clocks both ways", "[sample-phase]")
{
    for (double ppm : {-200.0, 0.0, 200.0})
    {
        Scenario s;
        s.driftPpm = ppm;
        s.seconds = 120.0;
        s.firstQuestWake = 4'200'000;
        const Pair p = RunPair(s);
        INFO("drift " << ppm << ": off " << Mean(p.off.waits) << " on " << Mean(p.on.waits));
        CheckPair(p, s, 450'000);
    }
}

TEST_CASE("Sample phase with a noisy cable keeps its gain and its tail", "[sample-phase]")
{
    // Twice the jitter of the measured cable, and the tracking thread waking late by 0.2 ms on average.
    Scenario s;
    s.transitSdUs = 140.0;
    s.tailShare = 0.3;
    s.tailMeanUs = 300.0;
    s.extraLateUs = 200.0;
    s.firstQuestWake = 2'500'000;
    const Pair p = RunPair(s);
    INFO("off " << Mean(p.off.waits) << " on " << Mean(p.on.waits) << " p99 off " << Quantile(p.off.waits, 0.99)
                << " on " << Quantile(p.on.waits, 0.99));
    CheckPair(p, s, 800'000);
    CHECK(Quantile(p.on.waits, 0.99) < Quantile(p.off.waits, 0.99) + 0.5e6);
}

TEST_CASE("Sample phase without reports changes nothing", "[sample-phase]")
{
    // An old Mac: the client with the lab word plans evenly, so its samples are those of a client without it.
    Scenario s;
    s.reportLoss = 1.0;
    s.firstQuestWake = 3'000'000;
    const Pair p = RunPair(s);
    CHECK(p.on.phasedRefreshes == 0);
    CHECK(p.on.frameTimes == p.off.frameTimes);
    CHECK(p.on.waits == p.off.waits);
}

TEST_CASE("Sample phase figures", "[.][sample-phase-report]")
{
    for (int64_t period : {kPeriod90, kPeriod120})
    {
        for (int64_t margin : {0LL, 150'000LL, 300'000LL, 500'000LL})
        {
            std::vector<int64_t> off;
            std::vector<int64_t> on;
            int64_t repeatsOff = 0;
            int64_t repeatsOn = 0;
            int64_t refreshes = 0;
            for (int64_t start = 0; start < period; start += period / 12)
            {
                Scenario s;
                s.period = period;
                s.marginNs = margin;
                s.pipelineNs += start;
                s.firstQuestWake = 1'000'000 + start;
                s.seed = static_cast<uint32_t>(1 + start / 1000);
                const Pair p = RunPair(s);
                off.insert(off.end(), p.off.waits.begin(), p.off.waits.end());
                on.insert(on.end(), p.on.waits.begin(), p.on.waits.end());
                repeatsOff += p.off.repeats;
                repeatsOn += p.on.repeats;
                refreshes += p.on.refreshes;
            }
            std::printf("%3lld Hz margin %3lld us: wait mean %.3f -> %.3f ms  p50 %.3f -> %.3f  p95 %.3f -> %.3f  "
                        "p99 %.3f -> %.3f  repeats %lld -> %lld of %lld\n",
                        static_cast<long long>(1'000'000'000 / period), static_cast<long long>(margin / 1000),
                        Mean(off) / 1e6, Mean(on) / 1e6, Quantile(off, 0.5) / 1e6, Quantile(on, 0.5) / 1e6,
                        Quantile(off, 0.95) / 1e6, Quantile(on, 0.95) / 1e6, Quantile(off, 0.99) / 1e6,
                        Quantile(on, 0.99) / 1e6, static_cast<long long>(repeatsOff), static_cast<long long>(repeatsOn),
                        static_cast<long long>(refreshes));
        }
    }
    Scenario noisy;
    noisy.transitSdUs = 140.0;
    noisy.tailShare = 0.3;
    noisy.tailMeanUs = 300.0;
    noisy.extraLateUs = 200.0;
    PrintPair("noisy cable, 120 Hz", RunPair(noisy));
    Scenario drift;
    drift.driftPpm = -200.0;
    drift.seconds = 120.0;
    PrintPair("-200 ppm, 120 Hz", RunPair(drift));
}
