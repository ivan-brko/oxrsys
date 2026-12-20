// SPDX-License-Identifier: MPL-2.0
// Sample phase: a tracking sample that arrives just before the Mac reads its pose (lab option sample_phase on the
// Mac, lab word "samplephase" on the Quest client).
//
// The Quest client sends several tracking samples per refresh (three in the lab packages: the frame loop's own at once,
// the others evenly spaced after it). The Mac reads its pose at a time its own frame grid sets (phase_sync locks that
// grid to the headset's refresh), and takes the newest sample it has. That sample arrived a random part of the sample
// interval earlier (on average 1.1-1.45 ms at 360 Hz), and all of it is latency.
//
// With sample_phase the Mac tells the client, once per frame, which sample its pose read had and how long after that
// sample's arrival the read came (SamplePhase, Protocol.h). The client knows when it sent that sample, so it knows when,
// on its own clock, a sample should have gone to arrive marginNs before the read: sent + readAfterArrival - margin, if
// the cable took as long as for that sample. The cable's time cancels: no clock relation is needed, only the cable's
// jitter, which the margin covers. The client takes the median of these times over the recent reports, as a phase in
// its refresh (from the frame loop's sample of the refresh, after xrWaitFrame: the Mac's grid is locked to that wake),
// and sends one of its extra samples of each refresh at that phase. The frame loop's sample stays where it is. Any
// other extra samples go backupNs apart before the phased one, so that a phased sample that the cable delays past the
// read costs about backupNs, not the rest of the refresh; where the frame loop's sample is already that close, they go
// evenly into the larger of the two gaps that are left.
//
// Every report is a measurement of the read's phase, not a correction, so there is no loop to become unstable: once
// the phased sample is the one the read takes, its reports say the same phase again. Without fresh reports (an old
// Mac, sample_phase off, reports lost for staleNs) the client falls back to the even spacing of before.
//
// Header only and without platform calls, so that the Mac's tests can simulate both sides together.

#pragma once

#include "Protocol.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace oxr::sample_phase
{

// ─── Mac ─────────────────────────────────────────────────────────────────────

// Reports go only to a client that asks for them, and only with the Mac's setting on: an old client gets nothing new,
// and an old Mac ignores the capability, so the client keeps its even spacing.
inline bool ClientAsks(uint32_t clientCapabilities)
{
    return (clientCapabilities & protocol::CLIENT_CAPABILITY_LAB_SAMPLE_PHASE) != 0;
}

inline bool SendsReports(bool setting, bool clientAsks)
{
    return setting && clientAsks;
}

// One pose read of the Mac: the frame's display time (xrLocateViews), the newest sample that the read had (its id, when
// it arrived) and when the read was. Mac clock, except the ids.
struct PoseRead
{
    int64_t displayTime = 0;
    int64_t sampleId = 0;
    int64_t receivedNs = 0;
    int64_t readNs = 0;
};

// A report for the first pose read of each frame. An application that calls xrLocateViews more than once per frame
// draws with one of these reads; the first is the earliest, so a sample in time for it is in time for the others.
class Reporter
{
public:
    // False when this read gets no report: another read of a frame that had one, no sample, or a sample older than
    // maxAgePeriods (the stream stalled: its phase says nothing).
    bool OnPoseRead(const PoseRead& read, int64_t framePeriodNs, int64_t marginNs, protocol::SamplePhase* out)
    {
        if (read.displayTime == lastDisplayTime_ && hasLast_)
        {
            return false;
        }
        lastDisplayTime_ = read.displayTime;
        hasLast_ = true;
        const int64_t age = read.readNs - read.receivedNs;
        if (read.sampleId == 0 || read.receivedNs <= 0 || framePeriodNs <= 0 || age < 0 ||
            age > kMaxAgePeriods * framePeriodNs || marginNs < 0 || marginNs > framePeriodNs / 2)
        {
            return false;
        }
        protocol::SamplePhase report;
        report.sequence = sequence_++;
        report.sampleId = read.sampleId;
        report.readAfterArrivalNs = static_cast<int32_t>(age);
        report.marginNs = static_cast<int32_t>(marginNs);
        report.framePeriodNs = static_cast<uint32_t>(framePeriodNs);
        *out = report;
        return true;
    }

    // A new connection: the sequence starts again.
    void Reset()
    {
        hasLast_ = false;
        lastDisplayTime_ = 0;
        sequence_ = 0;
    }

    static constexpr int64_t kMaxAgePeriods = 4;

private:
    int64_t lastDisplayTime_ = 0;
    bool hasLast_ = false;
    uint32_t sequence_ = 0;
};

// ─── Client ──────────────────────────────────────────────────────────────────

struct SchedulerSettings
{
    size_t window = 31;               // reports in the median (a quarter of a second at 120 Hz)
    size_t minReports = 8;            // before the first phased refresh
    int64_t staleNs = 500'000'000;    // even spacing again when the newest report is older
    int64_t minGapNs = 300'000;       // the phased sample keeps this far from both ends of the refresh
    int64_t backupNs = 1'000'000;     // the other extra samples go this far apart before the phased one
    double periodTolerance = 0.005;   // relative difference of the Mac's frame period and the display period, and of
                                      // display periods that count as the same refresh rate
    size_t costWindow = 31;           // extra samples in the median of their send cost (due -> sent)
};

struct SchedulerStats
{
    uint32_t reportsUsed = 0;
    uint32_t reportsUnknownSample = 0; // the sample was not in the history (too old, or of another connection)
    uint32_t reportsRefused = 0;       // bad values or another frame period
};

class Scheduler
{
public:
    explicit Scheduler(SchedulerSettings settings = {}) : settings_(settings) {}

    // Every sample sent: its id, when it went (just before the send), the anchor of its refresh (the time of the frame
    // loop's sample of that refresh), and when it was due (anchor + its planned offset; for the frame loop's own sample,
    // the anchor). One clock, the client's.
    void NoteSent(int64_t sampleId, int64_t sentNs, int64_t anchorNs, int64_t dueNs, bool extra)
    {
        sent_[sentNext_] = {sampleId, sentNs, anchorNs};
        sentNext_ = (sentNext_ + 1) % sent_.size();
        if (extra && sentNs >= dueNs)
        {
            Push(costs_, sentNs - dueNs, settings_.costWindow);
        }
    }

    // A report from the Mac. periodNs: the display period of the client now; nowNs: the client's clock. False when it is
    // not used.
    bool OnReport(const protocol::SamplePhase& report, int64_t periodNs, int64_t nowNs)
    {
        const double relative = periodNs > 0 ? std::fabs(static_cast<double>(report.framePeriodNs) -
                                                         static_cast<double>(periodNs)) /
                                                   static_cast<double>(periodNs)
                                             : 1.0;
        if (report.version < 1 || periodNs <= 0 || relative > settings_.periodTolerance ||
            report.readAfterArrivalNs < 0 || report.readAfterArrivalNs > Reporter::kMaxAgePeriods * periodNs ||
            report.marginNs < 0 || report.marginNs > periodNs / 2)
        {
            ++stats_.reportsRefused;
            return false;
        }
        const Sent* sent = Find(report.sampleId);
        if (sent == nullptr)
        {
            ++stats_.reportsUnknownSample;
            return false;
        }
        // The display period that the client has (xrWaitFrame's predictedDisplayPeriod on the Quest) differs by a few
        // hundred ns from frame to frame. Only another refresh rate makes the phases of no use.
        if (!SamePeriod(periodNs))
        {
            phases_.clear();
            periodNs_ = periodNs;
        }
        const int64_t wanted = sent->sentNs + report.readAfterArrivalNs - report.marginNs - sent->anchorNs;
        Push(phases_, Wrap(wanted, periodNs), settings_.window);
        lastReportNs_ = nowNs;
        ++stats_.reportsUsed;
        return true;
    }

    // Where a sample should go, as a phase from the anchor in [0, period); -1 when not known (too few or stale reports,
    // another period: one more than periodTolerance away from that of the reports).
    int64_t PhaseNs(int64_t periodNs, int64_t nowNs) const
    {
        if (!SamePeriod(periodNs) || phases_.size() < settings_.minReports || nowNs - lastReportNs_ > settings_.staleNs)
        {
            return -1;
        }
        return CircularMedian(phases_, periodNs);
    }

    // The offsets from the anchor at which the extra samples of a refresh are due, ascending: samples - 1 of them. True
    // when phased; false: evenly spaced, as without the option.
    bool Plan(int64_t periodNs, int64_t nowNs, int samples, int64_t* offsets) const
    {
        const int extras = samples - 1;
        const int64_t phase = extras >= 1 ? PhaseNs(periodNs, nowNs) : -1;
        if (phase < 0 || periodNs <= 2 * settings_.minGapNs)
        {
            for (int k = 1; k <= extras; ++k)
            {
                offsets[k - 1] = periodNs * k / samples;
            }
            return false;
        }
        // Due earlier by what an extra sample takes from its wake to its send (locating it).
        int64_t at = Wrap(phase - Median(costs_), periodNs);
        // Too close to the frame loop's sample or the end of the refresh: as late as allowed in the refresh. A phase just
        // after the anchor is then served by the frame loop's sample, a phase just before it by this one, a little early.
        if (at < settings_.minGapNs || at > periodNs - settings_.minGapNs)
        {
            at = periodNs - settings_.minGapNs;
        }
        std::vector<int64_t> planned{at};
        if (at - (extras - 1) * settings_.backupNs >= settings_.minGapNs)
        {
            // Backups just before the phased sample.
            for (int k = 1; k < extras; ++k)
            {
                planned.push_back(at - k * settings_.backupNs);
            }
        }
        else
        {
            // The frame loop's sample is the backup: the others evenly into the larger gap, [0, at] or [at, period].
            const bool before = at >= periodNs - at;
            const int64_t gapStart = before ? 0 : at;
            const int64_t gapLength = before ? at : periodNs - at;
            for (int k = 1; k < extras; ++k)
            {
                planned.push_back(gapStart + gapLength * k / extras);
            }
        }
        std::sort(planned.begin(), planned.end());
        std::copy(planned.begin(), planned.end(), offsets);
        return true;
    }

    // A new connection: nothing of the old one counts.
    void Reset()
    {
        phases_.clear();
        costs_.clear();
        sent_.fill({});
        sentNext_ = 0;
        periodNs_ = 0;
        lastReportNs_ = 0;
    }

    const SchedulerStats& Stats() const { return stats_; }
    // The median send cost of the extra samples (wake to send), 0 before the first.
    int64_t SendCostNs() const { return Median(costs_); }

    static int64_t Wrap(int64_t value, int64_t periodNs)
    {
        const int64_t wrapped = value % periodNs;
        return wrapped < 0 ? wrapped + periodNs : wrapped;
    }

private:
    struct Sent
    {
        int64_t id = 0;
        int64_t sentNs = 0;
        int64_t anchorNs = 0;
    };

    const Sent* Find(int64_t id) const
    {
        if (id == 0)
        {
            return nullptr;
        }
        for (const Sent& sent : sent_)
        {
            if (sent.id == id)
            {
                return &sent;
            }
        }
        return nullptr;
    }

    // Within periodTolerance of the period of the phases (the first of their run, kept while the period stays near it).
    bool SamePeriod(int64_t periodNs) const
    {
        return periodNs_ > 0 && std::fabs(static_cast<double>(periodNs - periodNs_)) <=
                                    settings_.periodTolerance * static_cast<double>(periodNs_);
    }

    static void Push(std::vector<int64_t>& values, int64_t value, size_t window)
    {
        values.push_back(value);
        if (values.size() > window)
        {
            values.erase(values.begin());
        }
    }

    static int64_t Median(std::vector<int64_t> values)
    {
        if (values.empty())
        {
            return 0;
        }
        std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2), values.end());
        return values[values.size() / 2];
    }

    // The median of phases on a circle: unwrapped around their circular mean, so that phases on both sides of 0 count
    // as near each other.
    static constexpr double kPi = 3.14159265358979323846;

    static int64_t CircularMedian(const std::vector<int64_t>& phases, int64_t periodNs)
    {
        const double period = static_cast<double>(periodNs);
        double c = 0.0;
        double s = 0.0;
        for (int64_t phase : phases)
        {
            const double angle = 2.0 * kPi * static_cast<double>(phase) / period;
            c += std::cos(angle);
            s += std::sin(angle);
        }
        const double mean = std::atan2(s, c) / (2.0 * kPi) * period;
        const int64_t centre = Wrap(static_cast<int64_t>(std::llround(mean)), periodNs);
        std::vector<int64_t> unwrapped;
        unwrapped.reserve(phases.size());
        for (int64_t phase : phases)
        {
            int64_t d = phase - centre;
            d = Wrap(d + periodNs / 2, periodNs) - periodNs / 2;
            unwrapped.push_back(centre + d);
        }
        return Wrap(Median(std::move(unwrapped)), periodNs);
    }

    SchedulerSettings settings_;
    SchedulerStats stats_;
    std::array<Sent, 256> sent_ = {}; // 0.7 s of samples at 360 Hz
    size_t sentNext_ = 0;
    std::vector<int64_t> phases_;
    std::vector<int64_t> costs_;
    int64_t periodNs_ = 0;
    int64_t lastReportNs_ = 0;
};

} // namespace oxr::sample_phase
