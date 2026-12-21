// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

// pose_age_compensation (lab): how much older than usual the tracking sample of a pose read is, so that the prediction
// can reach that much further and land on the same time as a read with a sample of the usual age.
//
// Each tracking sample's id is the time the headset predicted it for (XrTime, the headset's clock), and the sample's
// pose and velocities are for that time. A read at readNs (the Mac's clock) that took the newest arrived sample sees
// readNs - id: the two clocks' offset, which nobody here knows, plus the sample's age at the read. The running median of
// the last reads' values is the usual age (plus the offset); the excess of this read over it is how much older its
// sample is than usual, in nanoseconds, with no clock relation needed. Usually that is about 0: the newest sample
// arrived in time. After a pause of the link, or a read that came before the newest sample, it is about a refresh.
//
// Guards:
// - warm-up: until the window is full, nothing is compensated (the median of a few reads says little);
// - a read of the same sample as the last read is not added to the window, so a stream that stops (tracking lost, a
//   long pause) cannot move the median; its excess grows with the read time and is clamped at maxNs;
// - a new sample whose value is more than kClockJumpNs away from the median is from another clock (a new client, or
//   its clock was reset): the window starts again from it, with nothing compensated until it is full;
// - a sample without an id (0) is not used.
namespace oxrsys::pose_age
{

constexpr int kDefaultWindow = 31;
constexpr int kMinWindow = 5;
constexpr int kMaxWindow = 127;
constexpr float kDefaultMaxPeriods = 2.0f;
constexpr float kMinMaxPeriods = 0.25f;
constexpr float kMaxMaxPeriods = 4.0f;
// Far more than any pause of the link that the stream survives, far less than the offset of two clocks that are not
// the same: a new client's XrTime is its own uptime.
constexpr int64_t kClockJumpNs = 250'000'000;

inline int ClampWindow(int window)
{
    return std::clamp(window, kMinWindow, kMaxWindow);
}

inline float ClampMaxPeriods(float periods)
{
    return periods >= kMinMaxPeriods ? std::min(periods, kMaxMaxPeriods) : kMinMaxPeriods; // NaN: the minimum
}

// The largest excess compensated, in ns: maxPeriods refreshes at refreshHz. 0 (nothing) without a rate.
inline int64_t MaxExcessNs(float maxPeriods, uint32_t refreshHz)
{
    if (refreshHz == 0)
    {
        return 0;
    }
    return static_cast<int64_t>(static_cast<double>(ClampMaxPeriods(maxPeriods)) * 1e9 / refreshHz + 0.5);
}

struct Settings
{
    bool enabled = false;
    int window = kDefaultWindow;
    float maxPeriods = kDefaultMaxPeriods;
};

// Which call read the pose. Each has its own window: the reads of one frame (xrWaitFrame's, then xrLocateViews' a few
// ms later) differ in age by that gap, and a window of both mixed would have neither's median.
enum class Site : uint8_t
{
    Other = 0,
    WaitFrame = 1,
    LocateViews = 2,
};
constexpr int kSiteCount = 3;

inline const char* SiteName(Site site)
{
    switch (site)
    {
    case Site::WaitFrame:
        return "waitframe";
    case Site::LocateViews:
        return "views";
    default:
        return "other";
    }
}

enum class Outcome : uint8_t
{
    NoSample,    // id 0: not used
    WarmingUp,   // the window is not full yet
    ClockJump,   // another clock: the window starts again
    Usual,       // the sample is not older than usual: 0
    Compensated, // older than usual by excessNs
    Clamped,     // older than usual by more than the clamp: excessNs is the clamp
};

struct Result
{
    int64_t excessNs = 0;
    Outcome outcome = Outcome::NoSample;
};

class Estimator
{
public:
    explicit Estimator(int window = kDefaultWindow) { Configure(window); }

    // Sets the window (clamped) and forgets everything.
    void Configure(int window)
    {
        window_ = ClampWindow(window);
        Reset();
    }

    void Reset()
    {
        count_ = 0;
        next_ = 0;
        lastId_ = 0;
    }

    int Window() const { return window_; }
    bool Warm() const { return count_ >= window_; }

    // The median of the window's values (readNs - id), the lower one of the two middle ones for an even count. 0 when
    // the window is empty.
    int64_t MedianNs() const
    {
        if (count_ == 0)
        {
            return 0;
        }
        std::array<int64_t, kMaxWindow> sorted;
        std::copy(values_.begin(), values_.begin() + count_, sorted.begin());
        auto middle = sorted.begin() + (count_ - 1) / 2;
        std::nth_element(sorted.begin(), middle, sorted.begin() + count_);
        return *middle;
    }

    // One pose read at readNs (the Mac's clock) that used the sample with this id (the headset's clock). maxNs: the
    // clamp, at least 0.
    Result Observe(int64_t readNs, int64_t sampleId, int64_t maxNs)
    {
        if (sampleId <= 0)
        {
            return {0, Outcome::NoSample};
        }
        const int64_t value = readNs - sampleId;
        const bool newSample = sampleId != lastId_;
        if (!Warm())
        {
            if (newSample)
            {
                Push(value, sampleId);
            }
            return {0, Outcome::WarmingUp};
        }

        const int64_t excess = value - MedianNs();
        if (newSample && (excess > kClockJumpNs || excess < -kClockJumpNs))
        {
            Reset();
            Push(value, sampleId);
            return {0, Outcome::ClockJump};
        }
        if (newSample)
        {
            Push(value, sampleId);
        }
        if (excess <= 0)
        {
            return {0, Outcome::Usual};
        }
        const int64_t limit = std::max<int64_t>(maxNs, 0);
        if (excess > limit)
        {
            return {limit, Outcome::Clamped};
        }
        return {excess, Outcome::Compensated};
    }

private:
    void Push(int64_t value, int64_t sampleId)
    {
        values_[next_] = value;
        next_ = (next_ + 1) % window_;
        count_ = std::min(count_ + 1, window_);
        lastId_ = sampleId;
    }

    std::array<int64_t, kMaxWindow> values_ = {};
    int window_ = kDefaultWindow;
    int count_ = 0;
    int next_ = 0;
    int64_t lastId_ = 0;
};

// Upper edges of the histogram's bins of the excess, in us; the first bin holds the reads with no excess, the last
// those above the last edge (the clamped ones among them).
constexpr std::array<int64_t, 9> kHistogramEdgesUs = {250, 500, 1000, 2000, 4000, 6000, 8000, 10000, 13000};
constexpr size_t kHistogramBins = kHistogramEdgesUs.size() + 2;

struct Stats
{
    uint64_t reads = 0;
    uint64_t noSample = 0;
    uint64_t warmingUp = 0;
    uint64_t clockJumps = 0;
    uint64_t compensated = 0; // excess above 0, clamped ones included
    uint64_t stale = 0;       // excess of at least half a refresh: a sample a refresh old
    uint64_t clamped = 0;
    int64_t excessSumNs = 0;
    int64_t excessMaxNs = 0;
    std::array<uint64_t, kHistogramBins> histogram = {};

    void Add(const Result& result, int64_t periodNs)
    {
        ++reads;
        switch (result.outcome)
        {
        case Outcome::NoSample:
            ++noSample;
            return;
        case Outcome::WarmingUp:
            ++warmingUp;
            return;
        case Outcome::ClockJump:
            ++clockJumps;
            return;
        default:
            break;
        }
        const int64_t excess = result.excessNs;
        if (excess <= 0)
        {
            ++histogram[0];
            return;
        }
        ++compensated;
        clamped += result.outcome == Outcome::Clamped ? 1 : 0;
        stale += periodNs > 0 && 2 * excess >= periodNs ? 1 : 0;
        excessSumNs += excess;
        excessMaxNs = std::max(excessMaxNs, excess);
        size_t bin = 1;
        while (bin - 1 < kHistogramEdgesUs.size() && excess >= kHistogramEdgesUs[bin - 1] * 1000)
        {
            ++bin;
        }
        ++histogram[bin];
    }
};

} // namespace oxrsys::pose_age
