// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

// With kVTCompressionPropertyKey_RealTime left unset (encoder_realtime = "unset"), the hardware encoder
// keeps its early speed, unless another RealTime session on the Mac puts it into a slow state, which then
// lasts as long as the session. A new session starts fast again. StallWatchdog decides when to renew the
// session: when the encoder's callback time stays above twice its early level for 2 s. It reads no clock;
// the caller passes the time each frame finished.
namespace oxrsys::encoder_watchdog
{
struct Settings
{
    // The early level is the median callback time of the frames that finish between 0.5 s and 2 s after
    // the session's first one. The first half second (forced keyframes, warm-up) does not count.
    int64_t baselineStartNs = 500'000'000;
    int64_t baselineEndNs = 2'000'000'000;
    // With fewer frames in that time there is no early level, and the watchdog stays off for this session.
    size_t minBaselineFrames = 30;
    double factor = 2.0;
    // Lower bound of the threshold, so that a very fast early level does not make jitter count as slow.
    double minThresholdMs = 5.0;
    int64_t sustainNs = 2'000'000'000;
    // A pause in the frames longer than this starts the 2 s again: what happened in it is not known.
    int64_t maxGapNs = 500'000'000;
};

class StallWatchdog
{
public:
    // Frames compared with the threshold: the median of the last kWindow callback times, so that a single
    // fast frame does not restart the 2 s, and a single slow one (a keyframe) does not start them.
    static constexpr size_t kWindow = 9;

    explicit StallWatchdog(const Settings& settings = {}) : settings_(settings) {}

    // One frame that the encoder finished and did not drop. Returns true once, for the frame at which the
    // callback time has been above the threshold for settings.sustainNs.
    bool Observe(int64_t nowNs, double callbackMs)
    {
        if (tripped_ || off_)
        {
            return false;
        }
        if (firstNs_ < 0)
        {
            firstNs_ = nowNs;
        }
        const int64_t sinceFirst = nowNs - firstNs_;
        if (!hasBaseline_)
        {
            if (sinceFirst < settings_.baselineEndNs)
            {
                if (sinceFirst >= settings_.baselineStartNs)
                {
                    baselineFrames_.push_back(callbackMs);
                }
                return false;
            }
            if (baselineFrames_.size() < settings_.minBaselineFrames)
            {
                off_ = true;
                return false;
            }
            baselineMs_ = Median(baselineFrames_);
            baselineFrames_.clear();
            baselineFrames_.shrink_to_fit();
            hasBaseline_ = true;
        }

        if (lastNs_ >= 0 && nowNs - lastNs_ > settings_.maxGapNs)
        {
            Restart();
        }
        lastNs_ = nowNs;
        window_[windowNext_] = callbackMs;
        windowNext_ = (windowNext_ + 1) % kWindow;
        windowCount_ = std::min(windowCount_ + 1, kWindow);
        if (windowCount_ < kWindow)
        {
            return false;
        }
        if (Median(std::vector<double>(window_.begin(), window_.end())) <= ThresholdMs())
        {
            aboveSinceNs_ = -1;
            return false;
        }
        if (aboveSinceNs_ < 0)
        {
            aboveSinceNs_ = nowNs;
        }
        if (nowNs - aboveSinceNs_ < settings_.sustainNs)
        {
            return false;
        }
        tripped_ = true;
        return true;
    }

    // After a renewal that did not happen: the same early level, and another settings.sustainNs above it
    // before the next trip.
    void Rearm()
    {
        tripped_ = false;
        Restart();
    }

    bool HasBaseline() const { return hasBaseline_; }
    bool Off() const { return off_; }
    bool Tripped() const { return tripped_; }
    double BaselineMs() const { return baselineMs_; }
    double ThresholdMs() const { return std::max(baselineMs_ * settings_.factor, settings_.minThresholdMs); }

private:
    static double Median(std::vector<double> values)
    {
        const size_t middle = values.size() / 2;
        std::nth_element(values.begin(), values.begin() + middle, values.end());
        return values[middle];
    }

    void Restart()
    {
        aboveSinceNs_ = -1;
        lastNs_ = -1;
        windowCount_ = 0;
        windowNext_ = 0;
    }

    Settings settings_;
    int64_t firstNs_ = -1;
    std::vector<double> baselineFrames_;
    bool hasBaseline_ = false;
    bool off_ = false;
    double baselineMs_ = 0.0;
    std::array<double, kWindow> window_{};
    size_t windowCount_ = 0;
    size_t windowNext_ = 0;
    int64_t lastNs_ = -1;
    int64_t aboveSinceNs_ = -1;
    bool tripped_ = false;
};

// When a trip may renew the session. A new session starts fast even while another RealTime session stays open,
// slows down again and trips again: renewing each time would loop every few seconds for as long as that other
// session is open. So each renewal that is followed by another trip doubles the wait before the next one
// (5, 10, 20, 40 s ... up to 5 min), and 60 s without a trip start again from no wait.
struct BackoffSettings
{
    int64_t firstWaitNs = 5'000'000'000;
    int64_t maxWaitNs = 300'000'000'000;
    int64_t calmNs = 60'000'000'000;
};

class RenewalBackoff
{
public:
    explicit RenewalBackoff(const BackoffSettings& settings = {}) : settings_(settings) {}

    // A watchdog tripped at nowNs. True: renew now. False: too soon after the last renewal; the caller rearms
    // the watchdog and asks again at its next trip.
    bool OnTrip(int64_t nowNs)
    {
        if (lastTripNs_ >= 0 && nowNs - lastTripNs_ >= settings_.calmNs)
        {
            waitNs_ = 0;
        }
        lastTripNs_ = nowNs;
        if (lastRenewalNs_ >= 0 && nowNs - lastRenewalNs_ < waitNs_)
        {
            ++deferred_;
            return false;
        }
        waitNs_ = waitNs_ == 0 ? settings_.firstWaitNs : std::min(waitNs_ * 2, settings_.maxWaitNs);
        lastRenewalNs_ = nowNs;
        ++renewals_;
        return true;
    }

    // The wait after the last renewal before the next one is allowed; 0 before the first.
    int64_t WaitNs() const { return waitNs_; }
    int64_t NextAllowedNs() const { return lastRenewalNs_ < 0 ? 0 : lastRenewalNs_ + waitNs_; }
    uint32_t Renewals() const { return renewals_; }
    uint32_t Deferred() const { return deferred_; }

private:
    BackoffSettings settings_;
    int64_t lastTripNs_ = -1;
    int64_t lastRenewalNs_ = -1;
    int64_t waitNs_ = 0;
    uint32_t renewals_ = 0;
    uint32_t deferred_ = 0;
};

// Sessions renewed by the watchdog since the count was last taken (the lab session end line takes it).
inline std::atomic<uint32_t>& RenewalCount()
{
    static std::atomic<uint32_t> count{0};
    return count;
}
} // namespace oxrsys::encoder_watchdog
