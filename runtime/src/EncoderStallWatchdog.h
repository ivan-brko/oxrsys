// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <deque>
#include <memory>
#include <mutex>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

// With kVTCompressionPropertyKey_RealTime left unset (encoder_realtime = "unset"), the hardware encoder
// keeps its early speed, unless another RealTime session on the Mac puts it into a slow state, which then
// lasts as long as the session. A new session starts fast again. StallWatchdog decides when to renew the
// session: when at least 80 % of the frames of the last 2 s took longer than max(1.5 x the early level,
// early level + 4 ms) or failed in the encoder. It reads no clock; the caller passes the time each frame
// finished or failed.
namespace oxrsys::encoder_watchdog
{
struct Settings
{
    // The early level is the median callback time of the frames that finish between 0.5 s and 2 s after
    // the session's first one. The first half second (forced keyframes, warm-up) does not count.
    int64_t baselineStartNs = 500'000'000;
    int64_t baselineEndNs = 2'000'000'000;
    // With fewer frames in that time (an app still loading), the early level is measured again over the next
    // baselineRetrySpanNs, and so on until a span has enough frames; until then nothing trips.
    size_t minBaselineFrames = 30;
    int64_t baselineRetrySpanNs = 1'500'000'000;
    // Threshold: max(factor x early, early + marginMs). The margin keeps the jitter of a fast early level
    // (a busy CPU delays the callback thread by a few ms) below it; the factor catches the "speed" preset's
    // slow state, about 2.1 x its early level.
    double factor = 1.5;
    double marginMs = 4.0;
    // No early level above this: an early span that falls into a slow state (a renewal beside heavy rivals,
    // measured only once enough frames finish) would otherwise set a threshold that nothing reaches. The
    // calm levels measured are 6-10 ms at 2272x1264; 20 ms puts the threshold at 30 ms at most.
    double maxBaselineMs = 20.0;
    // Trip when at least aboveFraction of the frames that finished, failed in the encoder or found no free
    // encoder slot in the last windowNs were above the threshold or failed, and there were at least
    // minWindowFrames of them. Failed and no-slot frames count as above: in the worst slow state most frames
    // find no slot, and those that finish are too few to judge by.
    int64_t windowNs = 2'000'000'000;
    double aboveFraction = 0.8;
    size_t minWindowFrames = 30;
    // A pause in the frames longer than this starts the 2 s again: what happened in it is not known.
    int64_t maxGapNs = 500'000'000;
};

class StallWatchdog
{
public:
    explicit StallWatchdog(const Settings& settings = {}) : settings_(settings) {}

    // One frame that the encoder finished and did not drop. Returns true once, for the frame at which
    // the last settings.windowNs have been slow enough.
    bool Observe(int64_t nowNs, double callbackMs) { return Frame(nowNs, callbackMs, false); }
    // One frame that failed in the encoder (dropped by it, or an error in its callback), or was dropped
    // because every slot was still in the encoder (its backpressure). Not for other drops before encode.
    // Counts as above the threshold; not part of the early level.
    bool ObserveFailed(int64_t nowNs) { return Frame(nowNs, 0.0, true); }

    // After a renewal that did not happen: the same early level, and another settings.windowNs of slow frames
    // before the next trip.
    void Rearm()
    {
        tripped_ = false;
        Restart();
    }

    // A renewed encoder's early level is at most its predecessor's (ceilingMs <= 0: no ceiling). Call before
    // the first frame.
    void SetBaselineCeiling(double ceilingMs) { ceilingMs_ = ceilingMs; }

    bool HasBaseline() const { return hasBaseline_; }
    // The median of the early span, before the caps.
    double MeasuredBaselineMs() const { return measuredBaselineMs_; }
    bool BaselineCapped() const { return hasBaseline_ && baselineMs_ < measuredBaselineMs_; }
    // Spans that had too few frames for an early level.
    uint32_t BaselineRetries() const { return baselineRetries_; }
    bool Tripped() const { return tripped_; }
    double BaselineMs() const { return baselineMs_; }
    double ThresholdMs() const
    {
        return std::max(baselineMs_ * settings_.factor, baselineMs_ + settings_.marginMs);
    }

private:
    struct WindowFrame
    {
        int64_t nowNs = 0;
        bool above = false;
    };

    bool Frame(int64_t nowNs, double callbackMs, bool failed)
    {
        if (tripped_)
        {
            return false;
        }
        if (spanEndNs_ < 0)
        {
            spanStartNs_ = nowNs + settings_.baselineStartNs;
            spanEndNs_ = nowNs + settings_.baselineEndNs;
        }
        if (!hasBaseline_)
        {
            if (nowNs < spanEndNs_)
            {
                if (nowNs >= spanStartNs_ && !failed)
                {
                    baselineFrames_.push_back(callbackMs);
                }
                return false;
            }
            if (baselineFrames_.size() < settings_.minBaselineFrames)
            {
                // Measure again from this frame on.
                ++baselineRetries_;
                baselineFrames_.clear();
                spanStartNs_ = nowNs;
                spanEndNs_ = nowNs + settings_.baselineRetrySpanNs;
                if (!failed)
                {
                    baselineFrames_.push_back(callbackMs);
                }
                return false;
            }
            measuredBaselineMs_ = Median(baselineFrames_);
            baselineMs_ = std::min(measuredBaselineMs_, settings_.maxBaselineMs);
            if (ceilingMs_ > 0.0)
            {
                baselineMs_ = std::min(baselineMs_, ceilingMs_);
            }
            baselineFrames_.clear();
            baselineFrames_.shrink_to_fit();
            hasBaseline_ = true;
        }

        if (lastNs_ >= 0 && nowNs - lastNs_ > settings_.maxGapNs)
        {
            Restart();
        }
        lastNs_ = nowNs;
        if (windowStartNs_ < 0)
        {
            windowStartNs_ = nowNs;
        }
        const bool above = failed || callbackMs > ThresholdMs();
        window_.push_back({nowNs, above});
        aboveCount_ += above ? 1 : 0;
        while (!window_.empty() && window_.front().nowNs <= nowNs - settings_.windowNs)
        {
            aboveCount_ -= window_.front().above ? 1 : 0;
            window_.pop_front();
        }
        if (nowNs - windowStartNs_ < settings_.windowNs || window_.size() < settings_.minWindowFrames ||
            static_cast<double>(aboveCount_) < settings_.aboveFraction * static_cast<double>(window_.size()))
        {
            return false;
        }
        tripped_ = true;
        return true;
    }

    static double Median(std::vector<double> values)
    {
        const size_t middle = values.size() / 2;
        std::nth_element(values.begin(), values.begin() + middle, values.end());
        return values[middle];
    }

    void Restart()
    {
        window_.clear();
        aboveCount_ = 0;
        windowStartNs_ = -1;
        lastNs_ = -1;
    }

    Settings settings_;
    int64_t spanStartNs_ = -1;
    int64_t spanEndNs_ = -1;
    uint32_t baselineRetries_ = 0;
    std::vector<double> baselineFrames_;
    bool hasBaseline_ = false;
    double baselineMs_ = 0.0;
    double measuredBaselineMs_ = 0.0;
    double ceilingMs_ = 0.0;
    std::deque<WindowFrame> window_;
    size_t aboveCount_ = 0;
    int64_t windowStartNs_ = -1;
    int64_t lastNs_ = -1;
    bool tripped_ = false;
};

// When a trip may renew the session. A new session starts fast even while another RealTime session stays open,
// slows down again and trips again: renewing each time would loop every few seconds for as long as that other
// session is open. So each renewal that is followed by another trip doubles the wait before the next one
// (5, 10, 20, 30, 30 ... s), and 60 s without a trip start again from no wait. The cap is short: between renewals
// the encoder stays in its slow state, also after the other session has closed, and a renewal costs only
// 10-50 ms and a keyframe.
struct BackoffSettings
{
    int64_t firstWaitNs = 5'000'000'000;
    int64_t maxWaitNs = 30'000'000'000;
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

// A renewal asked for by a VideoToolbox callback, for the encoder generation whose watchdog tripped. The encode
// thread takes it only for the encoder that is current: a request that a callback of a replaced encoder made
// (it may run after the swap) never renews its successor. Every swap also clears it, after it has cut off the
// old encoder's callbacks.
class RenewRequest
{
public:
    void Request(uint64_t generation) { generation_.store(generation); }
    // True once, when a request for currentGeneration is pending. Any other request is dropped.
    bool Take(uint64_t currentGeneration)
    {
        const uint64_t requested = generation_.exchange(0);
        return requested != 0 && requested == currentGeneration;
    }
    // Takes whatever is pending, whichever encoder it was for (0: none).
    uint64_t TakeAny() { return generation_.exchange(0); }
    void Clear() { generation_.store(0); }
    bool Pending() const { return generation_.load() != 0; }

private:
    std::atomic<uint64_t> generation_{0};
};

// Drains the encoder kept in slot (a renewal's old encoder whose drain timed out) without holding mutex, which
// guards slot and which SubmitFrame takes on the app's frame thread. The encoder is moved out under mutex and
// drained outside it; if the drain times out again it goes back into slot. True when nothing is left to drain.
template <class Encoder>
bool DrainRetiredEncoder(std::mutex& mutex, std::shared_ptr<Encoder>& slot, std::chrono::nanoseconds timeout)
{
    std::shared_ptr<Encoder> retired;
    {
        std::lock_guard<std::mutex> lock(mutex);
        retired = std::move(slot);
    }
    if (retired == nullptr || retired->Shutdown(timeout))
    {
        return true;
    }
    std::lock_guard<std::mutex> lock(mutex);
    slot = std::move(retired);
    return false;
}

// Sessions renewed by the watchdog since the count was last taken (the lab session end line takes it).
inline std::atomic<uint32_t>& RenewalCount()
{
    static std::atomic<uint32_t> count{0};
    return count;
}
} // namespace oxrsys::encoder_watchdog
