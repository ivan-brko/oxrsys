// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <numbers>

namespace oxr::audio
{

// Reads a stereo stream at a speed that may change from call to call: a windowed sinc of 32 taps, interpolated between
// 256 phases. The server brings the app's rate to 48 kHz with it; the headset follows the drift between the two
// machines' audio clocks with it. Process neither allocates nor locks, so it may run in an audio callback.
class StereoResampler
{
public:
    static constexpr size_t kTaps = 32;
    static constexpr size_t kPhases = 256;
    static constexpr size_t kMaxInputFrames = 2048; // of one Process call
    static constexpr size_t kDelayFrames = kTaps / 2 + 1; // the output lags the newest input by this much

    // maxStep: input frames per output frame. Above 1 the filter cuts off lower, so that nothing folds back.
    explicit StereoResampler(double maxStep = 1.0)
    {
        SetMaxStep(maxStep);
    }

    void SetMaxStep(double maxStep)
    {
        const double cutoff = 1.0 / std::max(1.0, maxStep);
        for (size_t phase = 0; phase <= kPhases; ++phase)
        {
            const double fraction = static_cast<double>(phase) / kPhases;
            double sum = 0.0;
            std::array<double, kTaps> taps;
            for (size_t tap = 0; tap < kTaps; ++tap)
            {
                const double time = static_cast<double>(tap) - (kTaps / 2 - 1) - fraction;
                taps[tap] = Sinc(cutoff * time) * Kaiser(time / (kTaps / 2));
                sum += taps[tap];
            }
            for (size_t tap = 0; tap < kTaps; ++tap)
            {
                table_[phase][tap] = static_cast<float>(taps[tap] / sum); // a constant stays exactly that constant
            }
        }
        Reset();
    }

    // As if silence came before the next input.
    void Reset()
    {
        work_.fill(0.0f);
        position_ = 0.0;
    }

    // Goes on after these kTaps frames, as if they had been the last input.
    void Reset(const float* before)
    {
        std::memcpy(work_.data(), before, 2 * kTaps * sizeof(float));
        position_ = 0.0;
    }

    // How many input frames the next outputFrames take.
    size_t InputFramesFor(size_t outputFrames, double step) const
    {
        return static_cast<size_t>(position_ + static_cast<double>(outputFrames) * step);
    }

    // The most output frames that inputFrames are enough for.
    size_t OutputFramesFrom(size_t inputFrames, double step) const
    {
        auto frames = static_cast<size_t>((static_cast<double>(inputFrames) + 1.0 - position_) / step) + 1;
        while (frames > 0 && InputFramesFor(frames, step) > inputFrames)
        {
            --frames;
        }
        return frames;
    }

    // The other way round: how many output frames use inputFrames up, for a caller that passes everything on.
    size_t OutputFramesUsingUp(size_t inputFrames, double step) const
    {
        const auto input = static_cast<double>(inputFrames);
        auto frames = static_cast<size_t>(std::max(0.0, (input - position_) / step));
        while (position_ + static_cast<double>(frames) * step < input)
        {
            ++frames;
        }
        return frames;
    }

    // inputFrames: what one of the functions above said for these outputFrames.
    void Process(const float* input, size_t inputFrames, float* output, size_t outputFrames, double step)
    {
        std::memcpy(work_.data() + 2 * kTaps, input, inputFrames * 2 * sizeof(float));
        for (size_t frame = 0; frame < outputFrames; ++frame)
        {
            const double at = position_ + static_cast<double>(frame) * step;
            const auto first = static_cast<size_t>(at);
            const double phase = (at - static_cast<double>(first)) * kPhases;
            const auto row = static_cast<size_t>(phase);
            const auto blend = static_cast<float>(phase - static_cast<double>(row));
            const float* low = table_[row].data();
            const float* high = table_[row + 1].data();
            const float* in = work_.data() + 2 * first;
            float left = 0.0f;
            float right = 0.0f;
            for (size_t tap = 0; tap < kTaps; ++tap)
            {
                const float weight = low[tap] + blend * (high[tap] - low[tap]);
                left += weight * in[2 * tap];
                right += weight * in[2 * tap + 1];
            }
            output[2 * frame] = left;
            output[2 * frame + 1] = right;
        }
        position_ = position_ + static_cast<double>(outputFrames) * step - static_cast<double>(inputFrames);
        std::memmove(work_.data(), work_.data() + 2 * inputFrames, 2 * kTaps * sizeof(float));
    }

private:
    static double Sinc(double x)
    {
        return x == 0.0 ? 1.0 : std::sin(std::numbers::pi * x) / (std::numbers::pi * x);
    }

    // Kaiser window, beta 7 (about 70 dB). x from -1 to 1.
    static double Kaiser(double x)
    {
        constexpr double kBeta = 7.0;
        return std::abs(x) >= 1.0 ? 0.0 : Bessel0(kBeta * std::sqrt(1.0 - x * x)) / Bessel0(kBeta);
    }

    static double Bessel0(double x)
    {
        double sum = 1.0;
        double term = 1.0;
        for (int k = 1; k < 32; ++k)
        {
            term *= (x / (2 * k)) * (x / (2 * k));
            sum += term;
        }
        return sum;
    }

    std::array<std::array<float, kTaps>, kPhases + 1> table_;
    std::array<float, 2 * (kTaps + kMaxInputFrames)> work_; // the last kTaps frames, then the new ones
    double position_ = 0.0;                                 // of the next output, from the start of work_
};

} // namespace oxr::audio
