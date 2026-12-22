// SPDX-License-Identifier: MPL-2.0
#include "LabYuvFit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace lab
{
namespace
{

constexpr int kMostColourful = 20;
constexpr int kLeastPoints = 5;
constexpr int kLeastColour = 24; // |Cb - 128| + |Cr - 128|: a greyer point is nearly the same with both matrices

int Colour(const uint8_t* yuv) { return std::abs(yuv[1] - 128) + std::abs(yuv[2] - 128); }

// Sum of the three channels' differences between the driver's RGB and Y'CbCr turned by the matrix with these weights.
double Difference(const uint8_t* rgb, const uint8_t* yuv, double red, double blue, bool full)
{
    const double luma = full ? yuv[0] : (yuv[0] - 16) * 255.0 / 219.0;
    const double scale = full ? 1.0 : 255.0 / 224.0;
    const double r = luma + 2.0 * (1.0 - red) * scale * (yuv[2] - 128);
    const double b = luma + 2.0 * (1.0 - blue) * scale * (yuv[1] - 128);
    const double g = (luma - red * r - blue * b) / (1.0 - red - blue);
    return std::abs(std::clamp(r, 0.0, 255.0) - rgb[0]) + std::abs(std::clamp(g, 0.0, 255.0) - rgb[1]) +
           std::abs(std::clamp(b, 0.0, 255.0) - rgb[2]);
}

} // namespace

YuvFit FitYuvMatrix(const uint8_t* rgba, const uint8_t* yuva, int points)
{
    std::vector<int> chosen;
    for (int i = 0; i < points; ++i)
    {
        if (Colour(yuva + 4 * i) >= kLeastColour) chosen.push_back(i);
    }
    std::stable_sort(chosen.begin(), chosen.end(),
                     [yuva](int a, int b) { return Colour(yuva + 4 * a) > Colour(yuva + 4 * b); });
    chosen.resize(std::min<size_t>(chosen.size(), kMostColourful));

    YuvFit fit;
    fit.points = static_cast<int>(chosen.size());
    const auto measure = [&](double red, double blue, double* error, bool* full) {
        double sums[2] = {};
        for (const int i : chosen)
        {
            sums[0] += Difference(rgba + 4 * i, yuva + 4 * i, red, blue, false);
            sums[1] += Difference(rgba + 4 * i, yuva + 4 * i, red, blue, true);
        }
        *full = sums[1] < sums[0];
        *error = fit.points > 0 ? sums[*full ? 1 : 0] / (3.0 * fit.points) : 0.0;
    };
    measure(0.299, 0.114, &fit.error601, &fit.full601);
    measure(0.2126, 0.0722, &fit.error709, &fit.full709);
    return fit;
}

std::string YuvFit::Describe() const
{
    // The right matrix is off by the rounding of 8 bits only.
    const double best = std::min(error601, error709);
    const bool clear = points >= kLeastPoints && best < 2.0 && std::max(error601, error709) > best + 1.0;
    char text[160];
    snprintf(text, sizeof(text), "%s, mean error bt601 %.2f (%s), bt709 %.2f (%s) of 255, %d points",
             !clear ? "not clear" : error709 < error601 ? "bt709 fits" : "bt601 fits", error601,
             full601 ? "full" : "limited", error709, full709 ? "full" : "limited", points);
    return text;
}

} // namespace lab
