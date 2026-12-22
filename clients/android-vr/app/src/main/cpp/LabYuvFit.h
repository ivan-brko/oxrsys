// SPDX-License-Identifier: MPL-2.0
// Lab word "yuvmatrix" (LabPerf.h): which matrix the GPU's driver uses when it turns the decoder's YUV into RGB for
// samplerExternalOES. Nothing says it: OpenGL ES leaves the choice to the driver. XrApp::LabProbeYuvMatrix reads some
// points of one picture twice, as the driver's RGB and as raw YUV; this compares the two. No GL here: lab_test.cpp.

#pragma once

#include <cstdint>
#include <string>

namespace lab
{

constexpr int kYuvFitGrid = 16; // points of the picture on a side

struct YuvFit
{
    int points = 0; // how many counted: the most colourful ones, at most 20
    // Mean difference to the driver's RGB in steps of 255, with the range (limited or full) that fits better.
    double error601 = 0.0;
    double error709 = 0.0;
    bool full601 = false;
    bool full709 = false;

    // "bt709 fits, mean error bt601 4.80 (limited), bt709 0.61 (limited) of 255, 20 points", or "not clear, ...".
    std::string Describe() const;
};

// Both as glReadPixels gives them, 4 bytes a point: R G B x, and Y Cb Cr x.
YuvFit FitYuvMatrix(const uint8_t* rgba, const uint8_t* yuva, int points);

} // namespace lab
