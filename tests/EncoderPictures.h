// SPDX-License-Identifier: MPL-2.0
//
// What the tests that load the hardware encoder may give it: ordinary pictures, the size and the rate of a real stream.
//
// On 23 December 2026 a test sent noise to it, 256x128 at a rate that allowed a picture more bytes than its pixels have. The
// encoder reported "CVE/SEB buffer write full!" and "PIPE HANG" and did not answer again; the same test run once more was
// followed by a kernel panic in the encoder's driver. So: no noise at high rates here, and no second try after a hang.

#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace encoder_pictures
{

constexpr uint32_t kEyeWidth = 1520, kEyeHeight = 1680; // as sent; two of them side by side
constexpr uint32_t kFps = 90;
constexpr uint32_t kBitrateMbps = 50;
constexpr int64_t kPeriodNs = 11'111'111;
constexpr std::chrono::seconds kNoAnswer(5); // a picture of this size takes about 7 ms, in the worst slow state 340

// One eye of a simple rendered scene in BGRA: smooth shading, tiles with hard edges, thin lines and a mild surface texture
// (plus or minus 4 of 255) that belongs to the scene. shift moves the view by so many pixels. Scenes 0 and 1 have nothing in
// common: from one to the other is a hard cut.
inline void Draw(uint32_t* pixels, size_t rowPixels, uint32_t width, uint32_t height, int scene, uint32_t shift)
{
    for (uint32_t row = 0; row < height; ++row)
    {
        for (uint32_t column = 0; column < width; ++column)
        {
            const uint32_t x = column + shift + (scene != 0 ? 5000 : 0), y = row + shift / 2;
            int red = 60 + static_cast<int>((x / 8 + y / 16) % 120), green = 70 + static_cast<int>((y / 12) % 100);
            int blue = scene != 0 ? 60 : 150;
            if ((x / 96 + y / 96) % 2 == static_cast<uint32_t>(scene != 0))
            {
                red = red * 2 / 3;
                green = green * 3 / 4;
            }
            if (x % 48 < 2 || (x + 2 * y) % 160 < 3)
            {
                red = green = blue = 215;
            }
            uint32_t hash = x * 1973u + y * 9277u;
            hash = (hash ^ (hash >> 13)) * 1274126177u;
            const int texture = static_cast<int>((hash >> 16) % 9) - 4;
            pixels[row * rowPixels + column] = 0xff000000u | static_cast<uint32_t>(red + texture) << 16 |
                                               static_cast<uint32_t>(green + texture) << 8 |
                                               static_cast<uint32_t>(blue + texture);
        }
    }
}

// The hardware encoder did not answer. Not a failed check: that would unwind, end this process with the picture still in the
// encoder, and the next test would open a session. This stays here, asks the encoder for nothing more, and leaves the
// decision to a person. The file named by OXRSYS_ENCODER_HANG_MARKER tells the script that started the tests.
[[noreturn]] inline void HoldAfterHang(const char* where, int64_t picture)
{
    if (const char* path = std::getenv("OXRSYS_ENCODER_HANG_MARKER"))
    {
        if (std::FILE* marker = std::fopen(path, "w"))
        {
            std::fprintf(marker, "%s, picture %lld\n", where, static_cast<long long>(picture));
            std::fclose(marker);
        }
    }
    std::fprintf(stderr, "\nENCODER HUNG: no answer for %lld s (%s, picture %lld).\nDo not run this again. Look for "
                 "\"PIPE HANG\" in the kernel log first. This process waits and opens nothing more.\n",
                 static_cast<long long>(kNoAnswer.count()), where, static_cast<long long>(picture));
    std::fflush(nullptr);
    while (true)
    {
        std::this_thread::sleep_for(std::chrono::hours(1));
    }
}

} // namespace encoder_pictures
