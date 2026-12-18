// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "VideoInputFormat.h"

#include <cmath>

using namespace oxrsys::video;

TEST_CASE("encoder_input nv12 is granted only for plain 8-bit sessions of even size", "[encoder_input]")
{
    CHECK_FALSE(ChooseEncoderInput("bgra", false, false, false, 2272, 1264).nv12);
    CHECK(ChooseEncoderInput("bgra", false, false, false, 2272, 1264).reason == EncoderInputReason::BgraAsked);
    CHECK(ChooseEncoderInput("", false, false, false, 2272, 1264).reason == EncoderInputReason::BgraAsked);

    const EncoderInputDecision granted = ChooseEncoderInput("nv12", false, false, false, 2272, 1264);
    CHECK(granted.nv12);
    CHECK(granted.reason == EncoderInputReason::Nv12);

    CHECK(ChooseEncoderInput("nv12", true, false, false, 2272, 1264).reason == EncoderInputReason::Foveation);
    CHECK(ChooseEncoderInput("nv12", false, true, false, 2272, 1264).reason == EncoderInputReason::PackedAlpha);
    CHECK(ChooseEncoderInput("nv12", false, false, true, 2272, 1264).reason == EncoderInputReason::TenBit);
    // An odd eye width (2270 / 2 = 1135) or an odd height cannot hold 2x2 chroma blocks per eye.
    CHECK(ChooseEncoderInput("nv12", false, false, false, 2270, 1264).reason == EncoderInputReason::Dimensions);
    CHECK(ChooseEncoderInput("nv12", false, false, false, 2272, 1263).reason == EncoderInputReason::Dimensions);
    CHECK(ChooseEncoderInput("nv12", false, false, false, 0, 1264).reason == EncoderInputReason::Dimensions);
    // The Quest Link encoder keeps BGRA; with "bgra" asked the reason stays BgraAsked.
    CHECK(ChooseEncoderInput("nv12", false, false, false, 2272, 1264, true).reason == EncoderInputReason::QuestLink);
    CHECK(ChooseEncoderInput("bgra", false, false, false, 2272, 1264, true).reason == EncoderInputReason::BgraAsked);
    for (EncoderInputReason reason : {EncoderInputReason::BgraAsked, EncoderInputReason::Nv12,
                                      EncoderInputReason::Foveation, EncoderInputReason::PackedAlpha,
                                      EncoderInputReason::TenBit, EncoderInputReason::Dimensions,
                                      EncoderInputReason::QuestLink})
    {
        CHECK(DescribeEncoderInput(reason)[0] != '\0');
    }
}

TEST_CASE("BT.709 video range matches the standard's code values", "[encoder_input]")
{
    struct Case
    {
        double r, g, b;
        int y, cb, cr;
    };
    // ITU-R BT.709 / BT.601-style 8-bit video-range code values for the primaries and the grey axis.
    const Case cases[] = {
        {0.0, 0.0, 0.0, 16, 128, 128},  // black
        {1.0, 1.0, 1.0, 235, 128, 128}, // white
        {0.5, 0.5, 0.5, 126, 128, 128}, // mid grey: 16 + 109.5
        {1.0, 0.0, 0.0, 63, 102, 240},  // red
        {0.0, 1.0, 0.0, 173, 42, 26},   // green
        {0.0, 0.0, 1.0, 32, 240, 118},  // blue
    };
    for (const Case& c : cases)
    {
        const VideoRangeCodes codes = Bt709VideoRange(c.r, c.g, c.b);
        CHECK(ToCode8(codes.y) == c.y);
        CHECK(ToCode8(codes.cb) == c.cb);
        CHECK(ToCode8(codes.cr) == c.cr);
    }
    // Out-of-range input is clamped, never wrapped.
    CHECK(ToCode8(Bt709VideoRange(2.0, -1.0, 0.0).y) == 63);
    CHECK(ToCode8(-3.0) == 0);
    CHECK(ToCode8(300.0) == 255);
}

TEST_CASE("NV12 chroma is the BT.709 chroma of the 2x2 block's average", "[encoder_input]")
{
    // Two red and two blue pixels: chroma of magenta at half intensity per channel, luma per pixel.
    const double rgb[4][3] = {{1, 0, 0}, {0, 0, 1}, {0, 0, 1}, {1, 0, 0}};
    const Nv12Block block = ReferenceNv12Block(rgb);
    CHECK(block.y[0] == 63);
    CHECK(block.y[1] == 32);
    CHECK(block.y[2] == 32);
    CHECK(block.y[3] == 63);
    const VideoRangeCodes average = Bt709VideoRange(0.5, 0.0, 0.5);
    CHECK(block.cb == ToCode8(average.cb));
    CHECK(block.cr == ToCode8(average.cr));
    // The conversion is linear in R'G'B', so this also equals the mean of the four pixels' own chroma codes.
    CHECK(std::abs((int)block.cb - (102 + 240 + 240 + 102) / 4) <= 1);

    const double grey[4][3] = {{0.2, 0.2, 0.2}, {0.4, 0.4, 0.4}, {0.6, 0.6, 0.6}, {0.8, 0.8, 0.8}};
    const Nv12Block greyBlock = ReferenceNv12Block(grey);
    CHECK(greyBlock.cb == 128);
    CHECK(greyBlock.cr == 128);
    CHECK(greyBlock.y[0] == ToCode8(16 + 219 * 0.2));
    CHECK(greyBlock.y[3] == ToCode8(16 + 219 * 0.8));
}
