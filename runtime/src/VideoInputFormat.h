// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

// encoder_input: which pixel format the encoder session is fed, and the BT.709 video-range conversion the
// Metal copy kernel performs for "nv12" (video_copy_nv12_kernel in VideoCopyShader.h). Plain C++, so the
// decision and the conversion's reference can be unit-tested without Metal or VideoToolbox.
//
// Why: the Apple hardware HEVC/H.264 encoder takes only 4:2:0 input (its VideoEncoderPixelBufferAttributes list
// 420v, 420f and compressed 4:2:0 variants). A BGRA surface is converted by VideoToolbox inside the encode, about
// 1.2 ms per 2272x1264 frame on an M3 Pro. The copy kernel already touches every pixel, so it can write 4:2:0.
namespace oxrsys::video
{

enum class EncoderInputReason
{
    BgraAsked,     // encoder_input = "bgra"
    Nv12,          // NV12 in use
    Foveation,     // foveated encoding writes BGRA through its own kernel
    PackedAlpha,   // the alpha rows are packed by a BGRA kernel
    TenBit,        // HEVC Main10 asked: 8-bit 4:2:0 would throw the extra bits away
    Dimensions,    // 4:2:0 needs an even height and an even eye width (frame width a multiple of 4)
    QuestLink,     // the Quest Link (USB) encoder: its decoder is Meta's and has not been tried with NV12 input
};

struct EncoderInputDecision
{
    bool nv12 = false;
    EncoderInputReason reason = EncoderInputReason::BgraAsked;
};

inline EncoderInputDecision ChooseEncoderInput(const std::string& setting, bool foveation, bool packedAlpha,
                                               bool tenBitHevc, uint32_t frameWidth, uint32_t frameHeight,
                                               bool questLink = false)
{
    if (setting != "nv12")
    {
        return {false, EncoderInputReason::BgraAsked};
    }
    if (questLink)
    {
        return {false, EncoderInputReason::QuestLink};
    }
    if (foveation)
    {
        return {false, EncoderInputReason::Foveation};
    }
    if (packedAlpha)
    {
        return {false, EncoderInputReason::PackedAlpha};
    }
    if (tenBitHevc)
    {
        return {false, EncoderInputReason::TenBit};
    }
    if (frameWidth == 0 || frameHeight == 0 || frameWidth % 4 != 0 || frameHeight % 2 != 0)
    {
        return {false, EncoderInputReason::Dimensions};
    }
    return {true, EncoderInputReason::Nv12};
}

inline const char* DescribeEncoderInput(EncoderInputReason reason)
{
    switch (reason)
    {
        case EncoderInputReason::BgraAsked: return "BGRA (encoder_input = \"bgra\")";
        case EncoderInputReason::Nv12: return "NV12 BT.709 video range, written by the copy kernel";
        case EncoderInputReason::Foveation: return "BGRA: encoder_input = \"nv12\" is not used with foveated encoding";
        case EncoderInputReason::PackedAlpha: return "BGRA: encoder_input = \"nv12\" is not used with packed alpha";
        case EncoderInputReason::TenBit: return "BGRA: encoder_input = \"nv12\" is not used for HEVC Main10";
        case EncoderInputReason::Dimensions:
            return "BGRA: encoder_input = \"nv12\" needs an even height and a width that is a multiple of 4";
        case EncoderInputReason::QuestLink: return "BGRA: encoder_input = \"nv12\" is not used for Quest Link";
    }
    return "BGRA";
}

// BT.709, video (limited) range, 8-bit code values before rounding, from gamma-encoded R'G'B' in 0..1:
// Y = 16 + 219 Y', Cb = 128 + 224 (B' - Y') / 1.8556, Cr = 128 + 224 (R' - Y') / 1.5748,
// Y' = 0.2126 R' + 0.7152 G' + 0.0722 B'. The kernel computes the same in float.
struct VideoRangeCodes
{
    double y = 0.0;
    double cb = 0.0;
    double cr = 0.0;
};

constexpr double kBt709Kr = 0.2126;
constexpr double kBt709Kb = 0.0722;

inline VideoRangeCodes Bt709VideoRange(double r, double g, double b)
{
    r = std::clamp(r, 0.0, 1.0);
    g = std::clamp(g, 0.0, 1.0);
    b = std::clamp(b, 0.0, 1.0);
    const double luma = kBt709Kr * r + (1.0 - kBt709Kr - kBt709Kb) * g + kBt709Kb * b;
    VideoRangeCodes codes;
    codes.y = 16.0 + 219.0 * luma;
    codes.cb = 128.0 + 224.0 * (b - luma) / (2.0 * (1.0 - kBt709Kb));
    codes.cr = 128.0 + 224.0 * (r - luma) / (2.0 * (1.0 - kBt709Kr));
    return codes;
}

inline uint8_t ToCode8(double value)
{
    return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 255.0)));
}

// One 2x2 block as the kernel writes it: Y per pixel, Cb/Cr from the average of the four R'G'B' values
// (chroma sited at the centre of the block). rgb holds the four pixels row by row, three values each.
struct Nv12Block
{
    uint8_t y[4] = {};
    uint8_t cb = 0;
    uint8_t cr = 0;
};

inline Nv12Block ReferenceNv12Block(const double rgb[4][3])
{
    Nv12Block block;
    double sum[3] = {0.0, 0.0, 0.0};
    for (int i = 0; i < 4; ++i)
    {
        block.y[i] = ToCode8(Bt709VideoRange(rgb[i][0], rgb[i][1], rgb[i][2]).y);
        for (int c = 0; c < 3; ++c)
        {
            sum[c] += std::clamp(rgb[i][c], 0.0, 1.0);
        }
    }
    const VideoRangeCodes average = Bt709VideoRange(sum[0] / 4.0, sum[1] / 4.0, sum[2] / 4.0);
    block.cb = ToCode8(average.cb);
    block.cr = ToCode8(average.cr);
    return block;
}

} // namespace oxrsys::video
