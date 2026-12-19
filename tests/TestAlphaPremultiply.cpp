// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "CompositionLayerAlpha.h"
#include "GraphicsTypes.h"

using namespace oxrsys::runtime;

namespace
{

constexpr XrCompositionLayerFlags kSourceAlpha = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
constexpr XrCompositionLayerFlags kUnpremultiplied = XR_COMPOSITION_LAYER_UNPREMULTIPLIED_ALPHA_BIT;

double SrgbToLinear(double v)
{
    v = std::clamp(v, 0.0, 1.0);
    return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4);
}

double LinearToSrgb(double v)
{
    v = std::clamp(v, 0.0, 1.0);
    return v <= 0.0031308 ? v * 12.92 : 1.055 * std::pow(v, 1.0 / 2.4) - 0.055;
}

double Quantize8(double v)
{
    return std::round(std::clamp(v, 0.0, 1.0) * 255.0) / 255.0;
}

using Rgb = std::array<double, 3>;

// One texel of an eye as the app wrote it into a unorm swapchain: sRGB code values, straight or
// premultiplied as its layer flags say, and linear alpha.
struct Texel
{
    Rgb code;
    double alpha;
};

// The runtime's eye colour as the video carries it (8-bit sRGB codes, before the codec), per
// premultiply_kernel in VideoEncoder.mm for a unorm source.
Rgb StreamedCode(const Texel& texel, bool premultiply)
{
    Rgb out = {};
    for (size_t c = 0; c < 3; ++c)
    {
        out[c] = premultiply ? Quantize8(LinearToSrgb(SrgbToLinear(texel.code[c]) * texel.alpha))
                             : Quantize8(texel.code[c]);
    }
    return out;
}

// The Quest client's packed-alpha path (XrApp.cpp blit shader): colour is linearised and taken as
// premultiplied, alpha is raised to the largest linear channel, and the layer is blended premultiplied.
struct ClientPixel
{
    Rgb premultipliedLinear;
    double alpha;
};

ClientPixel ClientReconstruct(const Rgb& code, double streamedAlpha)
{
    ClientPixel pixel = {};
    double maxChannel = 0.0;
    for (size_t c = 0; c < 3; ++c)
    {
        pixel.premultipliedLinear[c] = SrgbToLinear(code[c]);
        maxChannel = std::max(maxChannel, pixel.premultipliedLinear[c]);
    }
    pixel.alpha = std::max(streamedAlpha, maxChannel);
    return pixel;
}

struct EdgeError
{
    double maxAlphaError = 0.0;     // |client alpha - app alpha|
    double maxCompositeError = 0.0; // linear, against the straight-alpha composite over passthrough
    int colourOverAlpha = 0;        // texels whose linear colour exceeds alpha by more than one code
};

// An anti-aliased edge of straight-alpha content: the colour is the stroke's everywhere, as a
// straight-alpha renderer leaves it (alpha 0 does not clear the colour), and alpha ramps 0 -> 1.
EdgeError MeasureEdge(const Rgb& strokeCode, bool premultiply, double passthrough)
{
    EdgeError error = {};
    for (int i = 0; i <= 64; ++i)
    {
        const double appAlpha = Quantize8(i / 64.0);
        const Texel texel = {strokeCode, appAlpha};
        const ClientPixel pixel = ClientReconstruct(StreamedCode(texel, premultiply), appAlpha);
        error.maxAlphaError = std::max(error.maxAlphaError, std::abs(pixel.alpha - appAlpha));
        bool over = false;
        for (size_t c = 0; c < 3; ++c)
        {
            const double ideal = SrgbToLinear(strokeCode[c]) * appAlpha + (1.0 - appAlpha) * passthrough;
            const double shown = pixel.premultipliedLinear[c] + (1.0 - pixel.alpha) * passthrough;
            error.maxCompositeError = std::max(error.maxCompositeError, std::abs(shown - ideal));
            over = over || pixel.premultipliedLinear[c] > appAlpha + 1.0 / 255.0;
        }
        error.colourOverAlpha += over ? 1 : 0;
    }
    return error;
}

} // namespace

TEST_CASE("Only alpha frames of an unpremultiplied projection layer are premultiplied", "[runtime][layers]")
{
    CHECK_FALSE(ShouldPremultiplyStreamedColor(0, false));
    CHECK_FALSE(ShouldPremultiplyStreamedColor(0, true));
    CHECK_FALSE(ShouldPremultiplyStreamedColor(kSourceAlpha, true));
    CHECK_FALSE(ShouldPremultiplyStreamedColor(kSourceAlpha | kUnpremultiplied, false));
    CHECK(ShouldPremultiplyStreamedColor(kSourceAlpha | kUnpremultiplied, true));
    // Alpha-blend environment mode without the source-alpha bit still streams alpha.
    CHECK(ShouldPremultiplyStreamedColor(kUnpremultiplied, true));
}

TEST_CASE("xrEndFrame's layers decide whether a frame's colour is premultiplied", "[runtime][layers]")
{
    constexpr auto opaque = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    constexpr auto alphaBlend = XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND;
    const XrCompositionLayerFlags straight = kSourceAlpha | kUnpremultiplied;

    // Unity's composition layers, BlendType.Alpha: source alpha + unpremultiplied, passthrough on.
    StreamedAlpha alpha = ResolveStreamedAlpha(opaque, true, straight, true, false);
    CHECK(alpha.sourceAlphaProjectionLayer);
    CHECK(alpha.alphaBlend);
    CHECK(alpha.unpremultipliedAlpha);
    // BlendType.Premultiply: no unpremultiplied bit.
    alpha = ResolveStreamedAlpha(opaque, true, kSourceAlpha, true, false);
    CHECK(alpha.alphaBlend);
    CHECK_FALSE(alpha.unpremultipliedAlpha);
    // No passthrough: an opaque frame, its colour untouched.
    alpha = ResolveStreamedAlpha(opaque, true, straight, false, false);
    CHECK_FALSE(alpha.alphaBlend);
    CHECK_FALSE(alpha.unpremultipliedAlpha);
    // Underlays turn the projection's source alpha off.
    alpha = ResolveStreamedAlpha(opaque, true, straight, true, true);
    CHECK_FALSE(alpha.sourceAlphaProjectionLayer);
    CHECK_FALSE(alpha.unpremultipliedAlpha);
    // Alpha-blend environment mode streams alpha without the source-alpha bit.
    alpha = ResolveStreamedAlpha(alphaBlend, true, kUnpremultiplied, true, false);
    CHECK(alpha.alphaBlend);
    CHECK(alpha.unpremultipliedAlpha);
    // Quads only: nothing streamed, nothing to premultiply.
    alpha = ResolveStreamedAlpha(alphaBlend, false, straight, true, false);
    CHECK_FALSE(alpha.unpremultipliedAlpha);

    FrameSource frame = {};
    frame.SetStreamedAlpha(true, true);
    CHECK(frame.alphaBlend);
    CHECK(frame.unpremultipliedAlpha);
    frame.SetStreamedAlpha(false, true);
    CHECK_FALSE(frame.alphaBlend);
    CHECK_FALSE(frame.unpremultipliedAlpha);
    frame.SetStreamedAlpha(true, true);
    frame.Reset();
    CHECK_FALSE(frame.unpremultipliedAlpha);
}

TEST_CASE("Premultiplying straight colour removes the bright opaque edges on the Quest", "[runtime][layers]")
{
    const std::vector<Rgb> strokes = {
        {1.0, 1.0, 1.0},       // white UI text
        {1.0, 0.2, 0.0},       // saturated orange
        {0.5, 0.5, 0.5},       // mid grey
    };
    for (const Rgb& stroke : strokes)
    {
        for (double passthrough : {0.0, 0.2, 0.8})
        {
            CAPTURE(stroke[0], stroke[1], stroke[2], passthrough);
            const EdgeError straight = MeasureEdge(stroke, false, passthrough);
            const EdgeError premultiplied = MeasureEdge(stroke, true, passthrough);
            CAPTURE(straight.maxAlphaError, straight.maxCompositeError, straight.colourOverAlpha);
            CAPTURE(premultiplied.maxAlphaError, premultiplied.maxCompositeError, premultiplied.colourOverAlpha);

            // Sent straight, the edge turns opaque: near alpha 0 the client's alpha rises to the stroke's
            // brightest linear channel (1.0 for white, 0.21 for mid grey).
            const double brightest = std::max({SrgbToLinear(stroke[0]), SrgbToLinear(stroke[1]), SrgbToLinear(stroke[2])});
            CHECK(straight.maxAlphaError >= brightest - 1.0 / 255.0);
            CHECK(straight.maxCompositeError > 0.15);
            CHECK(straight.colourOverAlpha > 10);
            // Premultiplied, only 8-bit quantisation is left.
            CHECK(premultiplied.maxAlphaError <= 2.0 / 255.0);
            CHECK(premultiplied.maxCompositeError <= 3.0 / 255.0);
            CHECK(premultiplied.colourOverAlpha == 0);
        }
    }
}

TEST_CASE("Premultiplied colour stays put when the layer is premultiplied already", "[runtime][layers]")
{
    // A premultiplied app's texel is unchanged by the runtime and read back exactly by the client.
    for (int i = 0; i <= 255; ++i)
    {
        const double alpha = i / 255.0;
        const Texel texel = {{Quantize8(LinearToSrgb(alpha)), Quantize8(LinearToSrgb(0.5 * alpha)), 0.0}, alpha};
        const Rgb code = StreamedCode(texel, false);
        const ClientPixel pixel = ClientReconstruct(code, alpha);
        CAPTURE(i);
        CHECK(std::abs(pixel.alpha - alpha) <= 2.0 / 255.0);
    }
}
