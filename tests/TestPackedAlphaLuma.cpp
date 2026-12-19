// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>

#include "PackedAlphaLuma.h"

using namespace oxr::packed_alpha;

namespace
{

struct Matrix
{
    double kr;
    double kb;
};
constexpr Matrix kBt709 = {0.2126, 0.0722};
constexpr Matrix kBt601 = {0.299, 0.114};

struct Rgb
{
    float r, g, b;
};

// What a GPU's external sampler hands the shader for a coded 8-bit limited-range YCbCr sample:
// full-range R'G'B', clamped to [0, 1].
Rgb DecoderRgb(int y, int cb, int cr, Matrix m)
{
    const double yn = (y - 16) / 219.0;
    const double pb = (cb - 128) / 224.0;
    const double pr = (cr - 128) / 224.0;
    const double kg = 1.0 - m.kr - m.kb;
    const double r = yn + 2.0 * (1.0 - m.kr) * pr;
    const double b = yn + 2.0 * (1.0 - m.kb) * pb;
    const double g = (yn - m.kr * r - m.kb * b) / kg;
    auto c = [](double v) { return static_cast<float>(std::clamp(v, 0.0, 1.0)); };
    return {c(r), c(g), c(b)};
}

int CodedLuma(double alpha)
{
    return static_cast<int>(std::lround(16.0 + 219.0 * alpha));
}

struct AlphaError
{
    double fromRed = 0.0;      // the old read: .r of the converted colour
    double fromY = 0.0;        // the coded Y plane (GL_EXT_YUV_target)
    double fromLuma709 = 0.0;  // BT.709 luma of the converted colour
};

// Every alpha code against chroma noise of up to +-noise codes in Cb and Cr.
AlphaError Sweep(int noise, Matrix decoderMatrix)
{
    AlphaError error = {};
    for (int i = 0; i <= 255; ++i)
    {
        const double alpha = i / 255.0;
        const int y = CodedLuma(alpha);
        for (int dcb = -noise; dcb <= noise; ++dcb)
        {
            for (int dcr = -noise; dcr <= noise; ++dcr)
            {
                const Rgb rgb = DecoderRgb(y, 128 + dcb, 128 + dcr, decoderMatrix);
                error.fromRed = std::max(error.fromRed, std::abs(rgb.r - alpha));
                error.fromY = std::max(error.fromY, std::abs(ExpandLimitedLuma(y / 255.0f) - alpha));
                error.fromLuma709 = std::max(error.fromLuma709, std::abs(LumaFromRgb709(rgb.r, rgb.g, rgb.b) - alpha));
            }
        }
    }
    return error;
}

std::string BlitShaderSource()
{
    std::ifstream file(OXRSYS_QUEST_XRAPP_SOURCE);
    REQUIRE(file.good());
    std::stringstream text;
    text << file.rdbuf();
    const std::string source = text.str();
    const std::string begin = "BLIT_FRAGMENT_SHADER_OES = R\"(";
    const size_t start = source.find(begin);
    REQUIRE(start != std::string::npos);
    const size_t end = source.find(")\";", start);
    REQUIRE(end != std::string::npos);
    return source.substr(start + begin.size(), end - start - begin.size());
}

} // namespace

TEST_CASE("Packed alpha read from Y ignores chroma noise", "[quest][passthrough][alpha]")
{
    for (int noise : {0, 2, 4, 8})
    {
        CAPTURE(noise);
        const AlphaError error = Sweep(noise, kBt709);
        CAPTURE(error.fromRed, error.fromY, error.fromLuma709);
        // Y carries alpha to half a limited-range step plus the 8-bit rounding of alpha itself.
        CHECK(error.fromY <= 0.5 / 219.0 + 0.5 / 255.0 + 1e-6);
        CHECK(error.fromLuma709 <= error.fromY + 1e-6 + (noise == 0 ? 0.0 : 0.25 * error.fromRed));
        if (noise >= 4)
        {
            // .r takes 1.5748 x the Cr noise: at +-4 codes that is about 7 alpha codes.
            CHECK(error.fromRed > 6.0 / 255.0);
            CHECK(error.fromY < error.fromRed / 5.0);
        }
    }
}

TEST_CASE("Rebuilt luma stays better than .r when the GPU converts with BT.601", "[quest][passthrough][alpha]")
{
    const AlphaError error = Sweep(4, kBt601);
    CAPTURE(error.fromRed, error.fromLuma709);
    CHECK(error.fromLuma709 < error.fromRed / 2.0);
}

TEST_CASE("The luma sampler lines go after the external image extension", "[quest][passthrough][alpha]")
{
    const char* shader =
        "#version 300 es\n"
        "#extension GL_OES_EGL_image_external_essl3 : require\n"
        "precision highp float;\n";
    const std::string luma = WithLumaSampler(shader);
    CHECK(luma ==
          "#version 300 es\n"
          "#extension GL_OES_EGL_image_external_essl3 : require\n"
          "#extension GL_EXT_YUV_target : require\n"
          "#define OXR_ALPHA_LUMA_SAMPLER 1\n"
          "precision highp float;\n");
    CHECK(WithLumaSampler("#version 300 es\nprecision highp float;\n").empty());
    CHECK(WithLumaSampler(nullptr).empty());
}

TEST_CASE("The Quest blit shader reads packed alpha as this CPU copy does", "[quest][passthrough][alpha]")
{
    const std::string shader = BlitShaderSource();
    REQUIRE_FALSE(WithLumaSampler(shader.c_str()).empty());
    // No packed-alpha read takes .r of the converted colour any more.
    CHECK_FALSE(std::regex_search(shader, std::regex(R"(texture\(uTexture,[^;]*uContentTexelSize\)\.r)")));
    CHECK(shader.find("uniform __samplerExternal2DY2YEXT uAlphaTexture;") != std::string::npos);
    CHECK(shader.find("(y * 255.0 - 16.0) / 219.0") != std::string::npos);
    CHECK(shader.find("vec3(0.2126, 0.7152, 0.0722)") != std::string::npos);
    CHECK(shader.find("return packedAlphaAt(uAlphaOrigin + (packedTexel + 0.5) * uContentTexelSize);") != std::string::npos);
    CHECK(shader.find("return packedAlphaAt(uAlphaOrigin + packedPosition * uContentTexelSize);") != std::string::npos);
}
