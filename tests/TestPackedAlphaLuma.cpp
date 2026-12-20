// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <regex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "PackedAlphaLuma.h"

using namespace oxr::packed_alpha;

namespace
{

// ─── The blit shader's packed-alpha read, run on the CPU ─────────────────────
// QuestBlitAlpha.inc is the shader's own `#ifdef OXR_ALPHA_LUMA_SAMPLER ... #endif` block, cut out of
// XrApp.cpp at configure time (CMakeLists.txt). The few GLSL types and built-ins it uses are given here,
// so the shader's text itself runs against a test picture: once as the Y-plane read, once as the fallback.
namespace glsl
{

struct vec3
{
    float r, g, b;
};
float dot(vec3 a, vec3 b) { return a.r * b.r + a.g * b.g + a.b * b.b; }

struct vec4
{
    float r, g, b, a;
    vec3 rgb;
    vec4(float r_, float g_, float b_, float a_) : r(r_), g(g_), b(b_), a(a_), rgb{r_, g_, b_} {}
};

struct vec2
{
    float x, y;
    vec2(double x_, double y_) : x(static_cast<float>(x_)), y(static_cast<float>(y_)) {}
};
vec2 operator/(vec2 a, vec2 b) { return {a.x / b.x, a.y / b.y}; }
vec2 operator-(vec2 a, double b) { return {a.x - b, a.y - b}; }
vec2 operator-(vec2 a, vec2 b) { return {a.x - b.x, a.y - b.y}; }
vec2 floor(vec2 a) { return {std::floor(a.x), std::floor(a.y)}; }

struct ivec2
{
    int x, y;
    ivec2(int x_, int y_) : x(x_), y(y_) {}
    explicit ivec2(int v) : x(v), y(v) {}
    explicit ivec2(vec2 v) : x(static_cast<int>(v.x)), y(static_cast<int>(v.y)) {}
};
ivec2 operator+(ivec2 a, ivec2 b) { return {a.x + b.x, a.y + b.y}; }
ivec2 operator-(ivec2 a, int b) { return {a.x - b, a.y - b}; }
ivec2 clamp(ivec2 v, ivec2 lo, ivec2 hi) { return {std::clamp(v.x, lo.x, hi.x), std::clamp(v.y, lo.y, hi.y)}; }

float clamp(double v, double lo, double hi) { return static_cast<float>(std::clamp(v, lo, hi)); }
float mix(float a, float b, float t) { return a * (1.0f - t) + b * t; }

// A test picture: coded 8-bit limited-range Y, Cb, Cr per pixel (4:4:4 is enough here).
struct Picture
{
    int width = 0;
    int height = 0;
    std::vector<uint8_t> y, cb, cr;
};

struct Sampler
{
    const Picture* picture = nullptr;
};

// __samplerExternal2DY2YEXT: raw codes, Y in r, U in g, V in b.
ivec2 textureSize(const Sampler& s, int) { return {s.picture->width, s.picture->height}; }
vec4 texelFetch(const Sampler& s, ivec2 p, int)
{
    const size_t i = static_cast<size_t>(p.y) * s.picture->width + p.x;
    return {s.picture->y[i] / 255.0f, s.picture->cb[i] / 255.0f, s.picture->cr[i] / 255.0f, 1.0f};
}

// samplerExternalOES: the decoder's BT.709 limited -> full range RGB, clamped, nearest sample.
vec4 texture(const Sampler& s, vec2 uv)
{
    const int x = std::clamp(static_cast<int>(uv.x * s.picture->width), 0, s.picture->width - 1);
    const int y = std::clamp(static_cast<int>(uv.y * s.picture->height), 0, s.picture->height - 1);
    const size_t i = static_cast<size_t>(y) * s.picture->width + x;
    const double yn = (s.picture->y[i] - 16) / 219.0;
    const double pb = (s.picture->cb[i] - 128) / 224.0;
    const double pr = (s.picture->cr[i] - 128) / 224.0;
    const double r = yn + 1.5748 * pr;
    const double b = yn + 1.8556 * pb;
    const double g = (yn - 0.2126 * r - 0.0722 * b) / 0.7152;
    auto c = [](double v) { return static_cast<float>(std::clamp(v, 0.0, 1.0)); };
    return {c(r), c(g), c(b), 1.0f};
}

Sampler uAlphaTexture;
Sampler uTexture;
vec2 uContentTexelSize{1.0, 1.0};

namespace luma
{
#define OXR_ALPHA_LUMA_SAMPLER 1
#include "QuestBlitAlpha.inc"
#undef OXR_ALPHA_LUMA_SAMPLER
} // namespace luma

namespace rgb
{
#include "QuestBlitAlpha.inc"
} // namespace rgb

} // namespace glsl

using ShaderRead = std::function<float(float u, float v)>;

ShaderRead UseShader(const glsl::Picture& picture, bool lumaSampler)
{
    glsl::uAlphaTexture.picture = &picture;
    glsl::uTexture.picture = &picture;
    glsl::uContentTexelSize = glsl::vec2(1.0 / picture.width, 1.0 / picture.height);
    if (lumaSampler)
    {
        return [](float u, float v) { return glsl::luma::packedAlphaAt(glsl::vec2(u, v)); };
    }
    return [](float u, float v) { return glsl::rgb::packedAlphaAt(glsl::vec2(u, v)); };
}

// The self-test picture of XrApp::MeasurePackedAlphaRead (chroma at its 4:2:0 positions).
glsl::Picture SelfTestPicture()
{
    glsl::Picture picture;
    picture.width = kSelfTestWidth;
    picture.height = kSelfTestHeight;
    for (uint32_t y = 0; y < kSelfTestHeight; ++y)
    {
        for (uint32_t x = 0; x < kSelfTestWidth; ++x)
        {
            picture.y.push_back(SelfTestLuma(x, y));
            picture.cb.push_back(SelfTestChroma(x / 2, y / 2, 1));
            picture.cr.push_back(SelfTestChroma(x / 2, y / 2, 2));
        }
    }
    return picture;
}

// ─── A decoder model for the noise sweep ─────────────────────────────────────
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
    double fromRed = 0.0;
    double fromY = 0.0;
    double fromLuma709 = 0.0;
};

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

std::string ReadFile(const char* path)
{
    std::ifstream file(path);
    REQUIRE(file.good());
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

// Code without comments, whitespace runs as one space.
std::string CodeOnly(const std::string& source)
{
    std::string code = std::regex_replace(source, std::regex(R"(/\*[\s\S]*?\*/)"), " ");
    code = std::regex_replace(code, std::regex(R"(//[^\n]*)"), " ");
    return std::regex_replace(code, std::regex(R"(\s+)"), " ");
}

// The blit quad of XrApp.cpp, read from its source: x, y (NDC) and u, v per vertex, two triangles.
std::vector<float> BlitQuadVertices()
{
    const std::string code = CodeOnly(ReadFile(OXRSYS_QUEST_XRAPP_SOURCE));
    const std::string start = "float quadVertices[] = {";
    const size_t begin = code.find(start);
    REQUIRE(begin != std::string::npos);
    const size_t end = code.find("};", begin);
    REQUIRE(end != std::string::npos);
    std::stringstream list(code.substr(begin + start.size(), end - begin - start.size()));
    std::vector<float> values;
    for (std::string item; std::getline(list, item, ',');)
    {
        if (item.find_first_not_of(' ') != std::string::npos)
        {
            values.push_back(std::stof(item));
        }
    }
    REQUIRE(values.size() == 24);
    return values;
}

// What the self-test's draw reads back, as XrApp::MeasurePackedAlphaRead does it: the blit quad drawn over a
// kSelfTestWidth x kSelfTestHeight viewport at (0, 0), the read at every pixel centre at the uv the quad
// interpolates there, then glReadPixels from (0, 0) as 8-bit red, so the first row is the bottom one.
std::vector<uint8_t> SelfTestReadback(const ShaderRead& read)
{
    const std::vector<float> quad = BlitQuadVertices();
    std::vector<uint8_t> rgba(kSelfTestWidth * kSelfTestHeight * 4, 0);
    for (uint32_t row = 0; row < kSelfTestHeight; ++row)
    {
        for (uint32_t x = 0; x < kSelfTestWidth; ++x)
        {
            // Window coordinates have y up from the bottom row, as glReadPixels returns them.
            const float px = 2.0f * (x + 0.5f) / kSelfTestWidth - 1.0f;
            const float py = 2.0f * (row + 0.5f) / kSelfTestHeight - 1.0f;
            bool covered = false;
            for (int t = 0; t < 2 && !covered; ++t)
            {
                const float* a = &quad[t * 12];
                const float* b = a + 4;
                const float* c = a + 8;
                const float area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
                const float wb = ((px - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (py - a[1])) / area;
                const float wc = ((b[0] - a[0]) * (py - a[1]) - (px - a[0]) * (b[1] - a[1])) / area;
                const float wa = 1.0f - wb - wc;
                if (wa < 0.0f || wb < 0.0f || wc < 0.0f)
                {
                    continue;
                }
                covered = true;
                const float u = wa * a[2] + wb * b[2] + wc * c[2];
                const float v = wa * a[3] + wb * b[3] + wc * c[3];
                const float alpha = read(u, v);
                rgba[(row * kSelfTestWidth + x) * 4] =
                    static_cast<uint8_t>(std::lround(std::clamp(alpha, 0.0f, 1.0f) * 255.0f));
            }
            REQUIRE(covered);
        }
    }
    return rgba;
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

TEST_CASE("The blit shader's Y-plane read gives the coded alpha, bilinear between samples",
          "[quest][passthrough][alpha]")
{
    const glsl::Picture picture = SelfTestPicture();
    const ShaderRead shader = UseShader(picture, true);
    for (uint32_t y = 0; y < kSelfTestHeight; ++y)
    {
        for (uint32_t x = 0; x + 1 < kSelfTestWidth; ++x)
        {
            CAPTURE(x, y);
            const float v = (y + 0.5f) / kSelfTestHeight;
            // At a sample's centre: that sample, expanded; halfway: the mean of two neighbours.
            CHECK(std::abs(shader((x + 0.5f) / kSelfTestWidth, v) - SelfTestExpectedAlpha(x, y)) < 1e-5f);
            const float halfway = 0.5f * (SelfTestExpectedAlpha(x, y) + SelfTestExpectedAlpha(x + 1, y));
            CHECK(std::abs(shader((x + 1.0f) / kSelfTestWidth, v) - halfway) < 1e-5f);
            if (y + 1 < kSelfTestHeight)
            {
                const float halfwayDown = 0.5f * (SelfTestExpectedAlpha(x, y) + SelfTestExpectedAlpha(x, y + 1));
                CHECK(std::abs(shader((x + 0.5f) / kSelfTestWidth, (y + 1.0f) / kSelfTestHeight) - halfwayDown) < 1e-5f);
            }
            // The CPU copy agrees with the shader everywhere.
            for (float t : {0.1f, 0.37f, 0.8f})
            {
                const float u = (x + 0.5f + t) / kSelfTestWidth;
                CHECK(std::abs(shader(u, v) - PackedAlphaAtY(picture.y.data(), picture.width, picture.width,
                                                             picture.height, u, v, 1.0f / picture.width,
                                                             1.0f / picture.height)) < 1e-5f);
            }
        }
    }
}

TEST_CASE("The self-test passes the shader's Y-plane read and fails broken reads",
          "[quest][passthrough][alpha]")
{
    const glsl::Picture picture = SelfTestPicture();
    const float yPlane = SelfTestMaxError(SelfTestReadback(UseShader(picture, true)).data(), kSelfTestWidth, kSelfTestHeight);
    CAPTURE(yPlane);
    CHECK(yPlane <= kSelfTestTolerance);

    // Reads the self-test must catch on the device: half a texel off, chroma instead of luma, no range
    // expansion, the decoder's red (the old read).
    auto at = [&](int x, int y) {
        return std::clamp(x, 0, picture.width - 1) + std::clamp(y, 0, picture.height - 1) * picture.width;
    };
    const std::vector<std::pair<const char*, ShaderRead>> broken = {
        {"half texel", [&](float u, float v) {
             return PackedAlphaAtY(picture.y.data(), picture.width, picture.width, picture.height, u + 0.5f / picture.width,
                                   v, 1.0f / picture.width, 1.0f / picture.height);
         }},
        {"half texel down", [&](float u, float v) {
             return PackedAlphaAtY(picture.y.data(), picture.width, picture.width, picture.height, u,
                                   v + 0.5f / picture.height, 1.0f / picture.width, 1.0f / picture.height);
         }},
        {"chroma", [&](float u, float v) {
             return ExpandLimitedLuma(picture.cb[at(int(u * picture.width), int(v * picture.height))] / 255.0f);
         }},
        {"no expansion", [&](float u, float v) {
             return picture.y[at(int(u * picture.width), int(v * picture.height))] / 255.0f;
         }},
        {"red", [&](float u, float v) { return glsl::texture(glsl::uTexture, glsl::vec2(u, v)).r; }},
        {"upside down", [&](float u, float v) {
             return PackedAlphaAtY(picture.y.data(), picture.width, picture.width, picture.height, u, 1.0f - v,
                                   1.0f / picture.width, 1.0f / picture.height);
         }},
    };
    for (const auto& [name, read] : broken)
    {
        const float error = SelfTestMaxError(SelfTestReadback(read).data(), kSelfTestWidth, kSelfTestHeight);
        CAPTURE(name, error);
        CHECK(error > 3.0f * kSelfTestTolerance);
    }
}

TEST_CASE("The blit shader's fallback read is BT.709 luma of the decoded colour", "[quest][passthrough][alpha]")
{
    // Neutral chroma: luma is exact. Chroma noise of +-6 codes: within 4 codes (where a channel clips),
    // where the decoder's red is off by several times more.
    for (int noise : {0, 6})
    {
        glsl::Picture picture;
        picture.width = 256;
        picture.height = 1;
        for (int x = 0; x < 256; ++x)
        {
            picture.y.push_back(static_cast<uint8_t>(CodedLuma(x / 255.0)));
            picture.cb.push_back(static_cast<uint8_t>(128 + (x % 2 ? noise : -noise)));
            picture.cr.push_back(static_cast<uint8_t>(128 + (x % 3 == 0 ? noise : -noise)));
        }
        const ShaderRead shader = UseShader(picture, false);
        float maxError = 0.0f;
        float redError = 0.0f;
        for (int x = 0; x < 256; ++x)
        {
            const float u = (x + 0.5f) / 256.0f;
            maxError = std::max(maxError, std::abs(shader(u, 0.5f) - x / 255.0f));
            redError = std::max(redError, std::abs(glsl::texture(glsl::uTexture, glsl::vec2(u, 0.5)).r - x / 255.0f));
        }
        CAPTURE(noise, maxError, redError);
        CHECK(maxError <= (noise == 0 ? 1.5f : 4.0f) / 255.0f);
        if (noise > 0)
        {
            CHECK(redError > 3.0f * maxError);
        }
    }
}

TEST_CASE("The Y plane is used only when it is built and its self-test passes, or is forced",
          "[quest][passthrough][alpha]")
{
    CHECK(ParseAlphaReadSetting(nullptr) == AlphaReadSetting::Auto);
    CHECK(ParseAlphaReadSetting("") == AlphaReadSetting::Auto);
    CHECK(ParseAlphaReadSetting("rgb") == AlphaReadSetting::ForceRgb);
    CHECK(ParseAlphaReadSetting("y") == AlphaReadSetting::ForceY);
    CHECK(ParseAlphaReadSetting("Y ") == AlphaReadSetting::Auto);
    CHECK(std::string(AlphaReadSettingName(AlphaReadSetting::ForceRgb)) == "rgb");

    const auto autoSetting = AlphaReadSetting::Auto;
    CHECK(ChooseAlphaRead(autoSetting, true, 0.0f) == AlphaRead::YPlane);
    CHECK(ChooseAlphaRead(autoSetting, true, kSelfTestTolerance) == AlphaRead::YPlane);
    CHECK(ChooseAlphaRead(autoSetting, true, kSelfTestTolerance * 1.01f) == AlphaRead::Luma709);
    CHECK(ChooseAlphaRead(autoSetting, true, -1.0f) == AlphaRead::Luma709); // could not run
    CHECK(ChooseAlphaRead(autoSetting, false, 0.0f) == AlphaRead::Luma709); // no extension / no program
    CHECK(ChooseAlphaRead(AlphaReadSetting::ForceRgb, true, 0.0f) == AlphaRead::Luma709);
    CHECK(ChooseAlphaRead(AlphaReadSetting::ForceY, true, 1.0f) == AlphaRead::YPlane);
    CHECK(ChooseAlphaRead(AlphaReadSetting::ForceY, false, 0.0f) == AlphaRead::Luma709);
}

TEST_CASE("The luma sampler lines go after the external image extension", "[quest][passthrough][alpha]")
{
    const char* shader =
        "#version 300 es\n"
        "#extension GL_OES_EGL_image_external_essl3 : require\n"
        "precision highp float;\n";
    CHECK(WithLumaSampler(shader) ==
          "#version 300 es\n"
          "#extension GL_OES_EGL_image_external_essl3 : require\n"
          "#extension GL_EXT_YUV_target : require\n"
          "#define OXR_ALPHA_LUMA_SAMPLER 1\n"
          "precision highp float;\n");
    CHECK(WithLumaSampler("#version 300 es\nprecision highp float;\n").empty());
    CHECK(WithLumaSampler(nullptr).empty());
}

TEST_CASE("XrApp wires the packed-alpha read as the tests assume", "[quest][passthrough][alpha]")
{
    // What the host cannot run, checked in the code without its comments. On the headset the
    // self-test covers the same ground.
    const std::string source = ReadFile(OXRSYS_QUEST_XRAPP_SOURCE);
    const std::string code = CodeOnly(source);
    const size_t shaderStart = code.find("BLIT_FRAGMENT_SHADER_OES = R\"(");
    REQUIRE(shaderStart != std::string::npos);
    const std::string shader = code.substr(shaderStart, code.find(")\";", shaderStart) - shaderStart);
    REQUIRE_FALSE(WithLumaSampler(source.c_str()).empty());
    // No packed-alpha read takes .r of the converted colour; both reads go through packedAlphaAt.
    CHECK_FALSE(std::regex_search(shader, std::regex(R"(texture\(uTexture,[^;]*uContentTexelSize\)\.r)")));
    CHECK(shader.find("return packedAlphaAt(uAlphaOrigin + (packedTexel + 0.5) * uContentTexelSize);") != std::string::npos);
    CHECK(shader.find("return packedAlphaAt(uAlphaOrigin + packedPosition * uContentTexelSize);") != std::string::npos);
    CHECK(shader.find("uniform __samplerExternal2DY2YEXT uAlphaTexture;") != std::string::npos);
    CHECK(shader.find("if (uAlphaSelfTest != 0) { fragColor = vec4(packedAlphaAt(vUV), 0.0, 0.0, 1.0); return; }") !=
          std::string::npos);
    // The self-test's draw and readback, as SelfTestReadback models them.
    CHECK(code.find("glViewport(0, 0, kSelfTestWidth, kSelfTestHeight);") != std::string::npos);
    CHECK(code.find("glBindVertexArray(blitVao_); glDrawArrays(GL_TRIANGLES, 0, 6); glBindVertexArray(0); "
                    "glUniform1i(blitAlphaSelfTestUniform_, 0); std::vector<uint8_t> pixels(kSelfTestWidth * kSelfTestHeight * 4); "
                    "glReadPixels(0, 0, kSelfTestWidth, kSelfTestHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data()); "
                    "maxError = SelfTestMaxError(pixels.data(), kSelfTestWidth, kSelfTestHeight);") != std::string::npos);
    CHECK(code.find("layout(location = 0) in vec2 aPos; layout(location = 1) in vec2 aUV; out vec2 vUV; "
                    "void main() { vUV = aUV; gl_Position = vec4(aPos, 0.0, 1.0); }") != std::string::npos);
    CHECK(code.find("glBindVertexArray(blitVao_); glBindBuffer(GL_ARRAY_BUFFER, blitVbo_); "
                    "glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), quadVertices, GL_STATIC_DRAW);") != std::string::npos);
    CHECK(code.find("glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);") != std::string::npos);
    CHECK(code.find("glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));") !=
          std::string::npos);
    // The Y-plane sampler's unit, and the picture bound to it.
    CHECK(code.find("glUniform1i(blitAlphaTextureUniform_, packed_alpha::kAlphaTextureUnit);") != std::string::npos);
    CHECK(code.find("glActiveTexture(GL_TEXTURE0 + packed_alpha::kAlphaTextureUnit); "
                    "glBindTexture(GL_TEXTURE_EXTERNAL_OES, texture);") != std::string::npos);
    CHECK(code.find("BindBlitVideoTexture(videoTexture_);") != std::string::npos);
    // The choice goes through ChooseAlphaRead with the measured self-test, and a failed Y plane is replaced.
    CHECK(code.find("packed_alpha::ChooseAlphaRead(alphaReadSetting_, lumaCandidate, yPlaneError)") != std::string::npos);
    CHECK(code.find("if (lumaCandidate && !keepLumaSampler) { GLuint plainProgram = CreateBlitProgram(BLIT_FRAGMENT_SHADER_OES);") !=
          std::string::npos);
    CHECK(code.find("HasGlExtension(packed_alpha::kLumaSamplerExtension)") != std::string::npos);
}
