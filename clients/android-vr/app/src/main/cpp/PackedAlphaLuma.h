// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

// How the Quest client reads the packed alpha rows. The runtime writes alpha as grey, so it is the
// luma (Y) of the picture and its chroma is only codec noise. CPU copy of the blit shader's
// packedAlphaAt (XrApp.cpp) for the host tests; change both together.
namespace oxr::packed_alpha
{

// GL_EXT_YUV_target gives the shader the coded Y plane (__samplerExternal2DY2YEXT).
constexpr const char* kLumaSamplerExtension = "GL_EXT_YUV_target";
constexpr const char* kExternalImageExtensionLine = "#extension GL_OES_EGL_image_external_essl3 : require\n";
constexpr const char* kLumaSamplerLines =
    "#extension GL_EXT_YUV_target : require\n"
    "#define OXR_ALPHA_LUMA_SAMPLER 1\n";

// The blit shader with the Y-plane alpha read switched on, or "" if the shader has no line to put it after.
inline std::string WithLumaSampler(const char* shaderSource)
{
    const std::string source = shaderSource != nullptr ? shaderSource : "";
    const size_t at = source.find(kExternalImageExtensionLine);
    if (at == std::string::npos)
    {
        return {};
    }
    std::string result = source;
    result.insert(at + std::strlen(kExternalImageExtensionLine), kLumaSamplerLines);
    return result;
}

// A coded 8-bit limited-range luma sample (normalised code / 255) to alpha. 8 bits only: the Quest
// client does not advertise CLIENT_CAPABILITY_TEN_BIT_ENCODING, so it never gets HEVC Main10. A 10-bit
// stream would come as P010 (code << 6 in 16 bits) and need (code10 - 64) / 876 instead.
inline float ExpandLimitedLuma(float y)
{
    return std::clamp((y * 255.0f - 16.0f) / 219.0f, 0.0f, 1.0f);
}

// Without the extension: luma from the decoder's full-range RGB with the stream's BT.709 weights.
inline float LumaFromRgb709(float r, float g, float b)
{
    return std::clamp(0.2126f * r + 0.7152f * g + 0.0722f * b, 0.0f, 1.0f);
}

// The shader's Y-plane read (packedAlphaAt with OXR_ALPHA_LUMA_SAMPLER) on the CPU: a bilinear mix of
// the four nearest coded samples around uv (picture uv, texel = one luma sample), then the expansion.
inline float PackedAlphaAtY(const uint8_t* yPlane, int stride, int width, int height,
                            float u, float v, float texelU, float texelV)
{
    const float px = u / texelU - 0.5f;
    const float py = v / texelV - 0.5f;
    const float bx = std::floor(px);
    const float by = std::floor(py);
    const float fx = px - bx;
    const float fy = py - by;
    auto at = [&](int x, int y) {
        x = std::clamp(x, 0, width - 1);
        y = std::clamp(y, 0, height - 1);
        return yPlane[y * stride + x] / 255.0f;
    };
    const int ix = static_cast<int>(bx);
    const int iy = static_cast<int>(by);
    const float top = at(ix, iy) + (at(ix + 1, iy) - at(ix, iy)) * fx;
    const float bottom = at(ix, iy + 1) + (at(ix + 1, iy + 1) - at(ix, iy + 1)) * fx;
    return ExpandLimitedLuma(top + (bottom - top) * fy);
}

// Texture unit of the Y-plane sampler (uAlphaTexture); the decoded picture is on unit 0.
constexpr int kAlphaTextureUnit = 1;

// The lab switch: `adb shell setprop debug.oxrsys.alpha_read rgb|y` (unset or anything else: auto).
constexpr const char* kAlphaReadProperty = "debug.oxrsys.alpha_read";

enum class AlphaReadSetting
{
    Auto,     // the Y plane if the GPU has it and its self-test passes, else BT.709 luma
    ForceRgb, // BT.709 luma of the decoded colour
    ForceY,   // the Y plane whenever the GPU has it, whatever its self-test says
};

inline AlphaReadSetting ParseAlphaReadSetting(const char* value)
{
    const std::string text = value != nullptr ? value : "";
    if (text == "rgb")
    {
        return AlphaReadSetting::ForceRgb;
    }
    if (text == "y")
    {
        return AlphaReadSetting::ForceY;
    }
    return AlphaReadSetting::Auto;
}

inline const char* AlphaReadSettingName(AlphaReadSetting setting)
{
    switch (setting)
    {
        case AlphaReadSetting::ForceRgb:
            return "rgb";
        case AlphaReadSetting::ForceY:
            return "y";
        default:
            return "auto";
    }
}

enum class AlphaRead
{
    YPlane,
    Luma709,
};

// Two codes: the 8-bit readback's rounding plus a little filtering slack. Anything wrong in the
// Y-plane read (other channel, missing range expansion, half-texel shift, wrong unit) is far beyond it.
constexpr float kSelfTestTolerance = 2.0f / 255.0f;

// selfTestError: the Y-plane program's self-test, negative if it could not run.
inline AlphaRead ChooseAlphaRead(AlphaReadSetting setting, bool lumaProgramBuilt, float selfTestError)
{
    if (!lumaProgramBuilt || setting == AlphaReadSetting::ForceRgb)
    {
        return AlphaRead::Luma709;
    }
    if (setting == AlphaReadSetting::ForceY)
    {
        return AlphaRead::YPlane;
    }
    return selfTestError >= 0.0f && selfTestError <= kSelfTestTolerance ? AlphaRead::YPlane : AlphaRead::Luma709;
}

// The self-test image: luma that jumps across the whole range from texel to texel in x and in y (so a
// half-texel shift on either axis shows), chroma that varies in both (so a read that takes chroma shows).
constexpr uint32_t kSelfTestWidth = 64;
constexpr uint32_t kSelfTestHeight = 16;

inline uint8_t SelfTestLuma(uint32_t x, uint32_t y)
{
    return static_cast<uint8_t>(16 + (x * 89u + y * 53u) % 220u);
}

inline uint8_t SelfTestChroma(uint32_t chromaX, uint32_t chromaY, int plane)
{
    return static_cast<uint8_t>(plane == 1 ? 128 + 40 - (chromaX * 37 + chromaY * 29) % 81
                                           : 128 - 40 + (chromaX * 53 + chromaY * 31) % 81);
}

inline float SelfTestExpectedAlpha(uint32_t x, uint32_t y)
{
    return ExpandLimitedLuma(SelfTestLuma(x, y) / 255.0f);
}

// The largest |alpha error| of a kSelfTestWidth x kSelfTestHeight RGBA8 readback (alpha in red).
// glReadPixels gives the rows bottom-up, and the blit quad puts v = 0 (picture row 0) at the top, so
// readback row r holds picture row height - 1 - r.
inline float SelfTestMaxError(const uint8_t* rgba, uint32_t width, uint32_t height)
{
    float maxError = 0.0f;
    for (uint32_t r = 0; r < height; ++r)
    {
        const uint32_t y = height - 1 - r;
        for (uint32_t x = 0; x < width; ++x)
        {
            maxError = std::max(maxError, std::abs(rgba[(r * width + x) * 4] / 255.0f - SelfTestExpectedAlpha(x, y)));
        }
    }
    return maxError;
}

} // namespace oxr::packed_alpha
