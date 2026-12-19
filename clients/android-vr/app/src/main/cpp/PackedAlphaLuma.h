// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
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

// A coded 8-bit limited-range luma sample (normalised code / 255) to alpha.
inline float ExpandLimitedLuma(float y)
{
    return std::clamp((y * 255.0f - 16.0f) / 219.0f, 0.0f, 1.0f);
}

// Without the extension: luma from the decoder's full-range RGB with the stream's BT.709 weights.
inline float LumaFromRgb709(float r, float g, float b)
{
    return std::clamp(0.2126f * r + 0.7152f * g + 0.0722f * b, 0.0f, 1.0f);
}

} // namespace oxr::packed_alpha
