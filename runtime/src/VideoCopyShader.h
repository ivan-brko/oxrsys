// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <cstdint>

// Metal source of the encoder's copy kernels (compiled at run time by VideoEncoder.mm): video_copy_kernel
// (BGRA), video_copy_nv12_kernel (encoder_input = "nv12", VideoInputFormat.h) and alpha_pack_kernel.
// A header of its own so that a standalone test can compile and run the same source.
namespace oxrsys::video
{

// Layout of VideoCopyUniforms in the source below (and of MetalVideoCopyUniforms in VideoEncoder.mm).
struct VideoCopyUniformsLayout
{
    uint32_t destinationOrigin[2];
    uint32_t destinationSize[2];
    uint32_t sourceSrgb;
    uint32_t padding[3];
};
static_assert(sizeof(VideoCopyUniformsLayout) == 32, "VideoCopyUniforms layout");

inline constexpr const char* kVideoCopyMetalSource = R"METAL(
#include <metal_stdlib>
using namespace metal;

struct VideoCopyUniforms
{
    uint2 destinationOrigin;
    uint2 destinationSize;
    uint sourceSrgb;
    uint padding0;
    uint padding1;
    uint padding2;
};

static float3 linear_to_srgb(float3 value)
{
    value = clamp(value, float3(0.0), float3(1.0));
    float3 linearSegment = value * 12.92;
    float3 powerSegment = 1.055 * pow(value, float3(1.0 / 2.4)) - 0.055;
    return select(powerSegment, linearSegment, value <= float3(0.0031308));
}

static float4 catmull_rom_weights(float t)
{
    float t2 = t * t;
    float t3 = t2 * t;
    return float4(
        -0.5 * t + t2 - 0.5 * t3,
         1.0 - 2.5 * t2 + 1.5 * t3,
         0.5 * t + 2.0 * t2 - 1.5 * t3,
        -0.5 * t2 + 0.5 * t3);
}

// The colour video_copy_kernel writes at destination pixel gid: the source read directly when the sizes
// match, else a 4x4 Catmull-Rom resample, re-encoded to sRGB when the source is an sRGB texture.
static float4 video_copy_source_color(texture2d<float, access::sample> sourceTexture,
                                      constant VideoCopyUniforms& params,
                                      uint2 gid)
{
    const uint2 srcSize = uint2(sourceTexture.get_width(), sourceTexture.get_height());
    float4 color;
    if (srcSize.x == params.destinationSize.x && srcSize.y == params.destinationSize.y)
    {
        color = sourceTexture.read(gid);
    }
    else
    {
        // 4x4 Catmull-Rom bicubic resample when scaling (e.g., resolution_scale < 1.0)
        // for sharper edges and UI legibility than single-tap bilinear filtering.
        float2 srcPos = (float2(gid) + float2(0.5)) * (float2(srcSize) / float2(params.destinationSize)) - float2(0.5);
        int2 base = int2(floor(srcPos));
        float2 frac = srcPos - float2(base);
        float4 wx = catmull_rom_weights(frac.x);
        float4 wy = catmull_rom_weights(frac.y);
        int2 maxCoord = int2(srcSize) - int2(1);
        color = float4(0.0);
        for (int dy = -1; dy <= 2; ++dy)
        {
            int sy = clamp(base.y + dy, 0, maxCoord.y);
            float4 row = float4(0.0);
            for (int dx = -1; dx <= 2; ++dx)
            {
                int sx = clamp(base.x + dx, 0, maxCoord.x);
                row += sourceTexture.read(uint2(sx, sy)) * wx[dx + 1];
            }
            color += row * wy[dy + 1];
        }
        color = clamp(color, float4(0.0), float4(1.0));
    }
    if (params.sourceSrgb != 0)
    {
        // Sampling an sRGB texture decodes it to linear. Re-encode before
        // writing the unorm VideoToolbox surface so the source code values and
        // the runtime's BT.709 transfer contract are preserved.
        color.rgb = linear_to_srgb(color.rgb);
    }
    return color;
}

kernel void video_copy_kernel(texture2d<float, access::sample> sourceTexture [[texture(0)]],
                              texture2d<float, access::write> outputTexture [[texture(1)]],
                              sampler linearSampler [[sampler(0)]],
                              constant VideoCopyUniforms& params [[buffer(0)]],
                              uint2 gid [[thread_position_in_grid]])
{
    if (gid.x >= params.destinationSize.x || gid.y >= params.destinationSize.y)
    {
        return;
    }
    outputTexture.write(video_copy_source_color(sourceTexture, params, gid), params.destinationOrigin + gid);
}

// encoder_input = "nv12" (VideoInputFormat.h): one thread per 2x2 block of the destination. Each of the four
// pixels gets exactly the colour video_copy_kernel would write; Y is BT.709 video range per pixel, Cb and Cr
// come from the average of the block's four R'G'B' values (chroma sited at the block centre: the slots carry
// ChromaLocation Center, and VideoToolbox then writes chroma_sample_loc_type 1 into the HEVC VUI, checked on
// macOS 26 / M3 Pro; without that attachment no chroma location is signalled and decoders assume type 0). The luma
// texture is plane 0 (R8) and the chroma texture plane 1 (RG8, half size) of a 420v surface. The destination
// origin and size must be even.
kernel void video_copy_nv12_kernel(texture2d<float, access::sample> sourceTexture [[texture(0)]],
                                   texture2d<float, access::write> lumaTexture [[texture(1)]],
                                   texture2d<float, access::write> chromaTexture [[texture(2)]],
                                   sampler linearSampler [[sampler(0)]],
                                   constant VideoCopyUniforms& params [[buffer(0)]],
                                   uint2 gid [[thread_position_in_grid]])
{
    const uint2 block = gid * 2u;
    if (block.x >= params.destinationSize.x || block.y >= params.destinationSize.y)
    {
        return;
    }
    const float3 lumaWeights = float3(0.2126, 0.7152, 0.0722);
    float3 sum = float3(0.0);
    for (uint dy = 0; dy < 2u; ++dy)
    {
        for (uint dx = 0; dx < 2u; ++dx)
        {
            // A block that runs past an odd destination edge repeats the edge pixel for chroma and writes no
            // luma outside the destination (the host only uses even sizes; this keeps the other eye intact).
            const uint2 target = block + uint2(dx, dy);
            const uint2 pixel = min(target, params.destinationSize - uint2(1));
            const float3 rgb = clamp(video_copy_source_color(sourceTexture, params, pixel).rgb, float3(0.0), float3(1.0));
            sum += rgb;
            if (target.x < params.destinationSize.x && target.y < params.destinationSize.y)
            {
                const float y = dot(rgb, lumaWeights);
                lumaTexture.write(float4((16.0 + 219.0 * y) / 255.0), params.destinationOrigin + target);
            }
        }
    }
    const float3 rgb = sum * 0.25;
    const float y = dot(rgb, lumaWeights);
    const float cb = (128.0 + 224.0 * (rgb.b - y) / 1.8556) / 255.0;
    const float cr = (128.0 + 224.0 * (rgb.r - y) / 1.5748) / 255.0;
    chromaTexture.write(float4(cb, cr, 0.0, 0.0), (params.destinationOrigin + block) / 2u);
}

struct AlphaPackUniforms
{
    uint outputWidth;
    uint eyeWidth;
    uint eyeHeight;
    uint alphaRows;
    uint stereo;
    uint padding;
    float2 sourceUvScale;
    float2 rightSourceUvOffset;
};

kernel void alpha_pack_kernel(texture2d<float, access::sample> leftTexture [[texture(0)]],
                              texture2d<float, access::sample> rightTexture [[texture(1)]],
                              texture2d<float, access::write> outputTexture [[texture(2)]],
                              sampler linearSampler [[sampler(0)]],
                              constant AlphaPackUniforms& params [[buffer(0)]],
                              uint2 gid [[thread_position_in_grid]])
{
    if (gid.x >= params.outputWidth || gid.y >= params.alphaRows)
    {
        return;
    }

    uint tileWidth = max(params.eyeWidth / 2, 1u);
    uint tile = min(gid.x / tileWidth, params.stereo != 0 ? 3u : 1u);
    bool rightEye = tile >= 2;
    uint lowerHalf = tile & 1u;
    float2 alphaSize = float2(tileWidth, params.alphaRows * 2);
    float2 alphaTexel = float2(gid.x - tile * tileWidth, gid.y + lowerHalf * params.alphaRows);
    texture2d<float, access::sample> source = rightEye ? rightTexture : leftTexture;
    float2 sourceTexel = 1.0 / float2(source.get_width(), source.get_height());
    float2 eyeOrigin = rightEye ? params.rightSourceUvOffset : float2(0.0);
    float2 eyeMin = eyeOrigin + 0.5 * sourceTexel;
    float2 eyeMax = eyeOrigin + params.sourceUvScale - 0.5 * sourceTexel;
    float2 span = 1.0 / alphaSize;
    // Each bilinear tap averages a 2x2 source block, so taps one source texel pair apart cover the span.
    int2 taps = clamp(int2(ceil(span * params.sourceUvScale / sourceTexel * 0.5)), int2(1), int2(4));
    float alpha = 0.0;
    for (int y = 0; y < taps.y; ++y)
    {
        for (int x = 0; x < taps.x; ++x)
        {
            float2 eyeUv = (alphaTexel + (float2(x, y) + 0.5) / float2(taps)) * span;
            alpha += source.sample(linearSampler, clamp(eyeOrigin + eyeUv * params.sourceUvScale, eyeMin, eyeMax)).a;
        }
    }
    alpha /= float(taps.x * taps.y);
    outputTexture.write(float4(alpha, alpha, alpha, 1.0), uint2(gid.x, params.eyeHeight + gid.y));
}
)METAL";

} // namespace oxrsys::video
