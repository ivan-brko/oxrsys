// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

// Metal source of the encoder's copy kernels (compiled at run time by VideoEncoder.mm): video_copy_kernel
// (BGRA), video_copy_nv12_kernel (encoder_input = "nv12", VideoInputFormat.h) and alpha_pack_kernel, and in a
// source of their own the same two copies with sharpening (encode_sharpening).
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

// encode_sharpening (0 to 1): the copy sharpens the picture on its way to the encoder. The headset enlarges the
// decoded picture bilinearly, which takes contrast from strokes and edges; this puts it back beforehand, so the
// headset's GPU has nothing to do for it.
//
// What: an unsharp mask on luma with the four direct neighbours, Y + a (Y - mean of the four), a = 2 x the setting,
// clamped to the video range. Chroma is the unsharpened copy's. Compared on a Mac-only bench (text of six heights in four
// contrasts, H.265 at 50 Mb/s, decoded and enlarged like the headset does) with unsharp masks of other shapes and
// with AMD's contrast-adaptive CAS and RCAS: those hold back on strong contrast near black, so on light text on a
// dark panel, and pile up on faint text.
//
// Where: on the gamma-coded values that are encoded, not in linear light. The blur to undo happens on those values
// (the headset's sampler interpolates the decoded Y'CbCr and converts to linear afterwards), rims are about equally
// visible on both sides of an edge there, and in linear light the dark side of an edge would be driven to black.
// The resampling before it stays in linear light, as in video_copy_kernel.
//
// 0 does not run this source at all: VideoEncoder then uses the kernels above, whose source has not changed.
constexpr float kEncodeSharpeningAmountAtFull = 2.0f;

// The setting as the shader's amount a. Anything that is not a number above 0 means off.
inline float EncodeSharpeningAmount(float setting)
{
    return std::isfinite(setting) && setting > 0.0f ? std::min(setting, 1.0f) * kEncodeSharpeningAmountAtFull : 0.0f;
}

// The sharpening kernels work in tiles: one threadgroup of kSharpenTileThreads x kSharpenTileThreads threads, one per
// 2x2 block, for 32x32 pixels. They must be dispatched in threadgroups of exactly this size.
constexpr uint32_t kSharpenTileThreads = 16;

// Compiled after kVideoCopyMetalSource, whose uniforms and functions it uses (VideoSharpenMetalSource).
inline constexpr const char* kVideoSharpenMetalSource = R"METAL(
constant int kTileThreads = 16;                // kSharpenTileThreads
constant int kTilePixels = 2 * kTileThreads;
constant int kTileSide = kTilePixels + 2;      // the tile's pixels and one around them
constant float3 kSharpenLumaWeights = float3(0.2126, 0.7152, 0.0722);

// The same colour as video_copy_source_color. When only the width changes (1512 to 1520, the encoder's multiple of 16),
// every pixel lies on a source row and the other three rows weigh exactly 0: four reads do instead of 16.
static float4 video_tile_color(texture2d<float, access::sample> sourceTexture,
                               constant VideoCopyUniforms& params,
                               uint2 pixel)
{
    const uint2 srcSize = uint2(sourceTexture.get_width(), sourceTexture.get_height());
    if (srcSize.y != params.destinationSize.y || srcSize.x == params.destinationSize.x)
    {
        return video_copy_source_color(sourceTexture, params, pixel);
    }
    const float srcX = (float(pixel.x) + 0.5) * (float(srcSize.x) / float(params.destinationSize.x)) - 0.5;
    const int base = int(floor(srcX));
    const float4 weights = catmull_rom_weights(srcX - float(base));
    float4 color = float4(0.0);
    for (int dx = -1; dx <= 2; ++dx)
    {
        const uint x = uint(clamp(base + dx, 0, int(srcSize.x) - 1));
        color += sourceTexture.read(uint2(x, pixel.y)) * weights[dx + 1];
    }
    color = clamp(color, 0.0, 1.0);
    if (params.sourceSrgb != 0)
    {
        color.rgb = linear_to_srgb(color.rgb);
    }
    return color;
}

// Fills the tile with the colours video_copy_kernel would write, for its pixels and for the ones around them, so that
// each pixel is resampled and encoded once and not again for every neighbour (1156 colours for 1024 pixels). Pixels
// past the picture's border repeat the border. The source is one eye's texture and the destination one eye's
// rectangle, so nothing of the other eye is ever read.
static void video_fill_tile(texture2d<float, access::sample> sourceTexture,
                            constant VideoCopyUniforms& params,
                            threadgroup float4* tile,
                            uint2 group,
                            uint thread_index)
{
    const int2 last = int2(params.destinationSize) - 1;
    const int2 corner = int2(group) * kTilePixels - 1;
    for (int i = int(thread_index); i < kTileSide * kTileSide; i += kTileThreads * kTileThreads)
    {
        const int2 pixel = corner + int2(i % kTileSide, i / kTileSide);
        if (all(pixel <= last + 1))
        {
            tile[i] = video_tile_color(sourceTexture, params, uint2(clamp(pixel, int2(0), last)));
        }
    }
}

// The four pixels (row by row) of this thread's block: their colours unsharpened, and by how much each one's luma
// changes: luma + amount * (luma - mean of the four neighbours), kept in 0 to 1.
static void video_sharpen_block(threadgroup const float4* tile,
                                float amount,
                                uint2 local,
                                thread float4 (&pixels)[4],
                                thread float (&change)[4])
{
    const int first = (2 * int(local.y) + 1) * kTileSide + 2 * int(local.x) + 1;
    for (int i = 0; i < 4; ++i)
    {
        const int at = first + (i & 1) + (i >> 1) * kTileSide;
        pixels[i] = tile[at];
        const float luma = dot(pixels[i].rgb, kSharpenLumaWeights);
        const float3 neighbours = tile[at - 1].rgb + tile[at + 1].rgb + tile[at - kTileSide].rgb + tile[at + kTileSide].rgb;
        const float mean = 0.25 * dot(neighbours, kSharpenLumaWeights);
        change[i] = clamp(luma + amount * (luma - mean), 0.0, 1.0) - luma;
    }
}

// video_copy_kernel with sharpening: one thread per 2x2 block. The change of luma goes to R, G and B alike, which
// leaves chroma as it is; alpha is copied.
[[max_total_threads_per_threadgroup(256)]]
kernel void video_copy_sharpen_kernel(texture2d<float, access::sample> sourceTexture [[texture(0)]],
                                      texture2d<float, access::write> outputTexture [[texture(1)]],
                                      constant VideoCopyUniforms& params [[buffer(0)]],
                                      constant float& amount [[buffer(1)]],
                                      uint2 gid [[thread_position_in_grid]],
                                      uint2 group [[threadgroup_position_in_grid]],
                                      uint2 local [[thread_position_in_threadgroup]],
                                      uint thread_index [[thread_index_in_threadgroup]])
{
    threadgroup float4 tile[kTileSide * kTileSide];
    video_fill_tile(sourceTexture, params, tile, group, thread_index);
    threadgroup_barrier(mem_flags::mem_threadgroup);

    const uint2 block = gid * 2u;
    if (block.x >= params.destinationSize.x || block.y >= params.destinationSize.y)
    {
        return;
    }
    float4 pixels[4];
    float change[4];
    video_sharpen_block(tile, amount, local, pixels, change);
    for (int i = 0; i < 4; ++i)
    {
        const uint2 target = block + uint2(i & 1, i >> 1);
        if (target.x < params.destinationSize.x && target.y < params.destinationSize.y)
        {
            outputTexture.write(float4(clamp(pixels[i].rgb + change[i], 0.0, 1.0), pixels[i].a),
                                params.destinationOrigin + target);
        }
    }
}

// video_copy_nv12_kernel with sharpening: the same planes, siting and rounding; only the luma plane changes.
[[max_total_threads_per_threadgroup(256)]]
kernel void video_copy_nv12_sharpen_kernel(texture2d<float, access::sample> sourceTexture [[texture(0)]],
                                           texture2d<float, access::write> lumaTexture [[texture(1)]],
                                           texture2d<float, access::write> chromaTexture [[texture(2)]],
                                           constant VideoCopyUniforms& params [[buffer(0)]],
                                           constant float& amount [[buffer(1)]],
                                           uint2 gid [[thread_position_in_grid]],
                                           uint2 group [[threadgroup_position_in_grid]],
                                           uint2 local [[thread_position_in_threadgroup]],
                                           uint thread_index [[thread_index_in_threadgroup]])
{
    threadgroup float4 tile[kTileSide * kTileSide];
    video_fill_tile(sourceTexture, params, tile, group, thread_index);
    threadgroup_barrier(mem_flags::mem_threadgroup);

    const uint2 block = gid * 2u;
    if (block.x >= params.destinationSize.x || block.y >= params.destinationSize.y)
    {
        return;
    }
    float4 pixels[4];
    float change[4];
    video_sharpen_block(tile, amount, local, pixels, change);
    float3 sum = float3(0.0);
    for (int i = 0; i < 4; ++i)
    {
        sum += pixels[i].rgb;
        const uint2 target = block + uint2(i & 1, i >> 1);
        if (target.x < params.destinationSize.x && target.y < params.destinationSize.y)
        {
            const float y = dot(pixels[i].rgb, kSharpenLumaWeights) + change[i];
            lumaTexture.write(float4((16.0 + 219.0 * y) / 255.0), params.destinationOrigin + target);
        }
    }
    const float3 rgb = sum * 0.25;
    const float y = dot(rgb, kSharpenLumaWeights);
    const float cb = (128.0 + 224.0 * (rgb.b - y) / 1.8556) / 255.0;
    const float cr = (128.0 + 224.0 * (rgb.r - y) / 1.5748) / 255.0;
    chromaTexture.write(float4(cb, cr, 0.0, 0.0), (params.destinationOrigin + block) / 2u);
}
)METAL";

inline std::string VideoSharpenMetalSource()
{
    return std::string(kVideoCopyMetalSource) + kVideoSharpenMetalSource;
}

} // namespace oxrsys::video
