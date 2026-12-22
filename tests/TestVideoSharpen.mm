// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "VideoCopyShader.h"
#include "VideoInputFormat.h"

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string_view>
#include <vector>

// encode_sharpening (VideoCopyShader.h): the two sharpening copies on the GPU against a CPU reference. The reference
// takes its input from the copy without sharpening, written to a float texture (so nothing is rounded before the
// sharpening), and sharpens it in double: luma + a (luma - mean of the four neighbours), the picture's border repeated.

namespace
{
using oxrsys::video::Bt709VideoRange;
using oxrsys::video::EncodeSharpeningAmount;
using oxrsys::video::ToCode8;
using oxrsys::video::VideoCopyUniformsLayout;

template <typename T> void Release(T object)
{
#if !__has_feature(objc_arc)
    [object release];
#endif
}

struct SharpenGpu
{
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    id<MTLCommandQueue> queue = [device newCommandQueue];
    id<MTLSamplerState> sampler = nil;
    id<MTLComputePipelineState> copy = nil, copyNv12 = nil, sharpen = nil, sharpenNv12 = nil;

    SharpenGpu()
    {
        copy = Pipeline(oxrsys::video::kVideoCopyMetalSource, @"video_copy_kernel");
        copyNv12 = Pipeline(oxrsys::video::kVideoCopyMetalSource, @"video_copy_nv12_kernel");
        sharpen = Pipeline(oxrsys::video::VideoSharpenMetalSource().c_str(), @"video_copy_sharpen_kernel");
        sharpenNv12 = Pipeline(oxrsys::video::VideoSharpenMetalSource().c_str(), @"video_copy_nv12_sharpen_kernel");
        MTLSamplerDescriptor* descriptor = [[MTLSamplerDescriptor alloc] init];
        sampler = [device newSamplerStateWithDescriptor:descriptor];
        Release(descriptor);
    }
    ~SharpenGpu()
    {
        Release(sampler);
        Release(sharpenNv12);
        Release(sharpen);
        Release(copyNv12);
        Release(copy);
        Release(queue);
        Release(device);
    }
    bool Ready() const { return copy != nil && copyNv12 != nil && sharpen != nil && sharpenNv12 != nil && sampler != nil; }

    id<MTLComputePipelineState> Pipeline(const char* source, NSString* name) const
    {
        NSError* error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:[NSString stringWithUTF8String:source] options:nil error:&error];
        id<MTLFunction> function = [library newFunctionWithName:name];
        id<MTLComputePipelineState> pipeline =
            function != nil ? [device newComputePipelineStateWithFunction:function error:&error] : nil;
        Release(function);
        Release(library);
        return pipeline;
    }

    id<MTLTexture> Texture(MTLPixelFormat format, uint32_t width, uint32_t height) const
    {
        MTLTextureDescriptor* descriptor =
            [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:width height:height mipmapped:NO];
        descriptor.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        descriptor.storageMode = MTLStorageModeShared;
        return [device newTextureWithDescriptor:descriptor];
    }

    // The dispatch of EncodeVideoTextureCopy(Nv12) in VideoEncoder.mm: whole threadgroups, one thread per pixel for
    // video_copy_kernel and one per 2x2 block for the others. amount < 0: a copy without sharpening.
    void Run(id<MTLComputePipelineState> pipeline, id<MTLTexture> source, id<MTLTexture> output0, id<MTLTexture> output1,
             uint32_t originX, uint32_t width, uint32_t height, bool srgb, float amount) const
    {
        VideoCopyUniformsLayout uniforms = {};
        uniforms.destinationOrigin[0] = originX;
        uniforms.destinationSize[0] = width;
        uniforms.destinationSize[1] = height;
        uniforms.sourceSrgb = srgb ? 1u : 0u;
        id<MTLCommandBuffer> commandBuffer = [queue commandBuffer];
        id<MTLComputeCommandEncoder> encoder = [commandBuffer computeCommandEncoder];
        [encoder setComputePipelineState:pipeline];
        [encoder setTexture:source atIndex:0];
        [encoder setTexture:output0 atIndex:1];
        if (output1 != nil)
        {
            [encoder setTexture:output1 atIndex:2];
        }
        [encoder setSamplerState:sampler atIndex:0];
        [encoder setBytes:&uniforms length:sizeof(uniforms) atIndex:0];
        if (amount >= 0.0f)
        {
            [encoder setBytes:&amount length:sizeof(amount) atIndex:1];
        }
        const uint32_t step = pipeline == copy ? 1 : 2;
        const NSUInteger gridX = (width + step - 1) / step, gridY = (height + step - 1) / step;
        const bool tiles = pipeline == sharpen || pipeline == sharpenNv12;
        const NSUInteger threadsX = tiles ? oxrsys::video::kSharpenTileThreads
                                          : std::max<NSUInteger>(1, std::min<NSUInteger>(pipeline.threadExecutionWidth, 16));
        const NSUInteger threadsY =
            tiles ? oxrsys::video::kSharpenTileThreads
                  : std::max<NSUInteger>(1, std::min<NSUInteger>(pipeline.maxTotalThreadsPerThreadgroup / threadsX, 16));
        REQUIRE(threadsX * threadsY <= pipeline.maxTotalThreadsPerThreadgroup);
        [encoder dispatchThreadgroups:MTLSizeMake((gridX + threadsX - 1) / threadsX, (gridY + threadsY - 1) / threadsY, 1)
                threadsPerThreadgroup:MTLSizeMake(threadsX, threadsY, 1)];
        [encoder endEncoding];
        [commandBuffer commit];
        [commandBuffer waitUntilCompleted];
        REQUIRE(commandBuffer.status == MTLCommandBufferStatusCompleted);
    }
};

template <typename T> std::vector<T> Read(id<MTLTexture> texture, uint32_t valuesPerPixel)
{
    std::vector<T> values(texture.width * texture.height * valuesPerPixel);
    [texture getBytes:values.data()
          bytesPerRow:texture.width * valuesPerPixel * sizeof(T)
           fromRegion:MTLRegionMake2D(0, 0, texture.width, texture.height)
          mipmapLevel:0];
    return values;
}

// Strokes one and two pixels wide, hard edges in colour, gradients and noise; alpha varies too.
id<MTLTexture> StrokesSource(const SharpenGpu& gpu, MTLPixelFormat format, uint32_t width, uint32_t height, uint32_t seed)
{
    std::vector<uint8_t> bytes(width * height * 4);
    uint32_t state = seed;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            state = state * 1664525u + 1013904223u;
            uint8_t* p = &bytes[(y * width + x) * 4];
            const bool stroke = x % 7 == 0 || (x / 2 + y) % 11 == 0;
            const bool patch = ((x / 9) + (y / 6)) % 4 == 0;
            for (int c = 0; c < 3; ++c)
            {
                const uint32_t field = 40 + 25 * c + (x * 120) / width + ((state >> (8 * c + 5)) & 7);
                p[c] = (uint8_t)(stroke ? 235 - 60 * c * (y % 2) : patch ? (c == 1 ? 250 : 4) : field);
            }
            p[3] = (uint8_t)(255 - (x * 90) / width);
        }
    }
    id<MTLTexture> texture = gpu.Texture(format, width, height);
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:width * 4];
    return texture;
}

id<MTLTexture> FlatSource(const SharpenGpu& gpu, MTLPixelFormat format, uint32_t width, uint32_t height, const uint8_t (&rgba)[4])
{
    std::vector<uint8_t> bytes(width * height * 4);
    for (size_t i = 0; i < bytes.size(); ++i)
    {
        bytes[i] = rgba[i % 4];
    }
    id<MTLTexture> texture = gpu.Texture(format, width, height);
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:width * 4];
    return texture;
}

double Luma(const float* rgb) { return 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]; }

// The sharpened luma of every pixel from the unsharpened picture (RGBA floats).
std::vector<double> ReferenceLuma(const std::vector<float>& rgba, uint32_t width, uint32_t height, double amount)
{
    auto at = [&](int x, int y) {
        x = std::clamp(x, 0, (int)width - 1);
        y = std::clamp(y, 0, (int)height - 1);
        return Luma(&rgba[((size_t)y * width + x) * 4]);
    };
    std::vector<double> luma((size_t)width * height);
    for (int y = 0; y < (int)height; ++y)
    {
        for (int x = 0; x < (int)width; ++x)
        {
            const double mean = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1)) / 4.0;
            luma[(size_t)y * width + x] = std::clamp(at(x, y) + amount * (at(x, y) - mean), 0.0, 1.0);
        }
    }
    return luma;
}

struct SizeCase
{
    const char* name;
    MTLPixelFormat format;
    bool srgb;
    uint32_t sourceWidth, sourceHeight, width, height;
};
const SizeCase kSizes[] = {
    {"same size", MTLPixelFormatRGBA8Unorm, false, 96, 64, 96, 64},
    {"same size, sRGB texture", MTLPixelFormatBGRA8Unorm_sRGB, true, 96, 64, 96, 64},
    {"1512 to 1520 pixels", MTLPixelFormatRGBA8Unorm_sRGB, true, 189, 80, 190, 80},
    // 1512x1680 to 1136x1264 (resolution_scale 0.75) in small.
    {"scale 0.75", MTLPixelFormatRGBA8Unorm_sRGB, true, 189, 210, 142, 158},
    {"exactly 4 to 3", MTLPixelFormatRGBA8Unorm, false, 160, 120, 120, 90},
    {"scale 0.5", MTLPixelFormatBGRA8Unorm, false, 160, 120, 80, 60},
    {"enlarged", MTLPixelFormatRGBA8Unorm_sRGB, true, 60, 44, 96, 64},
    // An eye's whole width and height in strips, and beyond 512 pixels both ways: a tile far from the picture's origin
    // has to find its pixels as well as the first one.
    {"an eye's whole width", MTLPixelFormatRGBA8Unorm_sRGB, true, 1512, 48, 1520, 48},
    {"an eye's whole height", MTLPixelFormatRGBA8Unorm, false, 48, 1680, 48, 1680},
    {"beyond 512 pixels both ways", MTLPixelFormatBGRA8Unorm_sRGB, true, 600, 560, 640, 600},
};
constexpr float kAmounts[] = {0.5f, 1.5f, 2.0f};
} // namespace

TEST_CASE("encode_sharpening 0 and anything that is not a number above 0 mean no sharpening", "[sharpening]")
{
    CHECK(EncodeSharpeningAmount(0.0f) == 0.0f);
    CHECK(EncodeSharpeningAmount(-0.0f) == 0.0f);
    CHECK(EncodeSharpeningAmount(-0.5f) == 0.0f);
    CHECK(EncodeSharpeningAmount(std::numeric_limits<float>::quiet_NaN()) == 0.0f);
    CHECK(EncodeSharpeningAmount(std::numeric_limits<float>::infinity()) == 0.0f);
    CHECK(EncodeSharpeningAmount(0.25f) == 0.5f);
    CHECK(EncodeSharpeningAmount(0.75f) == 1.5f);
    CHECK(EncodeSharpeningAmount(1.0f) == 2.0f);
    CHECK(EncodeSharpeningAmount(7.0f) == 2.0f);
}

TEST_CASE("The copy without sharpening is compiled from the source it always had", "[sharpening]")
{
    // At 0 VideoEncoder uses the kernels of kVideoCopyMetalSource. This is the fingerprint (FNV-1a, 64 bit) of that
    // source from before encode_sharpening: a change there changes every stream, and must be meant.
    const std::string_view source = oxrsys::video::kVideoCopyMetalSource;
    uint64_t hash = 0xcbf29ce484222325ull;
    for (const char c : source)
    {
        hash = (hash ^ (uint8_t)c) * 0x100000001b3ull;
    }
    CHECK(source.size() == 8293);
    CHECK(hash == 0xec68fb314c5a5545ull);
}

TEST_CASE("The sharpening copies with amount 0 write the bytes of the copies without sharpening", "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        for (const SizeCase& c : kSizes)
        {
            INFO(c.name);
            id<MTLTexture> source = StrokesSource(gpu, c.format, c.sourceWidth, c.sourceHeight, 3);
            id<MTLTexture> bgra[2], luma[2], chroma[2];
            for (int i = 0; i < 2; ++i)
            {
                bgra[i] = gpu.Texture(MTLPixelFormatBGRA8Unorm, c.width, c.height);
                luma[i] = gpu.Texture(MTLPixelFormatR8Unorm, c.width, c.height);
                chroma[i] = gpu.Texture(MTLPixelFormatRG8Unorm, c.width / 2, c.height / 2);
                gpu.Run(i ? gpu.sharpen : gpu.copy, source, bgra[i], nil, 0, c.width, c.height, c.srgb, i ? 0.0f : -1.0f);
                gpu.Run(i ? gpu.sharpenNv12 : gpu.copyNv12, source, luma[i], chroma[i], 0, c.width, c.height, c.srgb,
                        i ? 0.0f : -1.0f);
            }
            CHECK((Read<uint8_t>(bgra[0], 4) == Read<uint8_t>(bgra[1], 4)));
            CHECK((Read<uint8_t>(luma[0], 1) == Read<uint8_t>(luma[1], 1)));
            CHECK((Read<uint8_t>(chroma[0], 2) == Read<uint8_t>(chroma[1], 2)));
            for (int i = 0; i < 2; ++i)
            {
                Release(bgra[i]);
                Release(luma[i]);
                Release(chroma[i]);
            }
            Release(source);
        }
    }
}

TEST_CASE("The sharpening copies write the reference's unsharp mask, to the picture's border, and leave chroma alone",
          "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        for (const SizeCase& c : kSizes)
        {
            id<MTLTexture> source = StrokesSource(gpu, c.format, c.sourceWidth, c.sourceHeight, 5);
            id<MTLTexture> plain = gpu.Texture(MTLPixelFormatRGBA32Float, c.width, c.height);
            id<MTLTexture> sharp = gpu.Texture(MTLPixelFormatRGBA32Float, c.width, c.height);
            id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, c.width, c.height);
            id<MTLTexture> plainLuma = gpu.Texture(MTLPixelFormatR8Unorm, c.width, c.height);
            id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, c.width / 2, c.height / 2);
            id<MTLTexture> plainChroma = gpu.Texture(MTLPixelFormatRG8Unorm, c.width / 2, c.height / 2);
            gpu.Run(gpu.copy, source, plain, nil, 0, c.width, c.height, c.srgb, -1.0f);
            gpu.Run(gpu.copyNv12, source, plainLuma, plainChroma, 0, c.width, c.height, c.srgb, -1.0f);
            const std::vector<float> before = Read<float>(plain, 4);
            for (const float amount : kAmounts)
            {
                INFO(c.name << ", amount " << amount);
                gpu.Run(gpu.sharpen, source, sharp, nil, 0, c.width, c.height, c.srgb, amount);
                gpu.Run(gpu.sharpenNv12, source, luma, chroma, 0, c.width, c.height, c.srgb, amount);
                const std::vector<double> expected = ReferenceLuma(before, c.width, c.height, amount);
                const std::vector<float> after = Read<float>(sharp, 4);
                const std::vector<uint8_t> codes = Read<uint8_t>(luma, 1);
                double worstColour = 0.0, worstAlpha = 0.0;
                int worstCode = 0;
                size_t changed = 0, notFinite = 0, outside = 0;
                for (size_t i = 0; i < expected.size(); ++i)
                {
                    const double change = expected[i] - Luma(&before[i * 4]);
                    for (int k = 0; k < 3; ++k)
                    {
                        const float value = after[i * 4 + k];
                        notFinite += !std::isfinite(value);
                        outside += !(value >= 0.0f && value <= 1.0f);
                        worstColour = std::max(
                            worstColour, std::abs(value - std::clamp(before[i * 4 + k] + change, 0.0, 1.0)));
                    }
                    worstAlpha = std::max(worstAlpha, (double)std::abs(after[i * 4 + 3] - before[i * 4 + 3]));
                    worstCode = std::max(worstCode, std::abs((int)codes[i] - (int)ToCode8(16.0 + 219.0 * expected[i])));
                    changed += std::abs(change) > 0.02;
                }
                CHECK(notFinite == 0);
                CHECK(outside == 0);
                CHECK(worstColour < 5e-5);
                CHECK(worstAlpha < 1e-5);
                CHECK(worstCode <= 1);
                CHECK(changed > expected.size() / 4); // the picture gives it something to do
                const std::vector<uint8_t> chromaBefore = Read<uint8_t>(plainChroma, 2), chromaAfter = Read<uint8_t>(chroma, 2);
                CHECK((chromaBefore == chromaAfter));
            }
            for (id<MTLTexture> texture : {source, plain, sharp, luma, plainLuma, chroma, plainChroma})
            {
                Release(texture);
            }
        }
    }
}

TEST_CASE("Sharpening leaves flat areas as they are, also at the picture's border", "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        size_t wrong = 0, compared = 0;
        for (const bool resampled : {false, true})
        {
            const uint32_t width = 24, height = 16, sourceWidth = resampled ? 23 : 24;
            id<MTLTexture> luma[2] = {gpu.Texture(MTLPixelFormatR8Unorm, width, height), gpu.Texture(MTLPixelFormatR8Unorm, width, height)};
            id<MTLTexture> chroma[2] = {gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, height / 2),
                                        gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, height / 2)};
            id<MTLTexture> bgra[2] = {gpu.Texture(MTLPixelFormatBGRA8Unorm, width, height), gpu.Texture(MTLPixelFormatBGRA8Unorm, width, height)};
            for (int level = 0; level < 256; level += 3)
            {
                const uint8_t grey[4] = {(uint8_t)level, (uint8_t)level, (uint8_t)level, 255};
                const uint8_t colour[4] = {(uint8_t)level, (uint8_t)(255 - level), (uint8_t)((level * 5) & 255), 255};
                for (const auto* rgba : {&grey, &colour})
                {
                    id<MTLTexture> source = FlatSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, sourceWidth, height, *rgba);
                    for (int i = 0; i < 2; ++i)
                    {
                        gpu.Run(i ? gpu.sharpenNv12 : gpu.copyNv12, source, luma[i], chroma[i], 0, width, height, true, i ? 2.0f : -1.0f);
                        gpu.Run(i ? gpu.sharpen : gpu.copy, source, bgra[i], nil, 0, width, height, true, i ? 2.0f : -1.0f);
                    }
                    wrong += Read<uint8_t>(luma[0], 1) != Read<uint8_t>(luma[1], 1);
                    wrong += Read<uint8_t>(chroma[0], 2) != Read<uint8_t>(chroma[1], 2);
                    wrong += Read<uint8_t>(bgra[0], 4) != Read<uint8_t>(bgra[1], 4);
                    ++compared;
                    Release(source);
                }
            }
            for (int i = 0; i < 2; ++i)
            {
                Release(luma[i]);
                Release(chroma[i]);
                Release(bgra[i]);
            }
        }
        CHECK(compared == 2 * 2 * 86);
        CHECK(wrong == 0);
    }
}

TEST_CASE("Sharpening never reaches across the border between the eyes, and writes nothing outside its eye",
          "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        const uint32_t eyeWidth = 58, height = 40, width = eyeWidth * 2 + 4, planeHeight = height + 6;
        const uint8_t white[4] = {255, 255, 255, 255}, black[4] = {0, 0, 0, 255};
        for (const bool resampled : {false, true})
        {
            INFO((resampled ? "resampled" : "same size"));
            const uint32_t sourceWidth = resampled ? 57 : eyeWidth;
            id<MTLTexture> bright = FlatSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, sourceWidth, height, white);
            id<MTLTexture> dark = FlatSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, sourceWidth, height, black);
            id<MTLTexture> strokes = StrokesSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, sourceWidth, height, 9);
            id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, width, planeHeight);
            id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, planeHeight / 2);
            id<MTLTexture> bgra = gpu.Texture(MTLPixelFormatBGRA8Unorm, width, planeHeight);
            auto both = [&](id<MTLTexture> left, id<MTLTexture> right, std::vector<uint8_t>& y, std::vector<uint8_t>& c, std::vector<uint8_t>& b) {
                const std::vector<uint8_t> fill(width * planeHeight * 4, 0x5A);
                [luma replaceRegion:MTLRegionMake2D(0, 0, width, planeHeight) mipmapLevel:0 withBytes:fill.data() bytesPerRow:width];
                [chroma replaceRegion:MTLRegionMake2D(0, 0, width / 2, planeHeight / 2) mipmapLevel:0 withBytes:fill.data() bytesPerRow:width];
                [bgra replaceRegion:MTLRegionMake2D(0, 0, width, planeHeight) mipmapLevel:0 withBytes:fill.data() bytesPerRow:width * 4];
                for (int eye = 0; eye < 2; ++eye)
                {
                    id<MTLTexture> source = eye ? right : left;
                    gpu.Run(gpu.sharpenNv12, source, luma, chroma, eye * eyeWidth, eyeWidth, height, true, 2.0f);
                    gpu.Run(gpu.sharpen, source, bgra, nil, eye * eyeWidth, eyeWidth, height, true, 2.0f);
                }
                y = Read<uint8_t>(luma, 1);
                c = Read<uint8_t>(chroma, 2);
                b = Read<uint8_t>(bgra, 4);
            };
            std::vector<uint8_t> y, c, b;
            both(bright, dark, y, c, b);
            size_t rim = 0, spilled = 0;
            for (uint32_t row = 0; row < planeHeight; ++row)
            {
                for (uint32_t x = 0; x < width; ++x)
                {
                    const uint8_t code = y[row * width + x], green = b[(row * width + x) * 4 + 1];
                    if (row >= height || x >= 2 * eyeWidth)
                    {
                        spilled += code != 0x5A || green != 0x5A;
                        continue;
                    }
                    rim += code != (x < eyeWidth ? 235 : 16) || green != (x < eyeWidth ? 255 : 0);
                }
            }
            CHECK(rim == 0);
            CHECK(spilled == 0);

            // A detailed left eye: the same bytes whatever the right eye shows.
            std::vector<uint8_t> y2, c2, b2;
            both(strokes, bright, y, c, b);
            both(strokes, dark, y2, c2, b2);
            size_t influenced = 0;
            for (uint32_t row = 0; row < height; ++row)
            {
                for (uint32_t x = 0; x < eyeWidth; ++x)
                {
                    const size_t i = row * width + x, k = (row / 2) * (width / 2) + x / 2;
                    influenced += y[i] != y2[i] || c[k * 2] != c2[k * 2] || c[k * 2 + 1] != c2[k * 2 + 1] || b[i * 4] != b2[i * 4];
                }
            }
            CHECK(influenced == 0);
            for (id<MTLTexture> texture : {bright, dark, strokes, luma, chroma, bgra})
            {
                Release(texture);
            }
        }
    }
}

TEST_CASE("Beside the other eye an eye gets the picture it gets alone, colour included", "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        const uint32_t eyeWidth = 58, height = 40;
        for (const uint32_t sourceWidth : {58u, 57u})
        {
            INFO("source width " << sourceWidth);
            // The same bytes read as RGBA and as BGRA: the eyes differ in colour nearly everywhere.
            id<MTLTexture> eyes[2] = {StrokesSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, sourceWidth, height, 9),
                                      StrokesSource(gpu, MTLPixelFormatBGRA8Unorm_sRGB, sourceWidth, height, 9)};
            // [0]: both eyes side by side; [1] and [2]: each eye in a picture of its own.
            id<MTLTexture> luma[3], chroma[3], bgra[3];
            for (int i = 0; i < 3; ++i)
            {
                const uint32_t width = i == 0 ? 2 * eyeWidth : eyeWidth;
                luma[i] = gpu.Texture(MTLPixelFormatR8Unorm, width, height);
                chroma[i] = gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, height / 2);
                bgra[i] = gpu.Texture(MTLPixelFormatBGRA8Unorm, width, height);
            }
            for (int eye = 0; eye < 2; ++eye)
            {
                gpu.Run(gpu.sharpenNv12, eyes[eye], luma[0], chroma[0], eye * eyeWidth, eyeWidth, height, true, 1.0f);
                gpu.Run(gpu.sharpenNv12, eyes[eye], luma[1 + eye], chroma[1 + eye], 0, eyeWidth, height, true, 1.0f);
                gpu.Run(gpu.sharpen, eyes[eye], bgra[0], nil, eye * eyeWidth, eyeWidth, height, true, 1.0f);
                gpu.Run(gpu.sharpen, eyes[eye], bgra[1 + eye], nil, 0, eyeWidth, height, true, 1.0f);
            }
            // Pixels of the shared picture that differ from the eye's own, and pixels in which the eyes differ.
            auto compare = [&](id<MTLTexture> const* textures, uint32_t bytesPerPixel, size_t& wrong, size_t& eyesDiffer) {
                const std::vector<uint8_t> shared = Read<uint8_t>(textures[0], bytesPerPixel);
                const std::vector<uint8_t> alone[2] = {Read<uint8_t>(textures[1], bytesPerPixel),
                                                       Read<uint8_t>(textures[2], bytesPerPixel)};
                const size_t width = textures[1].width, rows = textures[1].height;
                wrong = eyesDiffer = 0;
                for (size_t i = 0; i < width * rows; ++i)
                {
                    const size_t x = i % width, row = i / width;
                    for (size_t eye = 0; eye < 2; ++eye)
                    {
                        wrong += !std::equal(&alone[eye][i * bytesPerPixel], &alone[eye][i * bytesPerPixel] + bytesPerPixel,
                                             &shared[(row * 2 * width + eye * width + x) * bytesPerPixel]);
                    }
                    eyesDiffer += !std::equal(&alone[0][i * bytesPerPixel], &alone[0][i * bytesPerPixel] + bytesPerPixel,
                                              &alone[1][i * bytesPerPixel]);
                }
                return width * rows;
            };
            size_t wrong = 0, eyesDiffer = 0;
            compare(luma, 1, wrong, eyesDiffer);
            CHECK(wrong == 0);
            const size_t blocks = compare(chroma, 2, wrong, eyesDiffer);
            CHECK(wrong == 0);
            CHECK(eyesDiffer > blocks / 2); // one eye's colour in the other's place would show
            const size_t pixels = compare(bgra, 4, wrong, eyesDiffer);
            CHECK(wrong == 0);
            CHECK(eyesDiffer > pixels / 2);
            for (int i = 0; i < 3; ++i)
            {
                Release(luma[i]);
                Release(chroma[i]);
                Release(bgra[i]);
            }
            Release(eyes[0]);
            Release(eyes[1]);
        }
    }
}

TEST_CASE("Sharpening stays inside the video range on the hardest picture and has no gaps", "[sharpening][metal]")
{
    @autoreleasepool
    {
        SharpenGpu gpu;
        REQUIRE(gpu.Ready());
        // A one-pixel chequerboard of black and white with odd sizes: every pixel wants to overshoot.
        const uint32_t width = 31, height = 21, planeWidth = 40, planeHeight = 24;
        std::vector<uint8_t> board(width * height * 4, 255);
        for (uint32_t i = 0; i < width * height; ++i)
        {
            if ((i % width + i / width) % 2 == 0)
            {
                board[i * 4] = board[i * 4 + 1] = board[i * 4 + 2] = 0;
            }
        }
        id<MTLTexture> source = gpu.Texture(MTLPixelFormatRGBA8Unorm, width, height);
        [source replaceRegion:MTLRegionMake2D(0, 0, width, height) mipmapLevel:0 withBytes:board.data() bytesPerRow:width * 4];
        id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR32Float, planeWidth, planeHeight);
        id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG32Float, planeWidth / 2, planeHeight / 2);
        const std::vector<float> fill(planeWidth * planeHeight, -7.0f);
        [luma replaceRegion:MTLRegionMake2D(0, 0, planeWidth, planeHeight) mipmapLevel:0 withBytes:fill.data() bytesPerRow:planeWidth * 4];
        gpu.Run(gpu.sharpenNv12, source, luma, chroma, 0, width, height, false, 2.0f);
        const std::vector<float> y = Read<float>(luma, 1);
        size_t bad = 0, outside = 0;
        for (uint32_t row = 0; row < planeHeight; ++row)
        {
            for (uint32_t x = 0; x < planeWidth; ++x)
            {
                const float value = y[row * planeWidth + x];
                if (row >= height || x >= width)
                {
                    outside += value != -7.0f;
                    continue;
                }
                const float expected = ((x + row) % 2 == 0 ? 16.0f : 235.0f) / 255.0f;
                bad += !std::isfinite(value) || std::abs(value - expected) > 1e-5f;
            }
        }
        CHECK(bad == 0);
        CHECK(outside == 0);
        Release(chroma);
        Release(luma);
        Release(source);
    }
}
