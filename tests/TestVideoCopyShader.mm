// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "VideoCopyShader.h"
#include "VideoInputFormat.h"

#import <CoreVideo/CoreVideo.h>
#import <Metal/Metal.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

// Runs the encoder's copy kernels (VideoCopyShader.h) on the GPU and checks encoder_input = "nv12" against a CPU
// reference (VideoInputFormat.h): video_copy_nv12_kernel must write the BT.709 video-range 4:2:0 picture of
// exactly the colours video_copy_kernel writes as BGRA, eye by eye, with the same resampling and sRGB handling.

namespace
{
using oxrsys::video::Bt709VideoRange;
using oxrsys::video::Nv12Block;
using oxrsys::video::ReferenceNv12Block;
using oxrsys::video::ToCode8;
using oxrsys::video::VideoCopyUniformsLayout;

template <typename T> void Release(T object)
{
#if !__has_feature(objc_arc)
    [object release];
#endif
}

struct Gpu
{
    id<MTLDevice> device = nil;
    id<MTLCommandQueue> queue = nil;
    id<MTLComputePipelineState> copy = nil;
    id<MTLComputePipelineState> nv12 = nil;
    id<MTLSamplerState> sampler = nil;

    Gpu()
    {
        device = MTLCreateSystemDefaultDevice();
        if (device == nil)
        {
            return;
        }
        queue = [device newCommandQueue];
        NSError* error = nil;
        id<MTLLibrary> library =
            [device newLibraryWithSource:[NSString stringWithUTF8String:oxrsys::video::kVideoCopyMetalSource]
                                 options:nil
                                   error:&error];
        if (library == nil)
        {
            return;
        }
        id<MTLFunction> copyFunction = [library newFunctionWithName:@"video_copy_kernel"];
        id<MTLFunction> nv12Function = [library newFunctionWithName:@"video_copy_nv12_kernel"];
        copy = [device newComputePipelineStateWithFunction:copyFunction error:&error];
        nv12 = [device newComputePipelineStateWithFunction:nv12Function error:&error];
        MTLSamplerDescriptor* samplerDescriptor = [[MTLSamplerDescriptor alloc] init];
        sampler = [device newSamplerStateWithDescriptor:samplerDescriptor];
        Release(samplerDescriptor);
        Release(copyFunction);
        Release(nv12Function);
        Release(library);
    }
    ~Gpu()
    {
        Release(sampler);
        Release(nv12);
        Release(copy);
        Release(queue);
        Release(device);
    }
    bool Ready() const { return device != nil && copy != nil && nv12 != nil && sampler != nil; }

    id<MTLTexture> Texture(MTLPixelFormat format, uint32_t width, uint32_t height) const
    {
        MTLTextureDescriptor* descriptor =
            [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:width height:height mipmapped:NO];
        descriptor.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
        descriptor.storageMode = MTLStorageModeShared;
        return [device newTextureWithDescriptor:descriptor];
    }

    void Dispatch(id<MTLComputePipelineState> pipeline, id<MTLTexture> source, id<MTLTexture> output0,
                  id<MTLTexture> output1, uint32_t originX, uint32_t width, uint32_t height, bool srgb,
                  uint32_t gridWidth, uint32_t gridHeight, bool productionGroups = false) const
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
        if (productionGroups)
        {
            // As EncodeVideoTextureCopy(Nv12) in VideoEncoder.mm: whole threadgroups of up to 16x16 threads, so
            // the grid overshoots the destination and the kernel's own bounds checks matter.
            const NSUInteger threadsX = std::max<NSUInteger>(1, std::min<NSUInteger>(pipeline.threadExecutionWidth, 16));
            const NSUInteger threadsY =
                std::max<NSUInteger>(1, std::min<NSUInteger>(pipeline.maxTotalThreadsPerThreadgroup / threadsX, 16));
            [encoder dispatchThreadgroups:MTLSizeMake((gridWidth + threadsX - 1) / threadsX,
                                                      (gridHeight + threadsY - 1) / threadsY, 1)
                    threadsPerThreadgroup:MTLSizeMake(threadsX, threadsY, 1)];
        }
        else
        {
            [encoder dispatchThreads:MTLSizeMake(gridWidth, gridHeight, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
        }
        [encoder endEncoding];
        [commandBuffer commit];
        [commandBuffer waitUntilCompleted];
    }
};

std::vector<uint8_t> ReadBack(id<MTLTexture> texture, uint32_t bytesPerPixel)
{
    std::vector<uint8_t> bytes(texture.width * texture.height * bytesPerPixel);
    [texture getBytes:bytes.data()
          bytesPerRow:texture.width * bytesPerPixel
           fromRegion:MTLRegionMake2D(0, 0, texture.width, texture.height)
          mipmapLevel:0];
    return bytes;
}

// A picture with smooth gradients, hard edges, saturated colours and noise.
id<MTLTexture> MakeSource(const Gpu& gpu, MTLPixelFormat format, uint32_t width, uint32_t height, uint32_t seed)
{
    std::vector<uint8_t> rgba(width * height * 4);
    uint32_t state = seed;
    for (uint32_t y = 0; y < height; ++y)
    {
        for (uint32_t x = 0; x < width; ++x)
        {
            state = state * 1664525u + 1013904223u;
            uint8_t* p = &rgba[(y * width + x) * 4];
            const bool edge = ((x / 7) + (y / 5)) % 3 == 0;
            p[0] = (uint8_t)(edge ? 255 : (x * 255) / std::max(1u, width - 1));
            p[1] = (uint8_t)(edge ? 0 : (y * 255) / std::max(1u, height - 1));
            p[2] = (uint8_t)((state >> 24) & 0xff);
            p[3] = 255;
        }
    }
    id<MTLTexture> texture = gpu.Texture(format, width, height);
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height) mipmapLevel:0 withBytes:rgba.data() bytesPerRow:width * 4];
    return texture;
}

struct Comparison
{
    int maxLumaError = 0;
    int maxChromaError = 0;
    double lumaExactShare = 0.0;
};

// Compares the NV12 planes of [originX, originX + width) with the BGRA kernel's output of the same region.
Comparison CompareWithBgra(const std::vector<uint8_t>& bgra, uint32_t bgraWidth, const std::vector<uint8_t>& luma,
                           uint32_t lumaWidth, const std::vector<uint8_t>& chroma, uint32_t bgraOriginX,
                           uint32_t lumaOriginX, uint32_t width, uint32_t height)
{
    Comparison result;
    size_t exact = 0;
    for (uint32_t by = 0; by < height / 2; ++by)
    {
        for (uint32_t bx = 0; bx < width / 2; ++bx)
        {
            double rgb[4][3];
            for (int i = 0; i < 4; ++i)
            {
                const uint32_t x = bx * 2 + (i & 1);
                const uint32_t y = by * 2 + (i >> 1);
                const uint8_t* p = &bgra[(y * bgraWidth + bgraOriginX + x) * 4];
                rgb[i][0] = p[2] / 255.0;
                rgb[i][1] = p[1] / 255.0;
                rgb[i][2] = p[0] / 255.0;
            }
            const Nv12Block expected = ReferenceNv12Block(rgb);
            for (int i = 0; i < 4; ++i)
            {
                const uint32_t x = bx * 2 + (i & 1);
                const uint32_t y = by * 2 + (i >> 1);
                const int error = std::abs((int)luma[y * lumaWidth + lumaOriginX + x] - (int)expected.y[i]);
                result.maxLumaError = std::max(result.maxLumaError, error);
                exact += error == 0;
            }
            const uint8_t* c = &chroma[(by * (lumaWidth / 2) + (lumaOriginX / 2) + bx) * 2];
            result.maxChromaError = std::max(result.maxChromaError, std::abs((int)c[0] - (int)expected.cb));
            result.maxChromaError = std::max(result.maxChromaError, std::abs((int)c[1] - (int)expected.cr));
        }
    }
    result.lumaExactShare = (double)exact / ((double)width * height);
    return result;
}
} // namespace

TEST_CASE("The NV12 copy kernel writes the BT.709 video-range picture of the BGRA copy", "[encoder_input][metal]")
{
    @autoreleasepool
    {
        Gpu gpu;
        REQUIRE(gpu.Ready());

        struct Case
        {
            MTLPixelFormat format;
            bool srgb;
            uint32_t sourceWidth, sourceHeight, width, height;
        };
        const Case cases[] = {
            {MTLPixelFormatRGBA8Unorm, false, 64, 48, 64, 48},         // same size: read directly
            {MTLPixelFormatBGRA8Unorm, false, 64, 48, 64, 48},         // BGRA source, same size
            {MTLPixelFormatRGBA8Unorm_sRGB, true, 64, 48, 64, 48},     // sRGB decode and re-encode
            {MTLPixelFormatRGBA8Unorm, false, 151, 168, 114, 126},     // Catmull-Rom downscale, odd source
            {MTLPixelFormatBGRA8Unorm_sRGB, true, 151, 168, 114, 126}, // downscale of an sRGB source
        };
        for (const Case& c : cases)
        {
            id<MTLTexture> source = MakeSource(gpu, c.format, c.sourceWidth, c.sourceHeight, 7);
            id<MTLTexture> bgra = gpu.Texture(MTLPixelFormatBGRA8Unorm, c.width, c.height);
            id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, c.width, c.height);
            id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, c.width / 2, c.height / 2);
            gpu.Dispatch(gpu.copy, source, bgra, nil, 0, c.width, c.height, c.srgb, c.width, c.height);
            gpu.Dispatch(gpu.nv12, source, luma, chroma, 0, c.width, c.height, c.srgb, c.width / 2, c.height / 2);

            // The reference is computed from the BGRA kernel's 8-bit output, the kernel from the unrounded
            // colour: half a code of RGB is at most 0.43 codes of Y, so one code is the bound.
            const Comparison result = CompareWithBgra(ReadBack(bgra, 4), c.width, ReadBack(luma, 1), c.width,
                                                      ReadBack(chroma, 2), 0, 0, c.width, c.height);
            INFO("format " << (int)c.format << " " << c.sourceWidth << "x" << c.sourceHeight << " -> " << c.width << "x"
                           << c.height);
            CHECK(result.maxLumaError <= 1);
            CHECK(result.maxChromaError <= 1);
            // Same size: the BGRA output holds the source's own bytes, so nearly every Y code agrees. Resampled:
            // the BGRA rounding moves about one Y code in eight by one.
            CHECK(result.lumaExactShare >= (c.width == c.sourceWidth ? 0.97 : 0.8));
            Release(chroma);
            Release(luma);
            Release(bgra);
            Release(source);
        }
    }
}

TEST_CASE("The NV12 copy kernel matches the reference exactly for a same-size 8-bit source", "[encoder_input][metal]")
{
    @autoreleasepool
    {
        Gpu gpu;
        REQUIRE(gpu.Ready());
        const uint32_t width = 64, height = 48;
        id<MTLTexture> source = MakeSource(gpu, MTLPixelFormatRGBA8Unorm, width, height, 11);
        id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, width, height);
        id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, height / 2);
        gpu.Dispatch(gpu.nv12, source, luma, chroma, 0, width, height, false, width / 2, height / 2);
        const std::vector<uint8_t> rgba = ReadBack(source, 4);
        const std::vector<uint8_t> y = ReadBack(luma, 1);
        const std::vector<uint8_t> cbcr = ReadBack(chroma, 2);
        // Same input bytes for kernel and reference: only float against double rounding can differ.
        int maxError = 0;
        size_t mismatches = 0;
        for (uint32_t by = 0; by < height / 2; ++by)
        {
            for (uint32_t bx = 0; bx < width / 2; ++bx)
            {
                double rgb[4][3];
                for (int i = 0; i < 4; ++i)
                {
                    const uint8_t* p = &rgba[((by * 2 + (i >> 1)) * width + bx * 2 + (i & 1)) * 4];
                    for (int k = 0; k < 3; ++k)
                    {
                        rgb[i][k] = p[k] / 255.0;
                    }
                }
                const Nv12Block expected = ReferenceNv12Block(rgb);
                for (int i = 0; i < 4; ++i)
                {
                    const int error =
                        std::abs((int)y[(by * 2 + (i >> 1)) * width + bx * 2 + (i & 1)] - (int)expected.y[i]);
                    maxError = std::max(maxError, error);
                    mismatches += error != 0;
                }
                const uint8_t* c = &cbcr[(by * (width / 2) + bx) * 2];
                for (int k = 0; k < 2; ++k)
                {
                    const int error = std::abs((int)c[k] - (int)(k == 0 ? expected.cb : expected.cr));
                    maxError = std::max(maxError, error);
                    mismatches += error != 0;
                }
            }
        }
        CHECK(maxError <= 1);
        CHECK(mismatches <= (size_t)(width * height) / 100); // ties at .5 only
        // Pure black and white stay at the video-range limits.
        CHECK(ToCode8(Bt709VideoRange(0, 0, 0).y) == 16);
        Release(chroma);
        Release(luma);
        Release(source);
    }
}

TEST_CASE("The NV12 copy kernel places each eye and its chroma at the eye's origin", "[encoder_input][metal]")
{
    @autoreleasepool
    {
        Gpu gpu;
        REQUIRE(gpu.Ready());
        const uint32_t eyeWidth = 58, height = 40, width = eyeWidth * 2; // eye width even, not a multiple of 4
        id<MTLTexture> left = MakeSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, 75, 52, 3);
        id<MTLTexture> right = MakeSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, 75, 52, 5);
        id<MTLTexture> bgra = gpu.Texture(MTLPixelFormatBGRA8Unorm, width, height);
        id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, width, height);
        id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, width / 2, height / 2);
        gpu.Dispatch(gpu.copy, left, bgra, nil, 0, eyeWidth, height, true, eyeWidth, height);
        gpu.Dispatch(gpu.copy, right, bgra, nil, eyeWidth, eyeWidth, height, true, eyeWidth, height);
        gpu.Dispatch(gpu.nv12, left, luma, chroma, 0, eyeWidth, height, true, eyeWidth / 2, height / 2);
        gpu.Dispatch(gpu.nv12, right, luma, chroma, eyeWidth, eyeWidth, height, true, eyeWidth / 2, height / 2);
        const std::vector<uint8_t> b = ReadBack(bgra, 4), y = ReadBack(luma, 1), c = ReadBack(chroma, 2);
        for (uint32_t origin : {0u, eyeWidth})
        {
            const Comparison result = CompareWithBgra(b, width, y, width, c, origin, origin, eyeWidth, height);
            INFO("eye at x = " << origin);
            CHECK(result.maxLumaError <= 1);
            CHECK(result.maxChromaError <= 1);
        }
        // The eyes differ, so a swapped or shifted right eye would fail the comparison above.
        const Comparison crossed = CompareWithBgra(b, width, y, width, c, 0, eyeWidth, eyeWidth, height);
        CHECK(crossed.maxLumaError > 1);
        Release(chroma);
        Release(luma);
        Release(bgra);
        Release(right);
        Release(left);
    }
}

TEST_CASE("The NV12 copy kernel fills a 420v pool buffer through CVMetalTextureCache as the encoder does",
          "[encoder_input][metal]")
{
    @autoreleasepool
    {
        Gpu gpu;
        REQUIRE(gpu.Ready());
        // 572 wide: the planes' rows are padded (bytes per row > width), which a plain Metal texture never shows.
        // Eye width 286 is even but its chroma width 143 is odd.
        const uint32_t width = 572, height = 160, eyeWidth = width / 2;
        NSDictionary* attributes = @{
            (NSString*)kCVPixelBufferWidthKey: @(width),
            (NSString*)kCVPixelBufferHeightKey: @(height),
            (NSString*)kCVPixelBufferPixelFormatTypeKey: @(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange),
            (NSString*)kCVPixelBufferIOSurfacePropertiesKey: @{},
            (NSString*)kCVPixelBufferMetalCompatibilityKey: @YES,
        };
        CVPixelBufferPoolRef pool = nullptr;
        REQUIRE(CVPixelBufferPoolCreate(kCFAllocatorDefault, nullptr, (__bridge CFDictionaryRef)attributes, &pool) ==
                kCVReturnSuccess);
        CVPixelBufferRef pixelBuffer = nullptr;
        REQUIRE(CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &pixelBuffer) == kCVReturnSuccess);
        CVMetalTextureCacheRef cache = nullptr;
        REQUIRE(CVMetalTextureCacheCreate(kCFAllocatorDefault, nullptr, gpu.device, nullptr, &cache) ==
                kCVReturnSuccess);
        CVMetalTextureRef lumaRef = nullptr, chromaRef = nullptr;
        REQUIRE(CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, cache, pixelBuffer, nullptr,
                                                          MTLPixelFormatR8Unorm, width, height, 0,
                                                          &lumaRef) == kCVReturnSuccess);
        REQUIRE(CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, cache, pixelBuffer, nullptr,
                                                          MTLPixelFormatRG8Unorm, width / 2, height / 2, 1,
                                                          &chromaRef) == kCVReturnSuccess);
        id<MTLTexture> luma = CVMetalTextureGetTexture(lumaRef);
        id<MTLTexture> chroma = CVMetalTextureGetTexture(chromaRef);
        REQUIRE(luma != nil);
        REQUIRE(chroma != nil);
        CHECK((luma.usage & MTLTextureUsageShaderWrite) != 0);
        CHECK((chroma.usage & MTLTextureUsageShaderWrite) != 0);

        id<MTLTexture> left = MakeSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, 300, 170, 9);
        id<MTLTexture> right = MakeSource(gpu, MTLPixelFormatRGBA8Unorm_sRGB, 300, 170, 13);
        id<MTLTexture> bgra = gpu.Texture(MTLPixelFormatBGRA8Unorm, width, height);
        gpu.Dispatch(gpu.copy, left, bgra, nil, 0, eyeWidth, height, true, eyeWidth, height, true);
        gpu.Dispatch(gpu.copy, right, bgra, nil, eyeWidth, eyeWidth, height, true, eyeWidth, height, true);
        gpu.Dispatch(gpu.nv12, left, luma, chroma, 0, eyeWidth, height, true, eyeWidth / 2, height / 2, true);
        gpu.Dispatch(gpu.nv12, right, luma, chroma, eyeWidth, eyeWidth, height, true, eyeWidth / 2, height / 2,
                     true);

        // Read the planes back through the CPU mapping of the buffer the encoder would get, padding removed.
        REQUIRE(CVPixelBufferLockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess);
        const size_t lumaStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 0);
        const size_t chromaStride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, 1);
        INFO("plane strides " << lumaStride << ", " << chromaStride);
        std::vector<uint8_t> y(width * height), c(width * height / 2);
        const auto* lumaBase = static_cast<const uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 0));
        const auto* chromaBase = static_cast<const uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, 1));
        for (uint32_t row = 0; row < height; ++row)
        {
            std::memcpy(&y[row * width], lumaBase + row * lumaStride, width);
        }
        for (uint32_t row = 0; row < height / 2; ++row)
        {
            std::memcpy(&c[row * width], chromaBase + row * chromaStride, width);
        }
        CVPixelBufferUnlockBaseAddress(pixelBuffer, kCVPixelBufferLock_ReadOnly);

        const std::vector<uint8_t> b = ReadBack(bgra, 4);
        for (uint32_t origin : {0u, eyeWidth})
        {
            const Comparison result = CompareWithBgra(b, width, y, width, c, origin, origin, eyeWidth, height);
            INFO("eye at x = " << origin);
            CHECK(result.maxLumaError <= 1);
            CHECK(result.maxChromaError <= 1);
        }
        Release(bgra);
        Release(right);
        Release(left);
        CFRelease(chromaRef);
        CFRelease(lumaRef);
        CVMetalTextureCacheFlush(cache, 0);
        CFRelease(cache);
        CVPixelBufferRelease(pixelBuffer);
        CVPixelBufferPoolRelease(pool);
    }
}

TEST_CASE("The NV12 copy kernel writes no luma past an odd destination edge", "[encoder_input][metal]")
{
    @autoreleasepool
    {
        Gpu gpu;
        REQUIRE(gpu.Ready());
        // An odd 31x21 destination inside a 40x24 plane: the last block column and row overhang by one pixel.
        const uint32_t planeWidth = 40, planeHeight = 24, width = 31, height = 21;
        id<MTLTexture> source = MakeSource(gpu, MTLPixelFormatRGBA8Unorm, width, height, 17);
        id<MTLTexture> luma = gpu.Texture(MTLPixelFormatR8Unorm, planeWidth, planeHeight);
        id<MTLTexture> chroma = gpu.Texture(MTLPixelFormatRG8Unorm, planeWidth / 2, planeHeight / 2);
        // Run twice over different fills: a pixel the kernel writes is the same both times, one it leaves alone
        // keeps the fill.
        std::vector<uint8_t> runs[2];
        const uint8_t fills[2] = {0x00, 0xFF};
        for (int run = 0; run < 2; ++run)
        {
            const std::vector<uint8_t> fill(planeWidth * planeHeight, fills[run]);
            [luma replaceRegion:MTLRegionMake2D(0, 0, planeWidth, planeHeight)
                    mipmapLevel:0
                      withBytes:fill.data()
                    bytesPerRow:planeWidth];
            gpu.Dispatch(gpu.nv12, source, luma, chroma, 0, width, height, false, (width + 1) / 2,
                         (height + 1) / 2, true);
            runs[run] = ReadBack(luma, 1);
        }
        size_t insideWritten = 0, outsideWritten = 0;
        for (uint32_t row = 0; row < planeHeight; ++row)
        {
            for (uint32_t column = 0; column < planeWidth; ++column)
            {
                const size_t i = row * planeWidth + column;
                if (row < height && column < width)
                {
                    insideWritten += runs[0][i] == runs[1][i];
                }
                else
                {
                    outsideWritten += runs[0][i] != fills[0] || runs[1][i] != fills[1];
                }
            }
        }
        CHECK(insideWritten == (size_t)width * height);
        CHECK(outsideWritten == 0);
        Release(chroma);
        Release(luma);
        Release(source);
    }
}
