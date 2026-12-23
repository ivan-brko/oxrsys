// SPDX-License-Identifier: MPL-2.0
// encode_sharpening together with headset_audio. Both have tests of their own (TestVideoSharpen.mm, TestHeadsetAudio.cpp);
// here an encoder at the everyday package's size and rate works beside the sending of the sound, in real time. The two
// share the Mac, not a connection: the sound has a socket and a thread of its own.

#include <catch2/catch_test_macros.hpp>

#include "SoundTestSupport.h"
#include "VideoEncoder.h"

#import <Metal/Metal.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

namespace
{

constexpr uint32_t kEyeWidth = 1512, kEyeHeight = 1680; // as drawn; sent 1520 wide

// Strokes and noise all over the eye: something to sharpen and to encode.
FrameImageSource Eye(id<MTLDevice> device, uint32_t seed)
{
    MTLTextureDescriptor* descriptor =
        [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm_sRGB
                                                           width:kEyeWidth
                                                          height:kEyeHeight
                                                       mipmapped:NO];
    descriptor.storageMode = MTLStorageModeShared;
    descriptor.usage = MTLTextureUsageShaderRead;
    id<MTLTexture> texture = [device newTextureWithDescriptor:descriptor];
    REQUIRE(texture != nil);
    std::vector<uint32_t> pixels(size_t(kEyeWidth) * kEyeHeight);
    uint32_t state = seed;
    for (size_t i = 0; i < pixels.size(); ++i)
    {
        state = state * 1664525u + 1013904223u;
        const size_t x = i % kEyeWidth + seed * 3, y = i / kEyeWidth;
        const uint32_t level = x % 9 == 0 || (x / 2 + y) % 13 == 0 ? 220 : 60 + (state >> 29);
        pixels[i] = 0xff000000u | level << 16 | level << 8 | level;
    }
    [texture replaceRegion:MTLRegionMake2D(0, 0, kEyeWidth, kEyeHeight)
               mipmapLevel:0
                 withBytes:pixels.data()
               bytesPerRow:kEyeWidth * sizeof(uint32_t)];

    FrameImageSource source = {};
    source.image = std::shared_ptr<void>((void*)texture, [](void* value) { [(id)value release]; });
    source.sourceWidth = source.imageWidth = kEyeWidth;
    source.sourceHeight = source.imageHeight = kEyeHeight;
    return source;
}

} // namespace

TEST_CASE("While the encoder sharpens 90 pictures a second no sound and no picture is lost",
          "[.smallchip][video][encoder][videotoolbox][sharpening][audio]")
{
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    REQUIRE(device != nil);
    id<MTLCommandQueue> queue = [device newCommandQueue];
    REQUIRE(queue != nil);
    GraphicsContext graphics = GraphicsContext::Metal((__bridge void*)device,
                                                       (__bridge void*)queue);
    constexpr std::chrono::nanoseconds kPeriod(11'111'111);
    constexpr uint32_t kPictures = 90;
    {
        const FrameImageSource eyes[2][2] = {{Eye(device, 1), Eye(device, 2)}, {Eye(device, 3), Eye(device, 4)}};
        std::atomic<uint32_t> encoded{0}, dropped{0};
        std::atomic<uint64_t> bytes{0};
        VideoEncoder encoder;
        VideoEncoder::SessionSettings settings;
        settings.width = 2 * 1520;
        settings.height = kEyeHeight;
        settings.fps = 90;
        settings.bitrateMbps = 50;
        settings.codec = oxr::protocol::VideoCodec::H265;
        settings.config.encoderInput = "nv12";
        settings.config.encoderPreset = "speed";
        settings.config.encoderRealtime = "unset";
        REQUIRE(encoder.InitializeFrom(settings, graphics));

        sound_test::Sound sound;
        const auto began = std::chrono::steady_clock::now();
        for (uint32_t i = 0; i < kPictures; ++i)
        {
            std::this_thread::sleep_until(began + i * kPeriod);
            // A busy Mac may need longer for a picture: wait for a free place then, as the test has no newer picture.
            const auto giveUp = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (encoder.GetInFlightFrameCount() >= 3 && std::chrono::steady_clock::now() < giveUp)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            encoder.SetSharpening(0.5f); // with every picture, as StreamingServer::EncodeThread
            FrameSource frame = {};
            frame.left = eyes[i % 2][0];
            frame.right = eyes[i % 2][1];
            REQUIRE(encoder.EncodeStereo(
                std::move(frame), std::chrono::nanoseconds((i + 1) * kPeriod).count(),
                [&](const uint8_t*, size_t size, bool, int64_t) { bytes.fetch_add(size); },
                [&](const VideoEncoder::FrameMetrics& metrics) { (metrics.frameDropped ? dropped : encoded).fetch_add(1); }));
        }
        encoder.FlushPendingFrames();
        REQUIRE(encoder.Shutdown(std::chrono::seconds(5)));
        const sound_test::Result heard = sound.End();

        CHECK(encoded.load() == kPictures);
        CHECK(dropped.load() == 0);
        CHECK(bytes.load() > 0);
        sound_test::CheckWhole(heard);
        CHECK(heard.received > 48'000 * 9 / 10); // about a second of it, beside the pictures
    }
    [queue release];
    [device release];
}
