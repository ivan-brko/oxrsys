// SPDX-License-Identifier: MPL-2.0
//
// Neither encode path may set kVTCompressionPropertyKey_RealTime, to true or to false (see
// VideoEncoder::Initialize). Both compression sessions are private, so this file defines
// VTSessionSetProperty itself: the linker prefers it over VideoToolbox's for everything linked into
// this program, and it notes each key before passing the call on. The helper's source is included
// for the same reason; its main() is renamed and never runs.

#include <catch2/catch_test_macros.hpp>

#include "VideoEncoder.h"

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#define main EncoderHelperMain
#include "main.mm"
#undef main

#include <dlfcn.h>

#include <mutex>
#include <set>
#include <string>
#include <utility>

namespace
{
std::mutex gKeysMutex;
std::set<std::string> gKeys; // set on compression sessions since the last TakeKeys()

std::set<std::string> TakeKeys()
{
    std::lock_guard<std::mutex> lock(gKeysMutex);
    return std::exchange(gKeys, {});
}

std::string Name(CFStringRef key)
{
    return [(__bridge NSString*)key UTF8String];
}

void CheckKeys(const std::set<std::string>& keys)
{
    // Proves that the calls were seen at all.
    CHECK(keys.count(Name(kVTCompressionPropertyKey_ExpectedFrameRate)) == 1);
    CHECK(keys.count(Name(kVTCompressionPropertyKey_RealTime)) == 0);
}
} // namespace

extern "C" OSStatus VTSessionSetProperty(VTSessionRef session, CFStringRef key, CFTypeRef value)
{
    static const auto real =
        reinterpret_cast<decltype(&VTSessionSetProperty)>(dlsym(RTLD_NEXT, "VTSessionSetProperty"));
    // Pixel transfer and decompression sessions have a RealTime of their own, which may be set.
    if (CFGetTypeID(session) == VTCompressionSessionGetTypeID())
    {
        std::lock_guard<std::mutex> lock(gKeysMutex);
        gKeys.insert(Name(key));
    }
    return real(session, key, value);
}

TEST_CASE("The in-process encoder leaves RealTime unset", "[video][encoder][videotoolbox]")
{
    @autoreleasepool
    {
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        id<MTLCommandQueue> queue = [device newCommandQueue];
        REQUIRE(queue != nil);
        for (const bool software : {false, true})
        {
            for (const auto codec : {oxr::protocol::VideoCodec::H264, oxr::protocol::VideoCodec::H265})
            {
                INFO("codec " << static_cast<int>(codec) << ", software " << software);
                TakeKeys();
                VideoEncoder encoder;
                encoder.SetForceSoftwareEncoderForTesting(software);
                REQUIRE(encoder.Initialize(128, 64, 60, 8,
                                           GraphicsContext::Metal((__bridge void*)device, (__bridge void*)queue),
                                           codec));
                encoder.SetBitrate(4);
                CheckKeys(TakeKeys());
                encoder.Shutdown();
            }
        }
        [queue release];
        [device release];
    }
}

TEST_CASE("The encoder helper leaves RealTime unset", "[video][encoder][videotoolbox][helper]")
{
    g.width = 128;
    g.height = 64;
    g.fps = 60;
    g.bitrateMbps = 8;
    g.keyframeIntervalSec = 2;
    for (const auto codec : {CodecCode::H264, CodecCode::H265})
    {
        INFO("codec " << CodecName(codec));
        g.codec = codec;
        TakeKeys();
        const InitStatus status = CreateSession();
        if (status == InitStatus::SessionCreateFailed)
        {
            SKIP("no hardware encoder here, so the helper creates no session");
        }
        CheckKeys(TakeKeys());
        VTCompressionSessionInvalidate(g.session);
        CFRelease(g.session);
        g.session = nullptr;
    }
}
