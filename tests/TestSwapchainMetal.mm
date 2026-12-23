// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "OpenXRPlatform.h"
#include "Swapchain.h"
#include "VulkanDispatch.h"

#import <Metal/Metal.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

// The runtime defines this in EntryPoint.cpp; the Vulkan swapchain code links against it.
VulkanDispatch gVulkanDispatch;

TEST_CASE("Metal swapchain preserves mipmap levels through array slice views and snapshots",
          "[graphics][swapchain][metal]")
{
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    REQUIRE(device != nil);
    id<MTLCommandQueue> queue = [device newCommandQueue];
    REQUIRE(queue != nil);
    GraphicsContext graphics = GraphicsContext::Metal((__bridge void*)device,
                                                       (__bridge void*)queue);

    auto demand = std::make_shared<std::atomic_bool>(true);
    XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    createInfo.format = MTLPixelFormatBGRA8Unorm;
    createInfo.sampleCount = 1;
    createInfo.width = 16;
    createInfo.height = 16;
    createInfo.faceCount = 1;
    createInfo.arraySize = 2;
    createInfo.mipCount = 5;
    Swapchain swapchain(graphics, &createInfo);
    REQUIRE(swapchain.InitializationResult() == XR_SUCCESS);
    CHECK(swapchain.GetMipCount() == 5);
    swapchain.SetStreamingSnapshotDemand(demand);

    std::vector<XrSwapchainImageMetalKHR> images(swapchain.GetImageCount(), {XR_TYPE_SWAPCHAIN_IMAGE_METAL_KHR});
    uint32_t imageCount = 0;
    REQUIRE(swapchain.EnumerateImages(static_cast<uint32_t>(images.size()), &imageCount,
                                      reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data())) == XR_SUCCESS);
    REQUIRE(imageCount > 0);
    for (uint32_t i = 0; i < imageCount; ++i)
    {
        id<MTLTexture> tex = (__bridge id<MTLTexture>)images[i].texture;
        REQUIRE(tex != nil);
        CHECK(tex.mipmapLevelCount == 5);
        CHECK(tex.arrayLength == 2);
    }

    uint32_t index = 0;
    REQUIRE(swapchain.AcquireImage(nullptr, &index) == XR_SUCCESS);
    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = XR_INFINITE_DURATION;
    REQUIRE(swapchain.WaitImage(&waitInfo) == XR_SUCCESS);
    REQUIRE(swapchain.ReleaseImage(nullptr) == XR_SUCCESS);

    const FrameImageSource leftSlice = swapchain.GetLastReleasedFrameImageSource(0);
    const FrameImageSource rightSlice = swapchain.GetLastReleasedFrameImageSource(1);
    REQUIRE(leftSlice.IsValid());
    REQUIRE(rightSlice.IsValid());
    CHECK(((__bridge id<MTLTexture>)leftSlice.GetImage()).mipmapLevelCount == 5);
    CHECK(((__bridge id<MTLTexture>)rightSlice.GetImage()).mipmapLevelCount == 5);

    [queue release];
    [device release];
}
