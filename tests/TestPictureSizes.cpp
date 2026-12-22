// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>
#include "PictureSizes.h"
#include <regex>
#include <string>
#include <thread>

namespace ps = oxrsys::picture_sizes;

TEST_CASE("Picture sizes: smallest, median, p90 and largest of a second", "[picturesizes]")
{
    ps::Window window;
    // 90 pictures of 1 to 90 KB, not in order; the largest is the key frame.
    for (int i = 0; i < 90; ++i)
    {
        const int kb = i * 37 % 90 + 1;
        window.Add(kb * 1000, kb == 90);
    }
    const ps::Summary summary = window.Consume();
    CHECK(summary.pictures == 90);
    CHECK(summary.keyframes == 1);
    CHECK(summary.minBytes == 1000);
    CHECK(summary.medianBytes == 45000);
    CHECK(summary.p90Bytes == 81000);
    CHECK(summary.maxBytes == 90000);
    CHECK(summary.maxOrdinaryBytes == 89000);

    // Every second starts anew.
    CHECK(window.Consume().pictures == 0);
    window.Add(5000, false);
    const ps::Summary one = window.Consume();
    CHECK(one.pictures == 1);
    CHECK(one.keyframes == 0);
    CHECK(one.minBytes == 5000);
    CHECK(one.medianBytes == 5000);
    CHECK(one.p90Bytes == 5000);
    CHECK(one.maxBytes == 5000);
    CHECK(one.maxOrdinaryBytes == 5000);
}

TEST_CASE("Picture sizes: one large picture shows in the largest, not in the median and p90", "[picturesizes]")
{
    ps::Window window;
    for (int i = 0; i < 89; ++i)
    {
        window.Add(60'000, false);
    }
    window.Add(550'000, false);
    const ps::Summary summary = window.Consume();
    CHECK(summary.medianBytes == 60'000);
    CHECK(summary.p90Bytes == 60'000);
    CHECK(summary.maxBytes == 550'000);
    CHECK(summary.maxOrdinaryBytes == 550'000);
}

TEST_CASE("Picture sizes: a window nobody reads keeps the newest pictures and does not grow", "[picturesizes]")
{
    ps::Window window;
    window.Add(9'000'000, true);
    for (size_t i = 0; i < ps::Window::kCapacity; ++i)
    {
        window.Add(1000, false);
    }
    const ps::Summary summary = window.Consume();
    CHECK(summary.pictures == ps::Window::kCapacity);
    CHECK(summary.keyframes == 0);
    CHECK(summary.maxBytes == 1000);
}

TEST_CASE("Picture sizes: written by one thread and read by another, every picture counts once", "[picturesizes]")
{
    ps::Window window;
    constexpr size_t kPictures = 400; // below the capacity, so that none may be overwritten
    std::thread writer([&] {
        for (size_t i = 0; i < kPictures; ++i)
        {
            window.Add(1000, false);
        }
    });
    size_t counted = 0;
    for (int i = 0; i < 100; ++i)
    {
        counted += window.Consume().pictures;
    }
    writer.join();
    counted += window.Consume().pictures;
    CHECK(counted == kPictures);
}

TEST_CASE("Picture sizes: the text is an addition that the readers of the line do not notice", "[picturesizes]")
{
    ps::Window window;
    window.Add(4'100, false);
    window.Add(57'340, false);
    window.Add(570'210, true);
    const std::string text = ps::Describe(window.Consume());
    CHECK(text == " pic_kb(min/med/p90/max=4.1/57.3/570.2/570.2) pics=3 keys=1 nokey_max=57.3");
    CHECK(ps::Describe({}) == " pic_kb(min/med/p90/max=0.0/0.0/0.0/0.0) pics=0 keys=0 nokey_max=0.0");

    // The end of the line as it was, and what the scripts look for in it (some with ".*" before a word, which takes the
    // last place it finds).
    const std::string before =
        "StreamingServer: encode queue(avg/p95=0.01/0.02ms) gpu(1.57/1.97) submit(0.000/0.000) callback(4.32/4.41) "
        "total(5.89/6.32) replaced=1 encDrops=2 keyframeReq=0 depthMax=1 sendDepth=1 sendDrops=3 tcpFail=0 udpRetrans=0 "
        "abr=off/stable profile=bitrate_only displayedAge=7.94ms reproj=2 stale=2 poseFallbacks=0 pacing=0.0/0.0ms "
        "pacedFlush=0 udpSendFail=0 pacingLateMax=0us";
    for (const char* pattern :
         {R"(encode queue.* gpu\(([\d.]+)/)", R"(encode queue.* total\(([\d.]+)/)", R"(encode queue.*callback\(([\d.]+)/)",
          R"(callback\(([\d.]+)/([\d.]+)\) total\(([\d.]+)/([\d.]+)\).*encDrops=(\d+))", R"(.*replaced=(\d+))",
          R"(.*sendDrops=(\d+))", R"(.*abr=(\S+))", R"(.*reproj=(\d+))", R"(.*pacingLateMax=(\d+)us)"})
    {
        CAPTURE(pattern);
        std::smatch old, now;
        const std::string after = before + text;
        const std::regex reader(pattern);
        REQUIRE(std::regex_search(before, old, reader));
        REQUIRE(std::regex_search(after, now, reader));
        for (size_t i = 1; i < old.size(); ++i)
        {
            CHECK(old[i].str() == now[i].str());
        }
    }
}
