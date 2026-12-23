// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "EncoderKeyframes.h"
#include "KeyframeRequestPolicy.h"

#include <cstdint>
#include <limits>
#include <vector>

using oxrsys::KeyframeRequestCoalescer;
using oxrsys::kKeyframeCoalesceWindowNs;
using oxrsys::kKeyframePendingTimeoutNs;

namespace
{
constexpr int64_t kMs = 1'000'000;
} // namespace

TEST_CASE("Keyframe coalescing: the window constants match the documented policy",
          "[keyframe-coalescing]")
{
    CHECK(kKeyframeCoalesceWindowNs == 200 * kMs);
    CHECK(kKeyframePendingTimeoutNs == 300 * kMs);
}

TEST_CASE("Keyframe coalescing: the first request forces an IDR", "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    CHECK(coalescer.OnRequest(1'000 * kMs));
}

TEST_CASE("Keyframe coalescing: requests while an IDR is pending are ignored",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    // The client keeps asking at 10 Hz while the IDR is encoded and sent.
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'200 * kMs));
}

TEST_CASE("Keyframe coalescing: requests shortly after the IDR is sent are ignored",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.OnKeyframeSent(1'030 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'031 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs - 1));
}

TEST_CASE("Keyframe coalescing: a request after the window forces a new IDR",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.OnKeyframeSent(1'030 * kMs);
    // Recovery is not starved: the IDR was lost too, and the client asks again.
    CHECK(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs));
    // That request is pending again.
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs + kKeyframeCoalesceWindowNs + 50 * kMs));
}

TEST_CASE("Keyframe coalescing: a periodic keyframe also answers requests",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    coalescer.OnKeyframeSent(1'000 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'000 * kMs + kKeyframeCoalesceWindowNs));
}

TEST_CASE("Keyframe coalescing: an IDR that never goes out stops holding requests back",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    CHECK_FALSE(coalescer.OnRequest(1'000 * kMs + kKeyframePendingTimeoutNs - 1));
    CHECK(coalescer.OnRequest(1'000 * kMs + kKeyframePendingTimeoutNs));
}

TEST_CASE("Keyframe coalescing: requests after a server-forced IDR coalesce into it",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    // A dropped P-frame forced an IDR even right after the last keyframe was sent.
    coalescer.OnKeyframeSent(1'000 * kMs);
    coalescer.OnForced(1'010 * kMs);
    // The client notices the broken chain and asks; the forced IDR answers it.
    CHECK_FALSE(coalescer.OnRequest(1'020 * kMs));
    coalescer.OnKeyframeSent(1'040 * kMs);
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'040 * kMs + kKeyframeCoalesceWindowNs));
}

TEST_CASE("Keyframe coalescing: reset forgets the previous session", "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    REQUIRE(coalescer.OnRequest(1'000 * kMs));
    coalescer.Reset();
    CHECK(coalescer.OnRequest(1'001 * kMs));
}

TEST_CASE("Keyframe coalescing: a client whose decoder could not take the keyframe gets a new one at once",
          "[keyframe-coalescing]")
{
    KeyframeRequestCoalescer coalescer;
    // A periodic keyframe goes out; the client's decoder has no input buffer for it.
    coalescer.OnKeyframeSent(1'000 * kMs);
    // An ordinary request inside the window is still answered by that keyframe...
    CHECK_FALSE(coalescer.OnRequest(1'010 * kMs));
    // ...but one that says the keyframe failed forces a new IDR.
    CHECK(coalescer.OnRequest(1'015 * kMs, true));
    // While that IDR is pending, further requests coalesce into it, failed keyframe or not.
    CHECK_FALSE(coalescer.OnRequest(1'020 * kMs, true));
    CHECK_FALSE(coalescer.OnRequest(1'030 * kMs));
    coalescer.OnKeyframeSent(1'050 * kMs);
    // The usual window holds after it, and a new failure is again served at once.
    CHECK_FALSE(coalescer.OnRequest(1'100 * kMs));
    CHECK(coalescer.OnRequest(1'110 * kMs, true));
}

// keyframe_interval_sec = 0: keyframes only when one is needed. The Mac's side of every way in which a headset can need
// one, in a small stream over the cable with StreamingServer's order of calls. The headset's side follows the Android
// client: it holds pictures back until a keyframe once its decoder did not take one or was built again, and asks every
// 150 ms until one goes in. It does not look for gaps in the pictures: over TCP there are none but the Mac's own.
namespace
{

constexpr int64_t kPictureNs = 11'111'111; // 90 Hz

struct CableStream
{
    enum class Fate
    {
        Shown,
        LostInEncoder,   // the encoder dropped it: no later picture refers to it
        LeftOutOfQueue,  // encoded and then left out by the Mac (ForceKeyframeAfterDrop)
        NotSent,         // encoded, and there was no connection to send it on
        RefusedByDecoder // arrived, and the decoder did not take it
    };

    uint32_t intervalSec = 0;
    int64_t now = 1'000 * kMs;
    uint32_t index = 0;
    std::vector<uint32_t> keyframes; // that the encoder was told to make
    bool wrongReference = false;     // the headset's next P picture would refer to one it never had
    bool headsetWaits = false;       // the headset holds pictures back and asks
    int requests = 0;
    int requestsToLose = 0;

    oxrsys::KeyframePlanner::Why Picture(Fate fate = Fate::Shown)
    {
        now += kPictureNs;
        if (headsetWaits && now - lastRequestNs_ >= 150 * kMs)
        {
            Ask();
        }
        const auto why = planner_.Next(index, now, asked_, intervalSec, 90);
        asked_ = false;
        const bool keyframe = why != oxrsys::KeyframePlanner::Why::No;
        if (keyframe)
        {
            keyframes.push_back(index);
        }
        switch (fate)
        {
            case Fate::LostInEncoder:
                break;
            case Fate::LeftOutOfQueue:
                wrongReference = true;
                asked_ = true;
                coalescer_.OnForced(now);
                break;
            case Fate::NotSent:
                wrongReference = true;
                planner_.OnNotSent(index);
                break;
            case Fate::RefusedByDecoder:
            case Fate::Shown:
                if (keyframe)
                {
                    coalescer_.OnKeyframeSent(now);
                    planner_.OnKeyframeSent(index);
                }
                if (fate == Fate::RefusedByDecoder)
                {
                    headsetWaits = true;
                }
                else if (keyframe)
                {
                    headsetWaits = false;
                    wrongReference = false;
                }
                break;
        }
        ++index;
        return why;
    }

    void Pictures(int count, Fate fate = Fate::Shown)
    {
        for (int i = 0; i < count; ++i)
        {
            Picture(fate);
        }
    }

    void Ask(bool keyframeFailed = false)
    {
        lastRequestNs_ = now;
        ++requests;
        if (requestsToLose > 0)
        {
            --requestsToLose;
        }
        else if (coalescer_.OnRequest(now, keyframeFailed))
        {
            asked_ = true;
        }
    }

private:
    oxrsys::KeyframeRequestCoalescer coalescer_;
    oxrsys::KeyframePlanner planner_;
    bool asked_ = false;
    int64_t lastRequestNs_ = 0;
};

using Fate = CableStream::Fate;
using Why = oxrsys::KeyframePlanner::Why;

// A stream that runs well, a second after its start.
CableStream Running()
{
    CableStream stream;
    stream.Pictures(90);
    stream.keyframes.clear();
    return stream;
}

} // namespace

TEST_CASE("Keyframes on request: the start of a stream has some, and then none come by the clock", "[keyframe-on-request]")
{
    CableStream stream;
    stream.Pictures(90 * 3600);
    CHECK(stream.keyframes == std::vector<uint32_t>{0, 1, 2, 3, 4});

    // With an interval it is as it was.
    CableStream clock;
    clock.intervalSec = 2;
    clock.Pictures(400);
    CHECK(clock.keyframes == std::vector<uint32_t>{0, 1, 2, 3, 4, 180, 360});
}

TEST_CASE("Keyframes on request: over anything but the cable the clock stays", "[keyframe-on-request]")
{
    CHECK(oxrsys::KeyframeIntervalFor(0, true) == 0);
    CHECK(oxrsys::KeyframeIntervalFor(0, false) == 2);
    CHECK(oxrsys::KeyframeIntervalFor(5, true) == 5);
    CHECK(oxrsys::KeyframeIntervalFor(5, false) == 5);
}

TEST_CASE("Keyframes on request: the headset asks, and gets one", "[keyframe-on-request]")
{
    CableStream stream = Running();
    SECTION("its decoder did not take a picture, or it was built again")
    {
        stream.Picture(Fate::RefusedByDecoder);
        stream.Pictures(2);
        CHECK(stream.requests == 1);
    }
    SECTION("the request itself is lost")
    {
        stream.requestsToLose = 2;
        stream.Picture(Fate::RefusedByDecoder);
        stream.Pictures(20);
        CHECK(stream.headsetWaits); // still, and it asks again
        stream.Pictures(12);
        CHECK(stream.requests == 3);
    }
    SECTION("the keyframe that it gets is refused too")
    {
        stream.Picture(Fate::RefusedByDecoder);
        CHECK(stream.Picture(Fate::RefusedByDecoder) == Why::Asked);
        CHECK(stream.keyframes.size() == 1);
        stream.Ask(true); // it says so, and does not wait for the 150 ms
        CHECK(stream.Picture() == Why::Asked);
        CHECK(stream.keyframes.size() == 2);
        stream.keyframes.pop_back();
    }
    SECTION("no pictures for three seconds, as when the application loads: it asks because nothing comes")
    {
        for (int i = 0; i < 20; ++i)
        {
            stream.now += 150 * kMs;
            stream.Ask();
        }
        CHECK(stream.Picture() == Why::Asked);
    }
    CHECK_FALSE(stream.headsetWaits);
    CHECK(stream.keyframes.size() == 1); // one is enough
    stream.Pictures(9000);
    CHECK(stream.keyframes.size() == 1);
}

TEST_CASE("Keyframes on request: the Mac left a picture out, which the headset cannot know", "[keyframe-on-request]")
{
    CableStream stream = Running();
    SECTION("left out of the queue")
    {
        stream.Picture(Fate::LeftOutOfQueue);
        CHECK(stream.Picture() == Why::Asked);
        CHECK(stream.keyframes.size() == 1);
    }
    SECTION("not sent")
    {
        stream.Picture(Fate::NotSent);
        CHECK(stream.Picture() == Why::Owed);
        CHECK(stream.keyframes.size() == 1);
    }
    SECTION("the keyframe for it is lost in the encoder: again after 300 ms, not never")
    {
        stream.Picture(Fate::LeftOutOfQueue);
        CHECK(stream.Picture(Fate::LostInEncoder) == Why::Asked);
        stream.Pictures(26);
        CHECK(stream.wrongReference);
        CHECK(stream.keyframes.size() == 1);
        stream.Pictures(2);
        CHECK(stream.keyframes.size() == 2);
    }
    SECTION("the keyframe for it is not sent: likewise")
    {
        stream.Picture(Fate::LeftOutOfQueue);
        stream.Picture(Fate::NotSent);
        stream.Pictures(28);
        CHECK(stream.keyframes.size() == 2);
    }
    CHECK_FALSE(stream.wrongReference);
    CHECK(stream.requests == 0); // the headset asked for nothing
    stream.keyframes.clear();
    stream.Pictures(9000);
    CHECK(stream.keyframes.empty());
}

TEST_CASE("Keyframes on request: the connection for the pictures comes two seconds after the start",
          "[keyframe-on-request]")
{
    CableStream stream;
    stream.Pictures(180, Fate::NotSent);
    CHECK(stream.keyframes.size() >= 10);
    CHECK(stream.keyframes.size() <= 12); // the first five, then one in 300 ms and not every picture
    stream.Pictures(28);
    CHECK_FALSE(stream.wrongReference);
}

TEST_CASE("Keyframes on request: a keyframe from before the damage does not pay for it", "[keyframe-on-request]")
{
    oxrsys::KeyframePlanner planner;
    CHECK(planner.Next(100, 1'000 * kMs, true, 0, 90) == Why::Asked);
    // Picture 101 was left out while 100 was still waiting to be sent; 102 is forced for it. Then 100 goes out.
    CHECK(planner.Next(102, 1'022 * kMs, true, 0, 90) == Why::Asked);
    planner.OnKeyframeSent(100);
    CHECK(planner.Next(103, 1'033 * kMs, false, 0, 90) == Why::No);
    CHECK(planner.Next(130, 1'022 * kMs + kKeyframePendingTimeoutNs, false, 0, 90) == Why::Owed);
    planner.OnKeyframeSent(130);
    CHECK(planner.Next(300, 5'000 * kMs, false, 0, 90) == Why::No);

    // The index may wrap.
    CHECK(planner.Next(0xffff'fffe, 6'000 * kMs, true, 0, 90) == Why::Asked);
    planner.OnKeyframeSent(6);
    CHECK(planner.Next(7, 9'000 * kMs, false, 0, 90) == Why::No);

    // The next connection starts without debts.
    CHECK(planner.Next(8, 9'010 * kMs, true, 0, 90) == Why::Asked);
    planner.Reset();
    CHECK(planner.Next(9, 10'000 * kMs, false, 0, 90) == Why::No);
}

TEST_CASE("Keyframes on request: the encoder's own limits", "[keyframe-on-request]")
{
    namespace ek = oxrsys::encoder_keyframes;
    CHECK(ek::LimitsFor(2, 90).pictures == 180);
    CHECK(ek::LimitsFor(2, 90).seconds == 2.0);
    CHECK(ek::LimitsFor(10, 0).pictures == 10);
    // 0 pictures would mean that the encoder chooses.
    CHECK(ek::LimitsFor(0, 90).pictures == std::numeric_limits<int32_t>::max());
    CHECK(ek::LimitsFor(0, 90).seconds == 0.0);
}
