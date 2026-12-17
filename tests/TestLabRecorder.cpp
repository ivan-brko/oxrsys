// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "InputManager.h"
#include "LabRecorder.h"
#include "StreamingFrameQueue.h"
#include "TrackingReceiver.h"

#include <Protocol.h>
#include <lab/lab_motion.h>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/param.h>
#include <unistd.h>

using namespace oxrsys::lab_records;

namespace
{

constexpr uint64_t kSpace = 7;

XrPosef PoseAt(float x, float yaw = 0.0f)
{
    return {{0.0f, std::sin(yaw / 2), 0.0f, std::cos(yaw / 2)}, {x, 1.6f, 0.0f}};
}

struct Eyes
{
    XrPosef poses[2];
};

Eyes EyesAt(float x, float yaw = 0.0f)
{
    return {{PoseAt(x - 0.03f, yaw), PoseAt(x + 0.03f, yaw)}};
}

void Locate(PoseHistory& history, int64_t id, const Eyes& eyes, int64_t displayTime, uint64_t space = kSpace)
{
    LocatedViews views;
    views.displayTime = displayTime;
    views.space = space;
    views.sample = {id, id + 1, id + 2, 12.5f};
    views.eyes[0] = eyes.poses[0];
    views.eyes[1] = eyes.poses[1];
    views.head = HeadCentre(eyes.poses);
    history.views.Push(views);
}

DrawnSample Find(const PoseHistory& history, const Eyes& eyes, int64_t displayTime, uint64_t space = kSpace)
{
    return FindDrawnSample(history, eyes.poses, space, displayTime);
}

class LabFolder
{
public:
    explicit LabFolder(const char* runId = "run-1")
    {
        std::string pattern = (std::filesystem::temp_directory_path() / "oxrsys-lab-XXXXXX").string();
        REQUIRE(mkdtemp(pattern.data()) != nullptr);
        parent_ = pattern;
        path = parent_ / runId;
        std::filesystem::create_directory(path);
        setenv("OXRSYS_LAB_DIR", path.c_str(), 1);
    }
    ~LabFolder()
    {
        unsetenv("OXRSYS_LAB_DIR");
        std::error_code ignored;
        std::filesystem::remove_all(parent_, ignored);
    }
    LabFolder(const LabFolder&) = delete;
    LabFolder& operator=(const LabFolder&) = delete;

    template <typename Record>
    std::vector<Record> Read(const char* name, lab::RecordKind kind) const
    {
        std::ifstream file(path / name, std::ios::binary);
        REQUIRE(file.is_open());
        lab::FileHeader header;
        REQUIRE(file.read(reinterpret_cast<char*>(&header), sizeof(header)));
        CHECK(std::memcmp(header.magic, lab::kMagic, sizeof(header.magic)) == 0);
        CHECK(header.version == lab::kFormatVersion);
        CHECK(header.record_kind == kind);
        CHECK(header.header_size == sizeof(header));
        CHECK(header.record_size == sizeof(Record));
        CHECK(path.filename() == header.run_id);
        CHECK(std::string(header.commit) == "test-commit");
        CHECK(std::string(header.app_id) == "oxrsys-runtime");
        std::vector<Record> records;
        Record record;
        while (file.read(reinterpret_cast<char*>(&record), sizeof(record)))
        {
            records.push_back(record);
        }
        CHECK(file.gcount() == 0); // no part of a record at the end
        return records;
    }
    std::vector<lab::MacFrame> Frames() const
    {
        return Read<lab::MacFrame>("mac-frames.labrec", lab::RecordKind::MacFrame);
    }
    std::vector<lab::Event> Events() const
    {
        return Read<lab::Event>("mac-events.labrec", lab::RecordKind::Event);
    }

    std::filesystem::path path;

private:
    std::filesystem::path parent_;
};

int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

lab::MacFrame FrameNow(int64_t sampleId)
{
    lab::MacFrame frame;
    frame.sample_id = sampleId;
    frame.submitted_ns = NowNs();
    return frame;
}

} // namespace

TEST_CASE("Drawn sample is found by its pose and not by the newest one", "[lab]")
{
    PoseHistory history;
    CHECK(Find(history, EyesAt(1.0f), 100).match == lab::SampleMatch::Unmatched);

    Locate(history, 11, EyesAt(1.0f), 100);
    Locate(history, 12, EyesAt(2.0f), 200); // the next frame, located before this one is submitted
    Locate(history, 13, EyesAt(3.0f), 100); // a newer pose under this frame's displayTime

    const DrawnSample drawn = Find(history, EyesAt(1.0f), 100);
    CHECK(drawn.match == lab::SampleMatch::Exact);
    CHECK(drawn.sample.id == 11);
    CHECK(drawn.sample.packetReceivedNs == 12);
    CHECK(drawn.sample.poseReadNs == 13);
    CHECK(drawn.sample.horizonMs == 12.5f);
    CHECK(drawn.hasHead);
    CHECK(drawn.timesLocated == 2);
    CHECK(Find(history, EyesAt(2.0f), 200).timesLocated == 1);
    CHECK(Find(history, EyesAt(2.0f), 300).timesLocated == 0);

    // displayTime never makes or prevents a match.
    CHECK(Find(history, EyesAt(2.0f), 100).sample.id == 12);
    const DrawnSample none = Find(history, EyesAt(1.5f), 100);
    CHECK(none.match == lab::SampleMatch::Unmatched);
    CHECK(none.sample.id == 0);
    CHECK(none.sample.horizonMs == -1.0f);

    // Both eyes count, and so does the space.
    Eyes oneEye = EyesAt(1.0f);
    oneEye.poses[1].position.x += 0.01f;
    CHECK(Find(history, oneEye, 100).match == lab::SampleMatch::Unmatched);
    CHECK(Find(history, EyesAt(1.0f), 100, kSpace + 1).match == lab::SampleMatch::Unmatched);

    // q and -q are the same rotation.
    Locate(history, 14, EyesAt(4.0f, 0.7f), 300);
    Eyes negated = EyesAt(4.0f, 0.7f);
    for (XrPosef& pose : negated.poses)
    {
        pose.orientation = {-pose.orientation.x, -pose.orientation.y, -pose.orientation.z, -pose.orientation.w};
    }
    CHECK(Find(history, negated, 300).sample.id == 14);
}

TEST_CASE("Equal poses are told apart by displayTime only", "[lab]")
{
    PoseHistory history;
    Locate(history, 21, EyesAt(1.0f), 100);
    Locate(history, 21, EyesAt(1.0f), 100); // the same sample twice is no tie
    CHECK(Find(history, EyesAt(1.0f), 999).match == lab::SampleMatch::Exact);

    Locate(history, 22, EyesAt(1.0f), 200);
    Locate(history, 23, EyesAt(1.0f), 300);
    for (const auto& [displayTime, id] : {std::pair<int64_t, int64_t>{100, 21}, {200, 22}, {300, 23}})
    {
        const DrawnSample drawn = Find(history, EyesAt(1.0f), displayTime);
        CHECK(drawn.match == lab::SampleMatch::TieBroken);
        CHECK(drawn.sample.id == id);
    }

    const DrawnSample noTime = Find(history, EyesAt(1.0f), 400);
    CHECK(noTime.match == lab::SampleMatch::Ambiguous);
    CHECK(noTime.sample.id == 0);

    Locate(history, 24, EyesAt(1.0f), 200); // two samples, one displayTime
    const DrawnSample sameTime = Find(history, EyesAt(1.0f), 200);
    CHECK(sameTime.match == lab::SampleMatch::Ambiguous);
    CHECK(sameTime.sample.id == 0);
    CHECK(sameTime.sample.packetReceivedNs == 0);
}

TEST_CASE("Nearly equal poses stay apart outside the tolerance", "[lab]")
{
    PoseHistory history;
    Locate(history, 31, EyesAt(0.0f), 100);
    Locate(history, 32, EyesAt(5 * kPoseTolerance), 200);
    Locate(history, 33, EyesAt(0.0f, 0.0001f), 300);
    CHECK(Find(history, EyesAt(0.0f), 200).sample.id == 31);
    CHECK(Find(history, EyesAt(5 * kPoseTolerance), 100).sample.id == 32);
    CHECK(Find(history, EyesAt(0.0f, 0.0001f), 100).sample.id == 33);
    CHECK(Find(history, EyesAt(0.0f), 100).match == lab::SampleMatch::Exact);

    // Inside the tolerance they count as equal.
    Locate(history, 34, EyesAt(0.5f * kPoseTolerance), 400);
    const DrawnSample drawn = Find(history, EyesAt(0.0f), 400);
    CHECK(drawn.match == lab::SampleMatch::TieBroken);
    CHECK(drawn.sample.id == 34);
}

TEST_CASE("A pose whose sample is not known gives no id", "[lab]")
{
    PoseHistory history;
    Locate(history, 0, EyesAt(1.0f), 100);
    CHECK(Find(history, EyesAt(1.0f), 100).match == lab::SampleMatch::Unknown);
    CHECK(Find(history, EyesAt(1.0f), 100).sample.id == 0);

    // It is still a competitor of a known one.
    Locate(history, 41, EyesAt(1.0f), 200);
    CHECK(Find(history, EyesAt(1.0f), 300).match == lab::SampleMatch::Ambiguous);
    CHECK(Find(history, EyesAt(1.0f), 100).match == lab::SampleMatch::Unknown);
    CHECK(Find(history, EyesAt(1.0f), 200).sample.id == 41);
}

TEST_CASE("Only the latest poses are kept", "[lab]")
{
    PoseHistory history;
    constexpr int kCount = 3 * static_cast<int>(decltype(history.views)::kSize) + 5;
    for (int i = 1; i <= kCount; ++i)
    {
        Locate(history, i, EyesAt(static_cast<float>(i)), i);
    }
    const int oldest = kCount - static_cast<int>(decltype(history.views)::kSize) + 1;
    CHECK(Find(history, EyesAt(static_cast<float>(kCount)), kCount).sample.id == kCount);
    CHECK(Find(history, EyesAt(static_cast<float>(oldest)), oldest).sample.id == oldest);
    CHECK(Find(history, EyesAt(static_cast<float>(oldest - 1)), oldest - 1).match == lab::SampleMatch::Unmatched);
}

TEST_CASE("The hand belongs to the displayTime of the submitted frame", "[lab]")
{
    PoseHistory history;
    LocatedHand hand;
    CHECK_FALSE(FindHand(history, 100, hand));
    history.hands.Push({100, 1, PoseAt(1.0f)});
    history.hands.Push({100, 2, PoseAt(2.0f)}); // asked for again
    history.hands.Push({200, 3, PoseAt(3.0f)}); // the next frame
    REQUIRE(FindHand(history, 100, hand));
    CHECK(hand.sampleId == 2);
    CHECK(hand.pose.position.x == 2.0f);
    REQUIRE(FindHand(history, 200, hand));
    CHECK(hand.sampleId == 3);
    CHECK_FALSE(FindHand(history, 150, hand));
}

TEST_CASE("The pose tolerance covers an engine's conversion and keeps samples of the path apart", "[lab]")
{
    // What Unity does with a pose: to its left-handed axes, into a matrix under a tracking origin, and back.
    std::mt19937 random(1);
    std::uniform_real_distribution<float> metres(-3.0f, 3.0f);
    std::normal_distribution<float> number;
    float largest = 0.0f;
    for (int i = 0; i < 200'000; ++i)
    {
        const glm::quat q = glm::normalize(glm::quat(number(random), number(random), number(random), number(random)));
        const glm::vec3 p(metres(random), metres(random), metres(random));
        const glm::mat4 origin = glm::translate(glm::mat4(1.0f), glm::vec3(metres(random), metres(random), 0.5f));
        const glm::mat4 world = origin * glm::translate(glm::mat4(1.0f), glm::vec3(p.x, p.y, -p.z)) *
                                glm::mat4_cast(glm::quat(q.w, -q.x, -q.y, q.z));
        const glm::mat4 local = glm::inverse(origin) * world;
        const glm::quat r = glm::normalize(glm::quat_cast(local));
        const XrPosef before = {{q.x, q.y, q.z, q.w}, {p.x, p.y, p.z}};
        const XrPosef after = {{-r.x, -r.y, r.z, r.w}, {local[3].x, local[3].y, -local[3].z}};
        const float sign = q.w * r.w + q.x * -r.x + q.y * -r.y + q.z * r.z < 0 ? -1.0f : 1.0f;
        for (const float difference :
             {before.position.x - after.position.x, before.position.y - after.position.y,
              before.position.z - after.position.z, before.orientation.x - sign * after.orientation.x,
              before.orientation.y - sign * after.orientation.y, before.orientation.z - sign * after.orientation.z,
              before.orientation.w - sign * after.orientation.w})
        {
            largest = std::max(largest, std::fabs(difference));
        }
        REQUIRE(SamePose(before, after));
    }
    std::printf("largest conversion error %.3g, tolerance %.3g\n", largest, kPoseTolerance);
    CHECK(largest < 0.5f * kPoseTolerance);

    // Neighbouring samples of the injected path at 90 Hz, over one whole period after the fade-in.
    const auto headAt = [](int64_t time) {
        const lab::Pose pose = lab::standard_v1::Evaluate(time).head.pose;
        float position[3];
        float orientation[4];
        lab::ToFloats(pose, position, orientation);
        return XrPosef{{orientation[0], orientation[1], orientation[2], orientation[3]},
                       {position[0], position[1], position[2]}};
    };
    int equal = 0;
    constexpr int kSamples = 120 * 90;
    XrPosef previous = headAt(lab::standard_v1::kPeriodNs);
    for (int i = 1; i <= kSamples; ++i)
    {
        const XrPosef next = headAt(lab::standard_v1::kPeriodNs + i * 1'000'000'000LL / 90);
        equal += SamePose(previous, next) ? 1 : 0;
        previous = next;
    }
    std::printf("neighbours of the path within the tolerance: %d of %d\n", equal, kSamples);
    CHECK(equal < kSamples / 1000);
}

TEST_CASE("Predicted pose names the packet it started from", "[lab][tracking]")
{
    TrackingReceiver receiver;
    receiver.SetPredictionHorizonMs(25.0f);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    for (int64_t id : {0x0123456700000001LL, 0x0123456700a00001LL})
    {
        packet.timestampNs = id;
        const int64_t before = NowNs();
        receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
        const int64_t received = NowNs();
        oxr::protocol::TrackingPacket predicted = {};
        SampleInfo sample;
        REQUIRE(receiver.GetPredictedPose(predicted, &sample));
        CHECK(sample.id == id);
        CHECK(predicted.timestampNs == id);
        CHECK(sample.packetReceivedNs >= before);
        CHECK(sample.packetReceivedNs <= received);
        CHECK(sample.poseReadNs >= received);
        CHECK(sample.poseReadNs <= NowNs());
        // One packet cannot be extrapolated, so no horizon was used.
        CHECK(sample.horizonMs == (id == 0x0123456700000001LL ? 0.0f : 25.0f));
    }
}

TEST_CASE("Input manager keeps the samples behind its poses", "[lab][input]")
{
    LabFolder folder;
    Recorder::Get().Start("test-commit");
    REQUIRE(Recorder::Get().Recording());
    {
        TrackingReceiver receiver;
        InputManager input;
        input.SetTrackingReceiver(&receiver);
        CHECK(input.GetLabSamples(input.GetPoseVersion()).head.id == 0);

        oxr::protocol::TrackingPacket packet = {};
        packet.headPosition[0] = 0.25f;
        packet.headPosition[1] = 1.5f;
        packet.headOrientation[1] = 0.6f;
        packet.headOrientation[3] = 0.8f;
        packet.rightControllerRot[3] = 1.0f;
        packet.trackingFlags = oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
        const auto update = [&](int64_t id) {
            packet.timestampNs = id;
            receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
            input.Update(0.0f);
        };
        update(101);
        const uint32_t version = input.GetPoseVersion();
        CHECK(input.GetLabSamples(version).head.id == 101);
        CHECK(input.GetLabSamples(version).rightHandId == 101);

        // A controller that went away keeps its pose, and so the pose's sample.
        packet.trackingFlags = 0;
        update(102);
        CHECK(input.GetLabSamples(input.GetPoseVersion()).head.id == 102);
        CHECK(input.GetLabSamples(input.GetPoseVersion()).rightHandId == 101);
        // Poses read before the change must not get an id of after it.
        CHECK(input.GetLabSamples(version).head.id == 0);

        input.SetTrackingReceiver(nullptr);
        CHECK(input.GetLabSamples(input.GetPoseVersion()).head.id == 0);
        receiver.Reset();
        input.SetTrackingReceiver(&receiver);
        CHECK(input.GetLabSamples(input.GetPoseVersion()).rightHandId == 0);
        // A reconnect takes the origin again from its first pose.
        packet.headPosition[0] = -0.5f;
        update(103);
    }
    Recorder::Get().Stop();

    // At the first pose and again after the reconnect.
    const std::vector<lab::Event> events = folder.Events();
    REQUIRE(events.size() == 2);
    for (size_t i = 0; i < events.size(); ++i)
    {
        const lab::Event& event = events[i];
        CHECK(event.type == lab::EventType::LocalOrigin);
        CHECK(event.pose.position[0] == (i == 0 ? 0.25f : -0.5f));
        CHECK(event.pose.position[1] == 1.5f);
        CHECK(std::fabs(event.pose.orientation[1] - 0.6f) < 1e-5f);
        CHECK(std::fabs(event.pose.orientation[3] - 0.8f) < 1e-5f);
    }
}

TEST_CASE("Every reconnect is followed by the LOCAL origin in use", "[lab][input]")
{
    LabFolder folder;
    Recorder::Get().Start("test-commit");
    REQUIRE(Recorder::Get().Recording());
    const auto connected = [] { Recorder::Get().AddEvent(lab::EventType::Connected, NowNs()); }; // as the server does
    {
        TrackingReceiver receiver;
        InputManager input;
        connected(); // the first connection: no origin yet, the first pose sets it
        input.SetTrackingReceiver(&receiver);
        oxr::protocol::TrackingPacket packet = {};
        packet.headPosition[0] = 0.25f;
        packet.headOrientation[3] = 1.0f;
        packet.timestampNs = 101;
        receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
        input.Update(0.0f);

        // A reconnect while the app submits no frames: the session never sees the disconnect, the old origin stays.
        connected();

        // A disconnect that the session sees: the next streamed pose sets a new origin.
        input.SetTrackingReceiver(nullptr);
        receiver.Reset();
        connected();
        input.SetTrackingReceiver(&receiver);
        packet.headPosition[0] = -0.5f;
        packet.timestampNs = 102;
        receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
        input.Update(0.0f);
    }
    connected(); // the session has ended, and its origin with it
    Recorder::Get().Stop();

    const std::vector<lab::Event> events = folder.Events();
    std::vector<std::pair<lab::EventType, float>> seen;
    for (const lab::Event& event : events)
    {
        seen.emplace_back(event.type, event.pose.position[0]);
    }
    using T = lab::EventType;
    CHECK(seen == std::vector<std::pair<lab::EventType, float>>{
                      {T::Connected, 0.0f}, {T::LocalOrigin, 0.25f},
                      {T::Connected, 0.0f}, {T::LocalOrigin, 0.25f},
                      {T::Connected, 0.0f}, {T::LocalOrigin, -0.5f},
                      {T::Connected, 0.0f}});
}

TEST_CASE("Lab records are written in order with their late values", "[lab]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());

    lab::MacFrame frame = FrameNow(501);
    frame.horizon_ms = 33.0f;
    frame.match = lab::SampleMatch::Exact;
    const uint64_t first = recorder.BeginFrame(frame);
    const uint64_t second = recorder.BeginFrame(FrameNow(502));
    const uint64_t third = recorder.BeginFrame(FrameNow(503));
    REQUIRE((first != 0 && second != 0 && third != 0));

    recorder.Finish(second, lab::FrameOutcome::Replaced);
    recorder.Finish(second, lab::FrameOutcome::EncodeFailed); // the first outcome stays
    recorder.SetStamp(first, Stamp::EncodeStart, 1);
    recorder.SetStamp(first, Stamp::CopyDone, 2);
    recorder.SetStamp(first, Stamp::EncodeDone, 3);
    recorder.SetStamp(first, Stamp::FirstWrite, 4);
    recorder.SetStamp(first, Stamp::LastWrite, 5);
    recorder.SetEncoded(first, 1234, true);
    recorder.Finish(first, lab::FrameOutcome::Sent);
    recorder.AddEvent(lab::EventType::Connected, 77);
    recorder.Stop();
    // Too late, and no longer recording.
    recorder.SetStamp(third, Stamp::CopyDone, 9);
    CHECK(recorder.BeginFrame(frame) == 0);

    const std::vector<lab::MacFrame> frames = folder.Frames();
    REQUIRE(frames.size() == 3);
    for (uint32_t i = 0; i < 3; ++i)
    {
        CHECK(frames[i].seq == i);
        CHECK(frames[i].sample_id == 501 + i);
    }
    CHECK(frames[0].encode_start_ns == 1);
    CHECK(frames[0].copy_done_ns == 2);
    CHECK(frames[0].encode_done_ns == 3);
    CHECK(frames[0].first_write_ns == 4);
    CHECK(frames[0].last_write_ns == 5);
    CHECK(frames[0].bytes == 1234);
    CHECK(frames[0].keyframe == 1);
    CHECK(frames[0].horizon_ms == 33.0f);
    CHECK(frames[0].match == lab::SampleMatch::Exact);
    CHECK(frames[0].outcome == lab::FrameOutcome::Sent);
    CHECK(frames[1].outcome == lab::FrameOutcome::Replaced);
    CHECK(frames[2].outcome == lab::FrameOutcome::Unknown);
    CHECK(frames[2].copy_done_ns == 0);
    const std::vector<lab::Event> events = folder.Events();
    REQUIRE(events.size() == 1);
    CHECK(events[0].type == lab::EventType::Connected);
    CHECK(events[0].time_ns == 77);
}

TEST_CASE("Lab writer waits for a late value but not for ever", "[lab]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    const uint64_t open = recorder.BeginFrame(FrameNow(601));
    const uint64_t done = recorder.BeginFrame(FrameNow(602));
    recorder.Finish(done, lab::FrameOutcome::Sent);
    // The frame that is not finished holds the later one back, for at most about two rounds of the writer.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    size_t written = 0;
    while (written < 2 && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        written = folder.Frames().size();
        CHECK(written != 1);
    }
    CHECK(written == 2);
    recorder.Finish(open, lab::FrameOutcome::Sent); // after it was written
    recorder.Stop();
    CHECK(folder.Frames().size() == 2);
    CHECK(folder.Frames()[0].outcome == lab::FrameOutcome::Unknown);
}

TEST_CASE("A full lab buffer leaves gaps and never waits", "[lab]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    constexpr uint32_t kExtra = 10;
    const auto start = std::chrono::steady_clock::now();
    std::vector<uint64_t> tokens;
    for (uint32_t i = 0; i < Recorder::kFrames + kExtra; ++i)
    {
        tokens.push_back(recorder.BeginFrame(FrameNow(i + 1)));
        CHECK((tokens.back() != 0) == (i < Recorder::kFrames));
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    if (elapsed < std::chrono::milliseconds(500)) // otherwise the writer may have made room
    {
        for (uint32_t i = 0; i < Recorder::kEvents + 3; ++i)
        {
            recorder.AddEvent(lab::EventType::Connected, i);
        }
        for (uint64_t token : tokens)
        {
            recorder.Finish(token, lab::FrameOutcome::Sent);
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (folder.Frames().size() < Recorder::kFrames && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        const uint64_t later = recorder.BeginFrame(FrameNow(9999)); // there is room again
        REQUIRE(later != 0);
        // A value for the frame that had this place before must not reach the new one.
        const uint64_t before = later - Recorder::kFrames;
        REQUIRE(std::count(tokens.begin(), tokens.end(), before) == 1);
        recorder.SetStamp(before, Stamp::CopyDone, 5);
        recorder.SetEncoded(before, 5, true);
        recorder.Finish(before, lab::FrameOutcome::SendFailed);
        recorder.AddEvent(lab::EventType::LocalOrigin, 9999);
    }
    recorder.Stop();

    const std::vector<lab::MacFrame> frames = folder.Frames();
    REQUIRE(frames.size() == Recorder::kFrames + 1);
    CHECK(frames[Recorder::kFrames - 1].seq == Recorder::kFrames - 1);
    CHECK(frames.back().seq == Recorder::kFrames + kExtra);
    CHECK(frames.back().sample_id == 9999);
    CHECK(frames.back().copy_done_ns == 0);
    CHECK(frames.back().bytes == 0);
    CHECK(frames.back().outcome == lab::FrameOutcome::Unknown);
    const std::vector<lab::Event> events = folder.Events();
    REQUIRE(events.size() == Recorder::kEvents + 1);
    CHECK(events.back().seq == Recorder::kEvents + 3);
}

TEST_CASE("Lab records start only with a usable folder and never overwrite", "[lab]")
{
    Recorder& recorder = Recorder::Get();
    const auto starts = [&] {
        recorder.Start("test-commit");
        const bool recording = recorder.Recording();
        recorder.Stop();
        return recording;
    };
    unsetenv("OXRSYS_LAB_DIR");
    CHECK_FALSE(starts());
    CHECK(recorder.BeginFrame({}) == 0);
    setenv("OXRSYS_LAB_DIR", "", 1);
    CHECK_FALSE(starts());

    LabFolder folder("run-2");
    const std::string parent = folder.path.parent_path().string();
    const std::string longest(47, 'a');
    for (const std::string& bad : {parent + "/missing", std::string("relative"), parent + "/.hidden",
                                   parent + "/with space", parent + "/" + longest + "a"})
    {
        CAPTURE(bad);
        if (bad != parent + "/missing" && bad[0] == '/')
        {
            std::filesystem::create_directory(bad);
        }
        setenv("OXRSYS_LAB_DIR", bad.c_str(), 1);
        CHECK_FALSE(starts());
        CHECK((!std::filesystem::exists(bad) || std::filesystem::is_empty(bad)));
    }
    std::filesystem::create_directory(parent + "/" + longest);
    setenv("OXRSYS_LAB_DIR", (parent + "/" + longest).c_str(), 1);
    CHECK(starts());

    // Each of the two files alone is enough to refuse, and stays as it is.
    for (const char* name : {"mac-frames.labrec", "mac-events.labrec"})
    {
        CAPTURE(name);
        const std::filesystem::path used = parent + "/used-" + name[4];
        std::filesystem::create_directory(used);
        std::ofstream(used / name) << "old";
        setenv("OXRSYS_LAB_DIR", used.c_str(), 1);
        CHECK_FALSE(starts());
        std::ifstream kept(used / name);
        CHECK(std::string(std::istreambuf_iterator<char>(kept), {}) == "old");
        CHECK(std::distance(std::filesystem::directory_iterator(used), std::filesystem::directory_iterator()) == 1);
    }

    // A second session of the same process goes on in the same files.
    setenv("OXRSYS_LAB_DIR", folder.path.c_str(), 1);
    for (int64_t id : {701, 702})
    {
        recorder.Start("test-commit");
        REQUIRE(recorder.Recording());
        recorder.Finish(recorder.BeginFrame(FrameNow(id)), lab::FrameOutcome::Sent);
        recorder.Stop();
    }
    const std::vector<lab::MacFrame> frames = folder.Frames();
    REQUIRE(frames.size() == 2);
    CHECK(frames[1].seq == 1);
    CHECK(frames[1].sample_id == 702);
}

TEST_CASE("Frame queue records which frames were replaced", "[lab][streaming]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    StreamingFrameQueue queue;
    queue.Start();
    for (int64_t id : {801, 802, 803})
    {
        StreamingFrame frame;
        frame.labToken = recorder.BeginFrame(FrameNow(id));
        queue.PushLatest(std::move(frame));
    }
    queue.Clear();
    recorder.Stop();
    const std::vector<lab::MacFrame> frames = folder.Frames();
    REQUIRE(frames.size() == 3);
    CHECK(frames[0].outcome == lab::FrameOutcome::Replaced);
    CHECK(frames[1].outcome == lab::FrameOutcome::Replaced);
    CHECK(frames[2].outcome == lab::FrameOutcome::Unknown);
}

TEST_CASE("Lab records survive threads that add values while the writer works", "[lab]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    constexpr int64_t kCount = 2000; // in over 3 s, slower than the writer empties the buffer
    std::atomic<int64_t> made{0};
    std::vector<std::atomic<uint64_t>> tokens(kCount);
    std::vector<std::thread> threads;
    for (int t = 0; t < 3; ++t)
    {
        threads.emplace_back([&, t] {
            for (int64_t i = 0; i < kCount; ++i)
            {
                while (made.load(std::memory_order_acquire) <= i)
                {
                    std::this_thread::yield();
                }
                recorder.SetStamp(tokens[i], static_cast<Stamp>(t), i + 1);
                if (t == 2)
                {
                    recorder.SetEncoded(tokens[i], static_cast<uint32_t>(i + 1), false);
                    recorder.Finish(tokens[i], lab::FrameOutcome::Sent);
                }
            }
        });
    }
    for (int64_t i = 0; i < kCount; ++i)
    {
        tokens[i] = recorder.BeginFrame(FrameNow(i + 1));
        made.store(i + 1, std::memory_order_release);
        std::this_thread::sleep_for(std::chrono::microseconds(1500));
    }
    for (std::thread& thread : threads)
    {
        thread.join();
    }
    recorder.Stop();

    const std::vector<lab::MacFrame> frames = folder.Frames();
    CHECK(frames.size() == static_cast<size_t>(kCount));
    for (const lab::MacFrame& frame : frames)
    {
        // Every value belongs to its own frame. One that came after its record was written is missing.
        REQUIRE(frame.sample_id == frame.seq + 1);
        REQUIRE(frame.outcome == lab::FrameOutcome::Sent);
        REQUIRE(frame.bytes == frame.sample_id);
        REQUIRE(frame.encode_done_ns == frame.sample_id);
        REQUIRE((frame.encode_start_ns == 0 || frame.encode_start_ns == frame.sample_id));
        REQUIRE((frame.copy_done_ns == 0 || frame.copy_done_ns == frame.sample_id));
    }
}

TEST_CASE("Input manager forgets the samples when recording ends with a write error", "[lab]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    TrackingReceiver receiver;
    InputManager input;
    input.SetTrackingReceiver(&receiver);
    const auto update = [&](int64_t id) {
        oxr::protocol::TrackingPacket packet = {};
        packet.timestampNs = id;
        packet.headPosition[0] = static_cast<float>(id);
        packet.headOrientation[3] = 1.0f;
        packet.rightControllerRot[3] = 1.0f;
        packet.trackingFlags = oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
        receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
        input.Update(0.0f);
        return input.GetLabSamples(input.GetPoseVersion());
    };
    CHECK(update(101).head.id == 101);

    const std::string path = std::filesystem::canonical(folder.path / "mac-frames.labrec").string();
    int recordFile = -1;
    for (int fd = 0; fd < getdtablesize() && recordFile < 0; ++fd)
    {
        char name[MAXPATHLEN] = {};
        recordFile = fcntl(fd, F_GETPATH, name) == 0 && path == name ? fd : -1;
    }
    REQUIRE(recordFile >= 0);
    const int readOnly = open("/dev/null", O_RDONLY);
    REQUIRE(dup2(readOnly, recordFile) == recordFile);
    close(readOnly);
    recorder.Finish(recorder.BeginFrame(FrameNow(1)), lab::FrameOutcome::Sent);
    for (int i = 0; i < 100 && recorder.Recording(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    REQUIRE_FALSE(recorder.Recording());

    const InputManager::LabSamples samples = update(102);
    CHECK(input.GetHeadPose().position.x > 101.5f);
    CHECK(samples.head.id == 0);
    CHECK(samples.rightHandId == 0);
    recorder.Stop();
}

// Not part of a normal run: ask for it by its tag, on a quiet machine.
TEST_CASE("Cost of one million lab records", "[.lab-cost]")
{
    LabFolder folder;
    Recorder& recorder = Recorder::Get();
    recorder.Start("test-commit");
    REQUIRE(recorder.Recording());
    auto history = std::make_unique<PoseHistory>();
    constexpr int kRecords = 1'000'000;
    constexpr int kBatch = 512; // then the writer empties the buffer, untimed
    std::vector<int64_t> costs;
    costs.reserve(kRecords);
    int64_t matched = 0;
    // Stand-ins for what Session and Space add, which this program does not contain: the lookup of the layer's space
    // in the handle table, the space conversion and the name of the hand's component.
    std::mutex handleMutex;
    std::unordered_map<uint64_t, void*> handles;
    for (uint64_t handle = 1; handle <= 64; ++handle)
    {
        handles[handle] = &handles;
    }
    const std::string bindingPath = "/user/hand/right/input/grip/pose";
    const XrPosef origin = PoseAt(0.5f, 0.3f);
    for (int i = 0; i < kRecords; ++i)
    {
        if (i % kBatch == 0)
        {
            recorder.Stop();
            recorder.Start("test-commit");
        }
        const Eyes eyes = EyesAt(static_cast<float>(i % 1000));
        const int64_t start = NowNs();
        // All that one frame adds: two xrLocateViews, the hand, the search, the record, its stamps and its end.
        Locate(*history, i + 1, eyes, i + 1);
        Locate(*history, i + 1, eyes, i + 1);
        if (bindingPath.substr(bindingPath.find("/input/") + 7) == "grip/pose")
        {
            history->hands.Push({i + 1, i + 1, eyes.poses[0]});
        }
        lab::MacFrame frame;
        {
            std::lock_guard<std::mutex> lock(handleMutex);
            const auto space = handles.find(kSpace);
            frame.reserved = space != handles.end() && space->second == nullptr ? 1 : 0;
        }
        const XrPosef head = HeadCentre(eyes.poses);
        const glm::quat turn(origin.orientation.w, origin.orientation.x, origin.orientation.y, origin.orientation.z);
        const glm::quat rotation = turn * glm::quat(head.orientation.w, head.orientation.x, head.orientation.y,
                                                    head.orientation.z);
        const glm::vec3 place = glm::vec3(origin.position.x, origin.position.y, origin.position.z) +
                                turn * glm::vec3(head.position.x, head.position.y, head.position.z);
        frame.drawn_head = {{place.x, place.y, place.z}, {rotation.x, rotation.y, rotation.z, rotation.w}};
        const DrawnSample drawn = Find(*history, eyes, i + 1);
        LocatedHand hand;
        FindHand(*history, i + 1, hand);
        frame.sample_id = drawn.sample.id;
        frame.hand_sample_id = hand.sampleId;
        frame.hand = ToRecord(hand.pose);
        frame.submitted_ns = start;
        const uint64_t token = recorder.BeginFrame(frame);
        for (int stamp = 0; stamp < static_cast<int>(Stamp::Count); ++stamp)
        {
            recorder.SetStamp(token, static_cast<Stamp>(stamp), NowNs());
        }
        recorder.SetEncoded(token, 1, false);
        recorder.Finish(token, lab::FrameOutcome::Sent);
        costs.push_back(NowNs() - start);
        matched += drawn.sample.id == i + 1;
    }
    recorder.Stop();
    CHECK(matched == kRecords);
    CHECK(std::filesystem::file_size(folder.path / "mac-frames.labrec") ==
          sizeof(lab::FileHeader) + static_cast<uintmax_t>(kRecords) * sizeof(lab::MacFrame));
    double sum = 0;
    for (int64_t cost : costs)
    {
        sum += static_cast<double>(cost);
    }
    std::sort(costs.begin(), costs.end());
    const auto at = [&](double share) { return costs[static_cast<size_t>(share * (kRecords - 1))]; };
    std::printf("cost per frame of %d, ns: mean %.0f median %lld p99 %lld p99.99 %lld largest %lld\n", kRecords,
                sum / kRecords, static_cast<long long>(at(0.5)), static_cast<long long>(at(0.99)),
                static_cast<long long>(at(0.9999)), static_cast<long long>(costs.back()));
    CHECK(sum / kRecords < 100'000);
    CHECK(at(0.9999) < 100'000);
}
