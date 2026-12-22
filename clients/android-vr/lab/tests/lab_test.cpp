// SPDX-License-Identifier: MPL-2.0
// Tests of the lab code that needs no headset and no other file of the Quest client.

#include "DecoderHealth.h"
#include "LabMotion.h"
#include "LabOrder.h"
#include "LabPerf.h"
#include "LabRecorder.h"
#include "LabRun.h"
#include "LabSurface.h"
#include "LabYuvFit.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace lab;

static int failures = 0;
#define CHECK(...) \
    ((__VA_ARGS__) ? (void)0 : (void)(++failures, std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #__VA_ARGS__)))

extern "C" int __android_log_print(int, const char*, const char*, ...) { return 0; }

static std::string folder;

static bool Exists(const std::string& path) { return access(path.c_str(), F_OK) == 0; }

// --- Order file -----------------------------------------------------------------------------------------------------

static const std::string kHash(64, 'a');
static const BuiltInPath kBuiltIn = {"test-path", kHash.c_str()};
constexpr int64_t kNow = 1800000000;

static std::string Good()
{
    return "format=1\nrun_id=20261216T120000Z-a.b_c\npath=test-path\npath_sha256=" + kHash +
           "\ncreated_s=1799999990\nwarmup_s=120\nend_s=1800000300\n";
}

static std::string Replace(std::string text, const std::string& from, const std::string& to)
{
    const size_t at = text.find(from);
    CHECK(at != std::string::npos);
    return text.replace(at, from.size(), to);
}

static OrderResult Take(const std::string& text, const BuiltInPath& builtIn = kBuiltIn, Order* order = nullptr)
{
    const std::string file = folder + "/lab-order.txt";
    std::ofstream(file, std::ios::binary) << text;
    Order unused;
    std::string reason;
    const OrderResult result = TakeOrder(file.c_str(), kNow, builtIn, order ? order : &unused, &reason);
    CHECK(!Exists(file));
    CHECK((result == OrderResult::Refused) == !reason.empty());
    return result;
}

static void TestOrder()
{
    Order order;
    CHECK(Take(Good(), kBuiltIn, &order) == OrderResult::Accepted);
    CHECK(order.runId == "20261216T120000Z-a.b_c" && order.path == "test-path" && order.pathSha256 == kHash);
    CHECK(order.createdS == 1799999990 && order.warmupS == 120 && order.endS == 1800000300);

    const std::string none = Replace(Replace(Good(), "path=test-path", "path=none"), kHash, "none");
    CHECK(Take(none) == OrderResult::Accepted);
    CHECK(Take(none, {}) == OrderResult::Accepted);
    CHECK(Take(Good(), {}) == OrderResult::Refused); // a build without path code

    const auto refused = [](const std::string& from, const std::string& to) {
        const bool ok = Take(Replace(Good(), from, to)) == OrderResult::Refused;
        if (!ok)
        {
            std::printf("accepted: %s -> %s\n", from.c_str(), to.c_str());
        }
        CHECK(ok);
    };
    refused("format=1", "format=2");
    refused("format=1\n", "");
    refused("format=1\n", "format=1\nformat=1\n");
    refused("format=1\n", "format=1\r\n");
    refused("format=1", " format=1");
    refused("run_id=2", "run_id=.");
    refused("run_id=20261216", "run_id=../16");
    refused("run_id=20261216T120000Z-a.b_c", "run_id=");
    refused("run_id=20261216T120000Z-a.b_c", "run_id=" + std::string(48, 'x'));
    refused("path=test-path", "path=other");
    refused("path=test-path", "path=none");
    refused(kHash, "none");
    refused(kHash, std::string(63, 'a') + "b");
    refused("created_s=1799999990", "created_s=1800000001"); // the future
    refused("created_s=1799999990", "created_s=1799999879"); // 121 s old
    refused("created_s=1799999990", "created_s=-5");
    refused("warmup_s=120", "warmup_s=601");
    refused("warmup_s=120", "warmup_s=1e2");
    refused("warmup_s=120", "warmup_s=0120");
    refused("warmup_s=120", "warmup_s=");
    refused("end_s=1800000300", "end_s=1800000000"); // now
    refused("end_s=1800000300", "end_s=1799999995");
    refused("end_s=1800000300", "end_s=1800001491"); // 1501 s long
    refused("end_s=1800000300", "end_s=99999999999999999999");
    refused("end_s=1800000300\n", "end_s=1800000300");
    refused("end_s=1800000300\n", "end_s=1800000300\n\n");
    CHECK(Take("") == OrderResult::Refused);
    CHECK(Take(std::string(2000, 'x')) == OrderResult::Refused);
    CHECK(Take(Replace(Good(), "created_s=1799999990", "created_s=1799999880")) == OrderResult::Accepted);
    CHECK(Take(Replace(Good(), "end_s=1800000300", "end_s=1800001490")) == OrderResult::Accepted);

    // The optional eighth line puts a fault into the decoder. Without it there is none.
    CHECK(order.decoderFault == DecoderFault::None);
    Order faulty;
    CHECK(Take(Good() + "decoder_fault=refuse_first_input\n", kBuiltIn, &faulty) == OrderResult::Accepted);
    CHECK(faulty.decoderFault == DecoderFault::RefuseFirstInput);
    faulty = {};
    CHECK(Take(Good() + "decoder_fault=first_keyframe_without_parameters\n", kBuiltIn, &faulty) ==
          OrderResult::Accepted);
    CHECK(faulty.decoderFault == DecoderFault::FirstKeyframeWithoutParameters);
    CHECK(Take(Good() + "decoder_fault=other\n") == OrderResult::Refused);
    CHECK(Take(Good() + "decoder_fault=\n") == OrderResult::Refused);
    CHECK(Take(Good() + "decoder_fault=refuse_first_input") == OrderResult::Refused);
    CHECK(Take(Good() + "decoder_fault=refuse_first_input\nx=1\n") == OrderResult::Refused);
    CHECK(Take(Good() + "decoder_fault=refuse_first_input\ndecoder_fault=refuse_first_input\n") ==
          OrderResult::Refused);
    CHECK(Take(Replace(Good(), "end_s=1800000300\n", "decoder_fault=refuse_first_input\nend_s=1800000300\n")) ==
          OrderResult::Refused);

    std::string reason;
    CHECK(TakeOrder((folder + "/no-such-file").c_str(), kNow, kBuiltIn, &order, &reason) == OrderResult::None);

    // An order that cannot be deleted must not count, although it is a good one.
    const std::string locked = folder + "/locked";
    mkdir(locked.c_str(), 0700);
    std::ofstream(locked + "/lab-order.txt", std::ios::binary) << Good();
    chmod(locked.c_str(), 0500);
    CHECK(TakeOrder((locked + "/lab-order.txt").c_str(), kNow, kBuiltIn, &order, &reason) == OrderResult::Refused);
    CHECK(reason == "cannot be deleted");
    CHECK(Exists(locked + "/lab-order.txt"));
    chmod(locked.c_str(), 0700);

    // A link is deleted and never followed.
    std::ofstream(folder + "/target", std::ios::binary) << Good();
    CHECK(symlink((folder + "/target").c_str(), (folder + "/link").c_str()) == 0);
    CHECK(TakeOrder((folder + "/link").c_str(), kNow, kBuiltIn, &order, &reason) == OrderResult::Refused);
    CHECK(Exists(folder + "/target"));
}

// --- Decoder health -------------------------------------------------------------------------------------------------

static void TestDecoderHealth()
{
    using namespace oxr::decoder_health;
    constexpr int64_t ms = 1000000;
    const int64_t now = 100000 * ms;
    // Drawing without a break since long ago, and at this moment.
    Drawing drawing;
    NoteDrawn(&drawing, now - 60000 * ms);
    for (int64_t t = now - 60000 * ms; t <= now; t += 11 * ms)
    {
        NoteDrawn(&drawing, t);
    }
    NoteDrawn(&drawing, now);
    CHECK(drawing.sinceNs == now - 60000 * ms && drawing.lastNs == now);
    CHECK(Evaluate({}, now, 0, drawing) == Rebuild::No);

    State failed;
    failed.failed = true;
    CHECK(Evaluate(failed, now, 0, {}) == Rebuild::Failed);
    CHECK(Evaluate(failed, now, now - 999 * ms, drawing) == Rebuild::No); // at most one new decoder a second
    CHECK(Evaluate(failed, now, now - 1000 * ms, drawing) == Rebuild::Failed);

    State keyframe;
    keyframe.keyframeWithoutOutputNs = now - 499 * ms;
    CHECK(Evaluate(keyframe, now, 0, drawing) == Rebuild::No);
    keyframe.keyframeWithoutOutputNs = now - 500 * ms;
    CHECK(Evaluate(keyframe, now, 0, drawing) == Rebuild::NoPictureAfterKeyframe);
    // Only while the app draws: else the full image reader stops the decoder, and that is no fault of the decoder.
    Drawing stopped = drawing;
    stopped.lastNs = now - 200 * ms;
    CHECK(Evaluate(keyframe, now, 0, stopped) == Rebuild::NoPictureAfterKeyframe);
    stopped.lastNs = now - 201 * ms;
    CHECK(Evaluate(keyframe, now, 0, stopped) == Rebuild::No);
    CHECK(Evaluate(keyframe, now, 0, {}) == Rebuild::No);

    // Refusals count from the first to the latest, without a buffer taken in between: one refusal long ago is no reason.
    State refused;
    refused.inputRefusedFirstNs = now - 5000 * ms;
    refused.inputRefusedLastNs = now - 5000 * ms;
    CHECK(Evaluate(refused, now, 0, drawing) == Rebuild::No);
    refused.inputRefusedLastNs = refused.inputRefusedFirstNs + 999 * ms;
    CHECK(Evaluate(refused, now, 0, drawing) == Rebuild::No);
    refused.inputRefusedLastNs = refused.inputRefusedFirstNs + 1000 * ms;
    CHECK(Evaluate(refused, now, 0, drawing) == Rebuild::InputRefused);

    // A break in drawing (the app paused for 2 s, shouldRender false): the reader filled up, the decoder stopped, and
    // its keyframe and its refusals from then do not count. Only time since drawing began again does.
    Drawing resumed;
    NoteDrawn(&resumed, now - 3000 * ms);
    NoteDrawn(&resumed, now - 2000 * ms); // a break of 1 s: a new period
    CHECK(resumed.sinceNs == now - 2000 * ms);
    NoteDrawn(&resumed, now - 1800 * ms); // 200 ms: the same period
    CHECK(resumed.sinceNs == now - 2000 * ms);
    NoteDrawn(&resumed, now - 11 * ms);   // drawing again after 1.8 s
    CHECK(resumed.sinceNs == now - 11 * ms && resumed.lastNs == now - 11 * ms);
    State paused;
    paused.inputRefusedFirstNs = now - 1900 * ms;
    paused.inputRefusedLastNs = now - 5 * ms;
    paused.keyframeWithoutOutputNs = now - 1700 * ms;
    CHECK(Evaluate(paused, now, 0, resumed) == Rebuild::No);
    // A decoder that still refuses everything and gives nothing is replaced: no picture 500 ms into the new period...
    CHECK(Evaluate(paused, now - 11 * ms + 499 * ms, 0, {resumed.sinceNs, now + 480 * ms}) == Rebuild::No);
    CHECK(Evaluate(paused, now - 11 * ms + 500 * ms, 0, {resumed.sinceNs, now + 480 * ms}) ==
          Rebuild::NoPictureAfterKeyframe);
    // ... and input refused for 1 s of it.
    paused.keyframeWithoutOutputNs = 0;
    paused.inputRefusedLastNs = now - 11 * ms + 999 * ms;
    CHECK(Evaluate(paused, now + 990 * ms, 0, {resumed.sinceNs, now + 985 * ms}) == Rebuild::No);
    paused.inputRefusedLastNs = now - 11 * ms + 1000 * ms;
    CHECK(Evaluate(paused, now + 990 * ms, 0, {resumed.sinceNs, now + 985 * ms}) == Rebuild::InputRefused);

    CHECK(std::string(Text(Rebuild::Failed)) == "it reported an error");
}

// --- Records --------------------------------------------------------------------------------------------------------

static void TestPieces()
{
    const auto piece = [](int type, bool h264) {
        const uint8_t data[] = {0, 0, 0, 1, static_cast<uint8_t>(h264 ? type | 0x60 : type << 1), 1};
        return ClassifyPiece(data, sizeof(data), h264);
    };
    CHECK(piece(32, false) == kPieceParameters && piece(33, false) == kPieceParameters && piece(34, false) == kPieceParameters);
    CHECK(piece(19, false) == kPieceKeyPicture && piece(20, false) == kPieceKeyPicture);
    CHECK(piece(1, false) == kPiecePicture && piece(0, false) == kPiecePicture && piece(21, false) == kPiecePicture);
    CHECK(piece(35, false) == kPieceOther && piece(39, false) == kPieceOther);
    CHECK(piece(7, true) == kPieceParameters && piece(8, true) == kPieceParameters);
    CHECK(piece(5, true) == kPieceKeyPicture && piece(1, true) == kPiecePicture && piece(6, true) == kPieceOther);
    const uint8_t shortStart[] = {0, 0, 1, 19 << 1};
    CHECK(ClassifyPiece(shortStart, 4, false) == kPieceKeyPicture);
    CHECK(ClassifyPiece(shortStart, 3, false) == kPieceOther);
    CHECK(ClassifyPiece(nullptr, 0, false) == kPieceOther);
}

static void TestRing()
{
    RecordRing<Event, 4> ring;
    Event event;
    CHECK(!ring.Pop(&event));
    for (int i = 0; i < 6; ++i)
    {
        ring.Push({i, 0, {}, EventType::Exit, 0, 0});
    }
    for (int i = 0; i < 4; ++i)
    {
        CHECK(ring.Pop(&event) && event.time_ns == i && event.seq == static_cast<uint32_t>(i));
    }
    CHECK(!ring.Pop(&event));
    ring.Push({6, 0, {}, EventType::Exit, 0, 0});
    CHECK(ring.Pop(&event) && event.time_ns == 6 && event.seq == 6); // 4 and 5 were lost, and one can see it
}

static void TestFrames()
{
    constexpr int64_t s = 1000000000;
    static FrameRing ring;
    QuestFrame frame;
    ring.RenderPose(100, 7);
    ring.RenderPose(101, 8); // a pose for another picture does not count
    ring.Piece(100, 1, 10, kPieceParameters);
    ring.PieceFailed(SubmitFailure::NoInputBuffer);
    ring.PieceFailed(SubmitFailure::QueueRefused); // only the first failure counts
    ring.Piece(100, 1, 20, kPieceKeyPicture);
    ring.PieceSubmitted(21);
    ring.Piece(100, 1, 30, kPieceOther);
    ring.PieceSubmitted(31); // not a picture
    ring.DecoderOutput(100, 40);
    ring.DecoderOutput(100, 50);
    ring.DecoderOutput(999, 60); // unknown picture
    CHECK(!ring.Pop(5 * s, false, &frame)); // more pieces may follow
    ring.Piece(102, 2, 70, kPiecePicture);
    ring.PieceFailed(SubmitFailure::BufferTooSmall);
    CHECK(ring.Pop(5 * s, false, &frame));
    CHECK(frame.presentation_time_us == 100 && frame.sample_id == 7 && frame.first_receive_ns == 10);
    CHECK(frame.last_receive_ns == 30 && frame.last_submit_ns == 21 && frame.decoder_output_ns == 40);
    CHECK(frame.frame_index == 1 && frame.seq == 0);
    CHECK(frame.pieces == (kPieceParameters | kPieceKeyPicture | kPieceOther));
    CHECK(frame.fail_parameters == SubmitFailure::NoInputBuffer && frame.fail_picture == SubmitFailure::None);

    ring.Piece(103, 3, 80, kPiecePicture);
    CHECK(!ring.Pop(70 + s - 1, false, &frame)); // the decoder may still give 102
    CHECK(ring.Pop(70 + s, false, &frame));
    CHECK(frame.presentation_time_us == 102 && frame.sample_id == 0 && frame.decoder_output_ns == 0);
    CHECK(frame.last_submit_ns == 0 && frame.fail_picture == SubmitFailure::BufferTooSmall && frame.seq == 1);
    CHECK(!ring.Pop(70 + s, false, &frame));
    CHECK(ring.Pop(80, true, &frame) && frame.presentation_time_us == 103);

    // A full ring drops whole pictures, and the numbers show it.
    for (uint32_t i = 0; i < FrameRing::kCapacity + 3; ++i)
    {
        ring.Piece(1000 + i, i, 1, kPieceParameters);
        ring.Piece(1000 + i, i, 1, kPiecePicture);
    }
    uint32_t stored = 0, last = 0;
    while (ring.Pop(0, true, &frame))
    {
        ++stored;
        last = frame.seq;
    }
    CHECK(stored == FrameRing::kCapacity && last == 2 + FrameRing::kCapacity);
    ring.Piece(5000, 0, 1, kPiecePicture);
    CHECK(ring.Pop(0, true, &frame) && frame.seq == last + 4);
}

// All threads at once, for the thread sanitizer.
static void TestRecorder()
{
    // The recorder compares receive times with the real clock, so the test's times start now.
    const int64_t base = std::chrono::nanoseconds(std::chrono::steady_clock::now().time_since_epoch()).count();
    std::string reason;
    const std::string run = folder + "/lab/run";
    {
        static Recorder recorder;
        recorder.Sample({});
        CHECK(recorder.Create(run, &reason));
        recorder.Start({});
        std::atomic<int64_t> received{0};
        std::atomic<int64_t> output{0};
        std::atomic<bool> done{false};
        std::thread receive([&] {
            for (int64_t i = 1; i <= 3000; ++i)
            {
                while (i - output > 100) // the recorder looks for an output among the newest 128 pictures
                {
                    std::this_thread::yield();
                }
                recorder.RenderPose(i, i * 10);
                recorder.Piece(i, static_cast<uint32_t>(i), base + i, kPieceKeyPicture);
                recorder.PieceSubmitted(base + i);
                received = i;
                recorder.Piece(i, static_cast<uint32_t>(i), base + i, kPiecePicture);
                usleep(20);
            }
            done = true;
        });
        std::thread decode([&] {
            for (int64_t i = 1; i <= 3000; ++i)
            {
                while (received < i)
                {
                    std::this_thread::yield();
                }
                recorder.DecoderOutput(i, base + i + 1);
                output = i;
            }
        });
        while (!done)
        {
            recorder.Sample({});
            recorder.Interval({});
            usleep(50);
        }
        receive.join();
        decode.join();
        recorder.Event(EventType::Exit, 1, 2);
        recorder.Finish();
        recorder.Sample({});
    }
    struct stat info = {};
    CHECK(stat((run + "/quest-frames.labrec").c_str(), &info) == 0 &&
          info.st_size == static_cast<off_t>(sizeof(QuestFileHeader) + 3000 * sizeof(QuestFrame)));
    std::ifstream file(run + "/quest-frames.labrec", std::ios::binary);
    file.seekg(sizeof(QuestFileHeader));
    QuestFrame frame;
    for (int64_t i = 1; i <= 3000 && file.read(reinterpret_cast<char*>(&frame), sizeof(frame)); ++i)
    {
        if (frame.seq != i - 1 || frame.sample_id != i * 10 || frame.decoder_output_ns != base + i + 1)
        {
            std::printf("picture %lld: seq %u id %lld output %lld\n", static_cast<long long>(i), frame.seq,
                        static_cast<long long>(frame.sample_id), static_cast<long long>(frame.decoder_output_ns));
            CHECK(!"frames in order, with id and decoder output");
            break;
        }
    }
    CHECK(stat((run + "/quest-events.labrec").c_str(), &info) == 0 &&
          info.st_size == static_cast<off_t>(sizeof(QuestFileHeader) + sizeof(Event)));

    // Never over an older run, and nothing is left of the try.
    const std::string half = folder + "/lab/half";
    mkdir(half.c_str(), 0700);
    std::ofstream(half + "/quest-intervals.labrec") << "older";
    static Recorder second;
    CHECK(!second.Create(half, &reason) && !Exists(half + "/quest-samples.labrec"));
    CHECK(stat((half + "/quest-intervals.labrec").c_str(), &info) == 0 && info.st_size == 5);
}

// --- Start of path and measuring ------------------------------------------------------------------------------------

constexpr int64_t kFrame = 11111111;

static Pose At(double x, double yawDegrees)
{
    const double half = yawDegrees * M_PI / 360;
    return {{x, 1, 0}, {0, std::sin(half), 0, std::cos(half)}};
}

static void TestMoved()
{
    CHECK(!HasMoved(At(0, 0), At(0.0499, 0)) && HasMoved(At(0, 0), At(0.0501, 0)));
    CHECK(!HasMoved(At(0, 0), At(0, 9.9)) && HasMoved(At(0, 0), At(0, 10.1)) && HasMoved(At(0, 0), At(0, -10.1)));
    CHECK(!HasMoved(At(0, 0), At(0, 360)));
    CHECK(HasMoved(At(0, 0), At(std::nan(""), 0)));
}

// A headset on its stand with a little noise, as the fake headset has it, plus what `change` adds in refresh n.
template <typename Change>
static std::vector<int> Corrections(int count, Change change, int gapAt = 0, Pose* lastFrom = nullptr,
                                    Pose* lastTo = nullptr)
{
    JumpDetector jumps;
    std::vector<int> found;
    int64_t displayNs = 0;
    for (int n = 1; n <= count; ++n)
    {
        displayNs += n == gapAt ? 3 * kFrame : kFrame;
        double x = 0.0005 * std::sin(n * 0.014), yaw = 0.2 * std::sin(n * 0.011);
        change(n, &x, &yaw);
        Pose from, to;
        if (jumps.OnTracked(displayNs, At(x, yaw), &from, &to))
        {
            found.push_back(n);
            if (lastFrom != nullptr) *lastFrom = from, *lastTo = to;
        }
    }
    return found;
}

static void TestJumpDetector()
{
    // 19 Dec, 120 Hz: 3.55 and 4.14 cm in two refreshes, 0.07 and 0.08 degrees. Known in the second still refresh.
    const auto incident = [](int n, double* x, double* yaw) {
        *x += n >= 100 ? 0.0355 + (n >= 101 ? 0.0414 : 0) : 0;
        *yaw += n >= 100 ? 0.065 + (n >= 101 ? 0.081 : 0) : 0;
    };
    Pose from, to;
    CHECK(Corrections(200, incident, 0, &from, &to) == std::vector<int>{103});
    CHECK(std::fabs(to.p.x - from.p.x - 0.0769) < 0.001);
    const auto step = [](int at, double metres, double degrees, int frames) {
        return [=](int n, double* x, double* yaw) {
            const double part = std::min(1.0, std::max(0.0, double(n - at + 1) / frames));
            *x += part * metres;
            *yaw += part * degrees;
        };
    };
    CHECK(Corrections(200, step(100, 0.06, 0, 1)) == std::vector<int>{102});       // one refresh
    CHECK(Corrections(200, step(100, 0.0201, 1.9, 1)) == std::vector<int>{102});   // just enough
    CHECK(Corrections(200, step(100, 0.077, 0, 3)).empty());                      // three refreshes
    CHECK(Corrections(200, step(100, 0.077, 2.1, 2)).empty());                    // turned
    CHECK(Corrections(200, step(100, 0.039, 0, 2)).empty());                      // 2 cm per refresh is not more
    CHECK(Corrections(200, step(100, 0.077, 0, 2), 101).empty());                 // a gap within it
    CHECK(Corrections(200, step(100, 0.077, 0, 2), 103).empty());                 // or just after it
    CHECK(Corrections(200, step(2, 0.06, 0, 1)).empty());                         // nothing still before
    CHECK(Corrections(600, [](int n, double* x, double*) { *x += n >= 100 ? 0.06 : 0; *x += n >= 300 ? 0.06 : 0; }) ==
          (std::vector<int>{102, 302}));
    // Moving before or after it, or not a number: a person, or nothing known.
    CHECK(Corrections(200, [](int n, double* x, double*) { *x += n >= 100 ? 0.06 + 0.004 * (n - 100) : 0; }).empty());
    CHECK(Corrections(200, [](int n, double* x, double*) {
              *x += n >= 90 ? 0.004 * std::min(n - 90, 10) : 0;
              *x += n >= 100 ? 0.06 : 0;
          }).empty());
    CHECK(Corrections(200, [](int n, double* x, double*) { *x = n >= 100 && n < 103 ? std::nan("") : *x; }).empty());
    // Picked up: 10 cm and 30 degrees within 300 ms, then held. Never a correction, at any speed of the lift.
    for (const int frames : {3, 9, 27, 54})
    {
        CHECK(Corrections(400, [=](int n, double* x, double* yaw) {
                  double part = std::min(1.0, std::max(0.0, double(n - 100) / frames));
                  part = part * part * (3 - 2 * part);
                  *x += part * 0.10 + part * 0.005 * std::sin(n * 0.066);
                  *yaw += part * 30;
              }).empty());
    }
}

static void TestStartClock()
{
    const auto run = [](int64_t warmupS, int64_t pictureAt, int64_t lostAt, int64_t movedAt, bool still = true,
                        uint32_t lostFlags = 7) {
        StartClock clock;
        clock.SetWarmup(warmupS);
        clock.SetMustLieStill(still);
        for (int64_t n = 1; n < 70000; ++n)
        {
            clock.OnRefresh(n * kFrame, n != lostAt ? 15 : lostFlags, At(movedAt != 0 && n >= movedAt ? 0.06 : 0, 0));
            if (n >= pictureAt)
            {
                clock.OnPictureShown();
            }
        }
        return std::pair<int64_t, int64_t>{clock.PathStartNs() / kFrame, clock.MeasureStartNs() / kFrame};
    };
    const auto steps = [](int64_t seconds) { return (seconds * 1000000000 + kFrame - 1) / kFrame; };
    CHECK(run(0, 1, 0, 0) == std::pair(1 + steps(10), 1 + steps(10) + steps(120)));
    CHECK(run(120, 1, 0, 0) == std::pair(1 + steps(10), 1 + steps(10) + steps(120)));
    CHECK(run(121, 1, 0, 0) == std::pair(1 + steps(10), 1 + steps(10) + steps(240)));
    CHECK(run(0, 3000, 0, 0) == std::pair<int64_t, int64_t>(3001, 3001 + steps(120))); // the picture comes last
    CHECK(run(0, 1, 500, 0) == std::pair(501 + steps(10), 501 + steps(10) + steps(120)));
    CHECK(run(0, 1, 0, 500) == std::pair(500 + steps(10), 500 + steps(10) + steps(120)));
    CHECK(run(0, 1, 0, 500, false) == std::pair(1 + steps(10), 1 + steps(10) + steps(120))); // worn
    CHECK(run(0, 1, 500, 0, false, 3) == std::pair(1 + steps(10), 1 + steps(10) + steps(120))); // valid is enough
    for (const uint32_t flags : {0, 1, 2, 13, 14}) CHECK(run(0, 1, 500, 0, false, flags) == std::pair(501 + steps(10), 501 + steps(10) + steps(120)));
    CHECK(run(0, 100000, 0, 0) == std::pair<int64_t, int64_t>(0, 0));
}

// Lab word allow3dof: orientation valid and tracked is enough, and the position counts only while it is tracked.
static void TestAllow3dof()
{
    CHECK(!HasMoved(At(0, 0), At(0.5, 9.9), false) && HasMoved(At(0, 0), At(0, 10.1), false));
    CHECK(HasMoved(At(0, 0), At(0.06, 0), true) && HasMoved(At(0, 0), At(std::nan(""), std::nan("")), false));
    const auto start = [](bool allow3dof, uint32_t flags, double wander, double turnAt) {
        StartClock clock;
        clock.SetMustLieStill(true);
        clock.SetAllow3dof(allow3dof);
        for (int64_t n = 1; n < 3000; ++n)
        {
            // In 3DOF the runtime's position wanders off; then from refresh 2000 it is tracked again.
            const bool tracked = n >= 2000;
            clock.OnRefresh(n * kFrame, tracked ? 15 : flags, At(tracked ? 0.3 : wander * n, n >= turnAt ? 12 : 0));
            clock.OnPictureShown();
        }
        return clock.PathStartNs() / kFrame;
    };
    const int64_t ten = (10000000000 + kFrame - 1) / kFrame;
    CHECK(start(false, 5, 0, 1e9) == 2000 + ten);         // without the word 3DOF is not steady
    CHECK(start(true, 5, 0.0001, 1e9) == 1 + ten);        // with it the wandering position does not count
    CHECK(start(true, 7, 0.0001, 1e9) == 1 + ten);
    CHECK(start(true, 1, 0, 1e9) == 2000 + ten);          // the orientation is not tracked
    CHECK(start(true, 5, 0, 500) == 500 + ten);           // a turn counts
    // 6DOF comes back before the 10 s are over: they start again there, and 3DOF never counts again after it.
    StartClock clock;
    clock.SetMustLieStill(true);
    clock.SetAllow3dof(true);
    for (int64_t n = 1; n < 3000; ++n)
    {
        clock.OnRefresh(n * kFrame, n >= 500 && n != 700 ? 15 : 5, At(n >= 500 ? 0.3 : 0, 0));
        clock.OnPictureShown();
    }
    CHECK(clock.PathStartNs() / kFrame == 701 + ten);
}

// --- The injector with a path that stands still somewhere else ------------------------------------------------------

static Pose Turned(double yawDegrees, double pitchDegrees, const Vec3& p)
{
    const double y = yawDegrees * M_PI / 360, x = pitchDegrees * M_PI / 360;
    return {p, Multiply({0, std::sin(y), 0, std::cos(y)}, {std::sin(x), 0, 0, std::cos(x)})};
}

static bool Near(const Pose& a, const Pose& b)
{
    const double sign = a.q.w * b.q.w < 0 ? -1 : 1;
    double largest = 0;
    for (const double d : {a.p.x - b.p.x, a.p.y - b.p.y, a.p.z - b.p.z, a.q.x - sign * b.q.x, a.q.y - sign * b.q.y,
                           a.q.z - sign * b.q.z, a.q.w - sign * b.q.w})
    {
        largest = std::isfinite(d) ? std::fmax(largest, std::fabs(d)) : 1;
    }
    return largest < 1e-9;
}

static void TestConstantPath()
{
    CHECK(PathIsExact());
    const auto eyesOf = [](const Pose& head, Pose eyes[2]) {
        eyes[0] = Compose(head, {{-0.032, 0, 0}, {}});
        eyes[1] = Compose(head, {{0.032, 0, 0}, {}});
    };
    standard_v1::State path;
    for (const Pose& head : {Turned(70, 0, {}), Turned(-30, 25, {1, 1.7, -2}), Turned(0, 0, {0, 1.6, 0})})
    {
        for (const Pose& real : {Turned(0, 0, {0.3, 1.1, 0.2}), Turned(110, -12, {-0.5, 0.8, 0.1})})
        {
            path.head.pose = head;
            Pose eyes[2], realEyes[2], pathEyes[2];
            eyesOf(real, realEyes);
            eyesOf(head, pathEyes);
            Injector injector;
            injector.OnRefresh(path, true, (eyes[0] = realEyes[0], eyes[1] = realEyes[1], eyes));
            CHECK(Near(eyes[0], pathEyes[0]) && Near(eyes[1], pathEyes[1]));
            // Drawn for where the path stands: the compositor gets the real headset's pose and corrects nothing.
            CHECK(Near(injector.Submitted(head), real));
            CHECK(Near(injector.Submitted(eyes[0]), realEyes[0]) && Near(injector.Submitted(eyes[1]), realEyes[1]));

            // Nothing valid: the last real eyes count, and never the path's own.
            eyes[0] = eyes[1] = {{9, 9, 9}, {0, 0, 0, 0}};
            injector.OnRefresh(path, true, eyes);
            CHECK(Near(eyes[0], pathEyes[0]) && Near(injector.Submitted(head), real));
            injector.OnRefresh(path, false, eyes);
            CHECK(Near(eyes[1], pathEyes[1]) && Near(injector.Submitted(head), real));
        }
    }
    Injector fresh;
    Pose none[2] = {{{}, {0, 0, 0, 0}}, {{}, {0, 0, 0, 0}}};
    fresh.OnRefresh(path, false, none);
    CHECK(Near(none[0], path.head.pose) && Near(none[1], path.head.pose));
}

// --- Lab options of LabPerf.h ----------------------------------------------------------------------------------------

static std::string Described(const std::string& text)
{
    PerfOptions options;
    std::string reason;
    return ParsePerfOptions(text, &options, &reason) ? options.Describe() : "refused: " + reason;
}

static void TestPerf()
{
    CHECK(Described("") == "none");
    CHECK(Described(" \n") == "none");
    CHECK(Described("p1") == "cpu=high gpu=high");
    CHECK(Described("p1boost") == "cpu=boost gpu=boost");
    CHECK(Described("p2") == "fence cache");
    CHECK(Described("p3") == "thread");
    CHECK(Described("lead=8 allow3dof metrics surface") == "surface metrics allow3dof lead=8");
    CHECK(Described("allow3dof lead=8 samplephase metrics surface") == "surface metrics samplephase allow3dof lead=8");
    CHECK(Described("audioexclusive allow3dof") == "allow3dof audioexclusive");
    CHECK(Described("p1,p2 p3\n") == "cpu=high gpu=high fence cache thread");
    CHECK(Described("cpu=save gpu=low") == "cpu=save gpu=low");
    CHECK(Described("p1 cpu=boost") == "cpu=boost gpu=high"); // the later word counts
    CHECK(Described("watch\tfence") == "watch fence");
    CHECK(Described("cache") == "cache");
    CHECK(Described("P1") == "refused: unknown word 'P1'");
    CHECK(Described("cpu=max") == "refused: unknown word 'cpu=max'");
    CHECK(Described("cpu=") == "refused: unknown word 'cpu='");
    CHECK(Described("fence;cache") == "refused: unknown word 'fence;cache'");
    CHECK(Described("surface") == "surface");
    CHECK(Described("metrics p1 surface") == "cpu=high gpu=high surface metrics");
    CHECK(Described("Surface") == "refused: unknown word 'Surface'");
    CHECK(Described("samplephase") == "samplephase");
    CHECK(Described("surface samplephase p1") == "cpu=high gpu=high surface samplephase");
    CHECK(Described("sample_phase") == "refused: unknown word 'sample_phase'");
    CHECK(Described("lead=10 surface") == "surface lead=10");
    CHECK(Described("lead=0") == "lead=0");
    CHECK(Described("lead=20") == "lead=20");
    CHECK(Described("lead=21") == "refused: unknown word 'lead=21'");
    CHECK(Described("lead=") == "refused: unknown word 'lead='");
    CHECK(Described("lead=-1") == "refused: unknown word 'lead=-1'");
    CHECK(Described("lead=100") == "refused: unknown word 'lead=100'");
    CHECK(Described("lead=8ms") == "refused: unknown word 'lead=8ms'");
    CHECK(!PerfOptions{}.yuvMatrix);
    CHECK(Described("lead=2 colourspace=p3 yuvmatrix allow3dof") == "allow3dof yuvmatrix colourspace=p3 lead=2");
    CHECK(Described("yuvmatrix=709") == "refused: unknown word 'yuvmatrix=709'");
    CHECK(PerfOptions{}.colourSpace == ColourSpace::NotAsked);
    CHECK(Described("colourspace=default") == "colourspace=default");
    CHECK(Described("colourspace=rec709") == "colourspace=rec709");
    CHECK(Described("colourspace=p3") == "colourspace=p3"); // and not the word p3 = thread
    CHECK(Described("colourspace=rec2020") == "colourspace=rec2020");
    CHECK(Described("p3 lead=8 colourspace=rec709 allow3dof") == "thread allow3dof colourspace=rec709 lead=8");
    CHECK(Described("colourspace=p3 colourspace=rec709") == "colourspace=rec709"); // the later word counts
    CHECK(Described("colourspace=") == "refused: unknown word 'colourspace='");
    CHECK(Described("colourspace=unset") == "refused: unknown word 'colourspace=unset'");
    CHECK(Described("colourspace=rec709x") == "refused: unknown word 'colourspace=rec709x'");
    CHECK(Described("colourspace=REC709") == "refused: unknown word 'colourspace=REC709'");
    CHECK(Described("colorspace=rec709") == "refused: unknown word 'colorspace=rec709'");
    CHECK(Described("colourspace") == "refused: unknown word 'colourspace'");

    PerfOptions options;
    options.cache = true;
    std::string reason;
    CHECK(!ParsePerfOptions("fence nonsense", &options, &reason) && options.cache && !options.fence);
    CHECK(!options.UsesPerfSettings());
    options.watch = true;
    CHECK(options.UsesPerfSettings());
    CHECK(PerfOptions{25, -1}.UsesPerfSettings() && PerfOptions{-1, 0}.UsesPerfSettings());

    const std::string file = folder + "/lab-perf.txt";
    CHECK(ReadPerfOptions(file.c_str(), &options, &reason) == PerfFileResult::None);
    std::ofstream(file) << "p2\n";
    CHECK(ReadPerfOptions(file.c_str(), &options, &reason) == PerfFileResult::Accepted && options.Describe() == "fence cache");
    CHECK(Exists(file)); // kept for the next start
    std::ofstream(file) << std::string(257, ' ');
    CHECK(ReadPerfOptions(file.c_str(), &options, &reason) == PerfFileResult::Refused && reason == "too long");
    std::ofstream(file) << std::string(256, ' ');
    CHECK(ReadPerfOptions(file.c_str(), &options, &reason) == PerfFileResult::Accepted && options.Describe() == "none");
    unlink(file.c_str());

    // Every set of words, forwards and backwards: each sets its own option and no other. In the order of Describe.
    const std::vector<std::string> words = {"cpu=high",    "gpu=boost", "watch",          "fence",     "cache",
                                            "thread",      "surface",   "metrics",        "samplephase", "allow3dof",
                                            "audioexclusive", "yuvmatrix", "colourspace=p3", "lead=8"};
    int wrong = 0;
    std::string all;
    for (size_t set = 0; set < size_t(1) << words.size(); ++set)
    {
        std::string forwards, backwards;
        for (size_t i = 0; i < words.size(); ++i)
        {
            if ((set >> i & 1) != 0)
            {
                forwards += (forwards.empty() ? "" : " ") + words[i];
                backwards = words[i] + (backwards.empty() ? "" : ",") + backwards;
            }
        }
        all = forwards;
        wrong += Described(forwards) != (forwards.empty() ? "none" : forwards) || Described(backwards) != Described(forwards);
    }
    CHECK(wrong == 0);
    std::ofstream(file) << all << "\n"; // and all of them at once are not too long for the file
    CHECK(ReadPerfOptions(file.c_str(), &options, &reason) == PerfFileResult::Accepted && options.Describe() == all);
    CHECK(options.audioExclusive && options.yuvMatrix && options.samplePhase && options.colourSpace == ColourSpace::P3);
    unlink(file.c_str());

    PerfStats stats;
    CHECK(!stats.Due(1000, 100));
    CHECK(!stats.Due(1099, 100));
    CHECK(stats.Due(1100, 100));
    CHECK(!stats.Due(1150, 100));
    for (int64_t us = 100; us >= 1; --us)
    {
        stats.Add(PerfStats::WakeToEnd, us * 1000);
    }
    stats.Add(PerfStats::Import, 7000);
    stats.Add(PerfStats::Import, -1); // a clock that went back is left out
    stats.CountImageMade();
    stats.CountImageReused();
    stats.CountImageReused();
    stats.CountFence(true);
    stats.CountFence(false);
    CHECK(stats.Report() == "wake_end_us=50/90/100 n=100 render_us=- acquire_us=- import_us=7/7/7 n=1 images_made=1 "
                            "images_reused=2 fences=1 fence_failures=1");
    CHECK(stats.Report() == "wake_end_us=- render_us=- acquire_us=- import_us=- images_made=0 images_reused=0 fences=0 "
                            "fence_failures=0");
}


// --- Lab option "surface" (LabSurface.h) ----------------------------------------------------------------------------

constexpr int64_t kMs = 1000000;
constexpr int64_t kXrMinusSteady = 7 * kMs;
static const float kAt[3] = {1, 2, 3};
static const float kTurned[4] = {0, 1, 0, 0};

// A picture of the Mac drawn for steadyNs, announced at receivedNs.
static void Announce(SurfaceLatch& latch, int64_t us, int64_t steadyNs, int64_t receivedNs)
{
    latch.PoseArrived(us, steadyNs + kXrMinusSteady, receivedNs, kAt, kTurned);
}

// Into the surface at nowNs, as VideoDecoder's output thread does it. False: dropped.
static bool Release(SurfaceLatch& latch, int64_t us, int64_t nowNs, int64_t callNs = 0)
{
    int64_t timestampNs = 0;
    if (!latch.PlanRelease(us, nowNs, &timestampNs))
    {
        latch.Dropped();
        return false;
    }
    latch.Released({us, timestampNs, nowNs, nowNs - kMs}, callNs);
    return true;
}

static void TestSurface()
{
    CHECK(Describe(SurfaceCounts{}) == "surface_released=0 surface_dropped=0 surface_match=0 surface_mismatch=0 "
                                       "surface_none=0 surface_ahead=0 surface_slow=0 surface_call_max_us=0 "
                                       "surface_rendered=0 surface_rendered_model_shown=0 "
                                       "surface_rendered_after_release_max_us=0");
    SurfaceLatch latch;
    CHECK(!latch.IsOn());
    latch.Start(kXrMinusSteady, true);
    CHECK(latch.IsOn());
    CHECK(latch.LatchLeadNs() == kSurfaceLatchLeadNs);

    // Another latch lead (lab option lead=<ms>): composed that long before the display time, and only what was
    // released by then is in the queue.
    {
        SurfaceLatch led;
        led.Start(kXrMinusSteady, true, 10 * kMs);
        CHECK(led.LatchLeadNs() == 10 * kMs);
        Announce(led, 20, 30 * kMs, 1 * kMs);
        CHECK(Release(led, 20, 11 * kMs));
        SurfaceChoice early = led.Expect(40 * kMs, 14 * kMs);
        CHECK(early.found && early.picture.pts_us == 20);
        led.Submitted(40 * kMs, 20);
        led.Check(30 * kMs - 1);
        CHECK(led.Totals().match == 0); // not composed yet
        // 21 is due at 40 ms. Its release call starts at 29 ms, before the latch at 30 ms, and ends at 31 ms, after
        // it: the composition, which comes after the call, shows 20 (with 4 ms it would take 21).
        Announce(led, 21, 40 * kMs, 20 * kMs);
        int64_t timestampNs = 0;
        CHECK(led.PlanRelease(21, 29 * kMs, &timestampNs) && timestampNs == 36 * kMs);
        led.Released({21, timestampNs, 31 * kMs, 28 * kMs}, 2 * kMs);
        led.Check(31 * kMs);
        CHECK(led.Totals().match == 1 && led.Totals().mismatch == 0);
    }

    // Timestamps: a little before the display time the picture was drawn for; never far after its release; without an
    // id the release itself.
    int64_t ts = 0;
    Announce(latch, 1, 100 * kMs, 40 * kMs);
    CHECK(latch.PlanRelease(1, 50 * kMs, &ts) && ts == 100 * kMs - kSurfaceEarlyNs);
    Announce(latch, 2, 900 * kMs, 40 * kMs);
    CHECK(latch.PlanRelease(2, 50 * kMs, &ts) && ts == 50 * kMs + kSurfaceMaxAheadNs);
    latch.PoseArrived(3, 0, 40 * kMs, kAt, kTurned);
    CHECK(latch.PlanRelease(3, 50 * kMs, &ts) && ts == 50 * kMs);
    CHECK(latch.PlanRelease(4, 51 * kMs, &ts) && ts == 51 * kMs);
    SurfaceLatch unknownClock;
    unknownClock.Start(kXrMinusSteady, false);
    Announce(unknownClock, 1, 100 * kMs, 40 * kMs);
    CHECK(unknownClock.PlanRelease(1, 50 * kMs, &ts) && ts == 50 * kMs);

    // A due picture is taken at the latch; the one before it, due as well, is retired.
    latch.Forget();
    Announce(latch, 10, 30 * kMs, 1 * kMs);
    Announce(latch, 11, 40 * kMs, 2 * kMs);
    CHECK(Release(latch, 10, 11 * kMs) && Release(latch, 11, 12 * kMs, 3 * kMs));
    CHECK(!Release(latch, 12, 13 * kMs)); // two wait already: the third is dropped, never blocks the decoder
    SurfaceChoice choice = latch.Expect(40 * kMs, 14 * kMs);
    CHECK(choice.found && choice.released && choice.picture.pts_us == 11 && choice.has_pose);
    CHECK(choice.position[2] == 3 && choice.orientation[1] == 1);
    latch.Submitted(40 * kMs, 11);
    latch.Check(40 * kMs - kSurfaceLatchLeadNs - 1);
    CHECK(latch.Totals().match == 0); // not composed yet
    latch.Check(40 * kMs - kSurfaceLatchLeadNs);
    CHECK(latch.Totals().match == 1);
    CHECK(Release(latch, 12, 41 * kMs)); // room again
    // MediaCodec says what the consumer took: 11, which the model had shown; 10 it retired; an unknown one counts not.
    latch.Rendered(11, 39 * kMs);
    latch.Rendered(10, 39 * kMs);
    latch.Rendered(99, 39 * kMs);
    CHECK(latch.Report() == "surface_released=3 surface_dropped=1 surface_match=1 surface_mismatch=0 surface_none=0 "
                            "surface_ahead=0 surface_slow=1 surface_call_max_us=3000 surface_rendered=2 "
                            "surface_rendered_model_shown=1 surface_rendered_after_release_max_us=28000");
    CHECK(latch.Report() == "surface_released=0 surface_dropped=0 surface_match=0 surface_mismatch=0 surface_none=0 "
                            "surface_ahead=0 surface_slow=0 surface_call_max_us=0 surface_rendered=0 "
                            "surface_rendered_model_shown=0 surface_rendered_after_release_max_us=0");

    // Nothing taken while no picture is due; then the due one, while the next one waits. A pose of another picture is a
    // mismatch. A due picture behind the front one retires it.
    latch.Forget();
    Announce(latch, 20, 100 * kMs, 1 * kMs);
    Announce(latch, 21, 124 * kMs, 2 * kMs);
    CHECK(Release(latch, 20, 60 * kMs) && Release(latch, 21, 61 * kMs));
    choice = latch.Expect(70 * kMs, 62 * kMs);
    CHECK(!choice.found);
    latch.Submitted(70 * kMs, 21);
    latch.Check(70 * kMs);
    CHECK(latch.Totals().none == 1 && latch.Totals().match == 1);
    choice = latch.Expect(110 * kMs, 80 * kMs);
    CHECK(choice.found && choice.picture.pts_us == 20);
    latch.Submitted(110 * kMs, 21);
    latch.Check(110 * kMs);
    CHECK(latch.Totals().mismatch == 1);
    choice = latch.Expect(115 * kMs, 111 * kMs);
    CHECK(choice.found && choice.picture.pts_us == 20); // shown until another one is taken
    Announce(latch, 22, 125 * kMs, 3 * kMs);
    CHECK(Release(latch, 22, 112 * kMs));
    choice = latch.Expect(130 * kMs, 113 * kMs);
    CHECK(choice.found && choice.picture.pts_us == 22); // 21 is retired, as 22 behind it is due

    // The lead of the composition is the estimate 4 ms (literal here: the fake compositor of the whole-client tests has
    // its own 4 ms, so there only a picture that comes within those few ms would show another lead): a picture in the
    // queue 5 ms before the display time is taken, one that comes 3 ms before is not.
    {
        SurfaceLatch lead;
        lead.Start(kXrMinusSteady, true);
        CHECK(Release(lead, 50, 95 * kMs));
        CHECK(lead.Expect(100 * kMs, 95 * kMs).found);
        lead.Start(kXrMinusSteady, true);
        CHECK(Release(lead, 51, 97 * kMs));
        CHECK(!lead.Expect(100 * kMs, 97 * kMs).found);
    }

    // An announced picture is expected after the learned delay from its pose to its release.
    latch.Start(kXrMinusSteady, true);
    Announce(latch, 30, 100 * kMs, 100 * kMs);
    CHECK(Release(latch, 30, 110 * kMs)); // 10 ms after its pose
    Announce(latch, 31, 205 * kMs + kSurfaceEarlyNs, 200 * kMs);
    choice = latch.Expect(212 * kMs, 201 * kMs); // expected at 210 ms, after this latch at 208 ms
    CHECK(choice.found && choice.released && choice.picture.pts_us == 30);
    const uint32_t aheadBefore = latch.Totals().ahead;
    choice = latch.Expect(220 * kMs, 201 * kMs); // latch at 216 ms
    CHECK(choice.found && !choice.released && choice.picture.pts_us == 31 && choice.has_pose);
    CHECK(latch.Totals().ahead == aheadBefore + 1);
    choice = latch.Expect(220 * kMs, 221 * kMs); // more than kSurfaceLateNs after it was expected: not any more
    CHECK(choice.found && choice.picture.pts_us == 30);

    // A pose that came before the codec started counts from the codec's start: its picture waited for the codec. So the
    // next picture is expected after 10 ms, not after 60.
    latch.Start(kXrMinusSteady, true);
    Announce(latch, 35, 100 * kMs, 100 * kMs);
    latch.ProducerConnected(150 * kMs);
    CHECK(Release(latch, 35, 160 * kMs)); // 60 ms after its pose, 10 ms after the codec's start
    Announce(latch, 36, 184 * kMs, 170 * kMs);
    choice = latch.Expect(185 * kMs, 171 * kMs); // latch at 181 ms; expected at 180 ms
    CHECK(choice.found && !choice.released && choice.picture.pts_us == 36);
    CHECK(Release(latch, 36, 180 * kMs)); // 10 ms
    Announce(latch, 37, 215 * kMs + kSurfaceEarlyNs, 200 * kMs);
    choice = latch.Expect(220 * kMs, 201 * kMs); // latch at 216 ms; expected at 210 ms
    CHECK(choice.found && !choice.released && choice.picture.pts_us == 37);
    latch.ProducerDisconnected();

    // The codec goes: what it queued is not shown; the picture shown stays.
    latch.Forget();
    Announce(latch, 40, 10 * kMs, 1 * kMs);
    CHECK(Release(latch, 40, 2 * kMs));
    latch.Submitted(20 * kMs, 40);
    Announce(latch, 41, 30 * kMs, 21 * kMs);
    CHECK(Release(latch, 41, 22 * kMs));
    latch.ProducerGone();
    choice = latch.Expect(40 * kMs, 23 * kMs);
    CHECK(choice.found && choice.picture.pts_us == 40);
    SurfacePicture found;
    CHECK(latch.Find(41, &found) && found.release_ns == 22 * kMs && latch.NewestReleaseNs() == 22 * kMs);
    latch.Forget();
    CHECK(!latch.Expect(40 * kMs, 23 * kMs).found && !latch.Find(40, &found) && latch.NewestReleaseNs() == 0);

    // The window: asked for at the pictures' size, offered by the frame thread; not taken while a codec writes into it.
    {
        SurfaceLatch windows;
        int32_t w = 0, h = 0;
        CHECK(windows.AwaitWindow(10, 10, 0) == nullptr && !windows.WindowWanted(&w, &h)); // off
        windows.Start(kXrMinusSteady, true);
        auto* const first = reinterpret_cast<ANativeWindow*>(0x10);
        auto* const second = reinterpret_cast<ANativeWindow*>(0x20);
        CHECK(windows.AwaitWindow(3360, 1760, 1 * kMs) == nullptr); // none came
        CHECK(windows.WindowWanted(&w, &h) && w == 3360 && h == 1760);
        std::thread frame([&] {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            windows.OfferWindow(first, 3360, 1760);
        });
        CHECK(windows.AwaitWindow(3360, 1760, 2000 * kMs) == first);
        frame.join();
        CHECK(!windows.WindowWanted(&w, &h));
        windows.ProducerConnected(0);
        CHECK(windows.AwaitWindow(2880, 1440, 1 * kMs) == nullptr); // another size: the frame thread makes it ...
        CHECK(windows.WindowWanted(&w, &h) && w == 2880 && !windows.MayTakeWindow()); // ... once no codec writes
        windows.ProducerDisconnected();
        CHECK(windows.MayTakeWindow());
        windows.OfferWindow(second, 2880, 1440);
        CHECK(windows.AwaitWindow(2880, 1440, 0) == second);
        // A rebuild holds the window it had while no codec is in it: then it does not go.
        CHECK(!windows.HoldWindow(first) && windows.HoldWindow(second) && !windows.MayTakeWindow());
        windows.ProducerDisconnected();
        CHECK(windows.MayTakeWindow());
        windows.Stop();
        CHECK(windows.AwaitWindow(2880, 1440, 1000 * kMs) == nullptr && !windows.WindowWanted(&w, &h));
        CHECK(!windows.HoldWindow(second)); // the option ended
    }

    // Off: poses are not kept.
    latch.Stop();
    Announce(latch, 50, 10 * kMs, 1 * kMs);
    latch.Start(kXrMinusSteady, true);
    CHECK(latch.PlanRelease(50, 2 * kMs, &ts) && ts == 2 * kMs);
}

// A driver's RGB for these points, by the published 8 bit equations of BT.601 and BT.709.
static std::vector<uint8_t> DriverRgb(const std::vector<uint8_t>& yuv, bool bt709, bool full)
{
    std::vector<uint8_t> rgb;
    for (size_t i = 0; i < yuv.size(); i += 4)
    {
        const double y = full ? yuv[i] : 1.1644 * (yuv[i] - 16), scale = full ? 0.87843 : 1.0;
        const double cb = scale * (yuv[i + 1] - 128), cr = scale * (yuv[i + 2] - 128);
        for (const double value : {y + (bt709 ? 1.7927 : 1.5960) * cr,
                                   y - (bt709 ? 0.2132 * cb + 0.5329 * cr : 0.3918 * cb + 0.8130 * cr),
                                   y + (bt709 ? 2.1124 : 2.0172) * cb, 255.0})
            rgb.push_back(static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 255.0))));
    }
    return rgb;
}

static void TestYuvFit()
{
    std::vector<uint8_t> colours, greys;
    for (int i = 0; i < 256; ++i)
    {
        const auto byte = [](int value) { return static_cast<uint8_t>(value); };
        colours.insert(colours.end(), {byte(60 + i % 16 * 8), byte(128 + (i % 7 - 3) * 10), byte(128 + (i % 5 - 2) * 14), 255});
        greys.insert(greys.end(), {byte(16 + i % 220), byte(126 + i % 5), byte(130 - i % 5), 255});
    }
    const auto fit = [](const std::vector<uint8_t>& yuv, const std::vector<uint8_t>& rgb) {
        return FitYuvMatrix(rgb.data(), yuv.data(), static_cast<int>(yuv.size() / 4));
    };
    for (const bool full : {false, true})
    {
        for (const bool bt709 : {false, true})
        {
            const YuvFit found = fit(colours, DriverRgb(colours, bt709, full));
            const double right = bt709 ? found.error709 : found.error601, wrong = bt709 ? found.error601 : found.error709;
            CHECK(found.points == 20);
            CHECK(right < 0.6 && wrong > 3.0);
            CHECK((bt709 ? found.full709 : found.full601) == full);
            CHECK(found.Describe().rfind(bt709 ? "bt709 fits, " : "bt601 fits, ", 0) == 0);
        }
    }
    // Too little colour: with both matrices nearly the same.
    CHECK(fit(greys, DriverRgb(greys, true, false)).Describe() ==
          "not clear, mean error bt601 0.00 (limited), bt709 0.00 (limited) of 255, 0 points");
    CHECK(FitYuvMatrix(nullptr, nullptr, 0).points == 0);
    // Four colourful points are too few, five are enough.
    std::vector<uint8_t> few = greys;
    std::copy_n(std::vector<uint8_t>{120, 90, 190, 255, 120, 90, 190, 255, 120, 90, 190, 255, 120, 90, 190, 255}.begin(), 16, few.begin());
    CHECK(fit(few, DriverRgb(few, true, false)).points == 4);
    CHECK(fit(few, DriverRgb(few, true, false)).Describe().rfind("not clear, ", 0) == 0);
    std::copy_n(few.begin(), 4, few.end() - 4);
    CHECK(fit(few, DriverRgb(few, true, false)).Describe().rfind("bt709 fits, ", 0) == 0);
    // Neither: another picture's RGB (for example a texture that does not hold the picture any more).
    CHECK(fit(colours, std::vector<uint8_t>(colours.size(), 0)).Describe().rfind("not clear, ", 0) == 0);
    YuvFit line;
    line.points = 20, line.error601 = 4.8, line.error709 = 0.614, line.full601 = true;
    CHECK(line.Describe() == "bt709 fits, mean error bt601 4.80 (full), bt709 0.61 (limited) of 255, 20 points");
}

int main()
{
    char name[] = "/tmp/lab_test.XXXXXX";
    folder = mkdtemp(name);
    TestOrder();
    TestDecoderHealth();
    TestPieces();
    TestRing();
    TestFrames();
    TestRecorder();
    TestMoved();
    TestJumpDetector();
    TestStartClock();
    TestAllow3dof();
    TestConstantPath();
    TestPerf();
    TestSurface();
    TestYuvFit();
    std::printf(failures == 0 ? "ok   lab_test\n" : "%d checks failed\n", failures);
    return failures == 0 ? 0 : 1;
}
