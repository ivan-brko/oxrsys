// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "TrackingReceiver.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

using namespace oxr::protocol;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr int64_t kPeriod120 = 8'333'333;

// A synthetic tracked user: head yaw and pitch, a swaying head, two moving controllers. Times in seconds. The head's
// angular velocity is in the base space, as OpenXR's xrLocateSpace gives it (rotation * orientation).
struct PathPose
{
    glm::vec3 headPos;
    glm::quat headRot;
    glm::vec3 headLinVel;
    glm::vec3 headAngVel;
    glm::vec3 leftPos;
    glm::quat leftRot;
    glm::vec3 rightPos;
    glm::quat rightRot;
};

PathPose PathAt(double t)
{
    const double w1 = 2 * kPi * 0.7, w2 = 2 * kPi * 1.9, w3 = 2 * kPi * 1.1;
    const double yaw = 0.6 * std::sin(w1 * t) + 0.3 * std::sin(w2 * t + 0.4);
    const double yawRate = 0.6 * w1 * std::cos(w1 * t) + 0.3 * w2 * std::cos(w2 * t + 0.4);
    const double pitch = 0.2 * std::sin(w3 * t);
    const double pitchRate = 0.2 * w3 * std::cos(w3 * t);
    const glm::dquat qYaw = glm::angleAxis(yaw, glm::dvec3(0, 1, 0));
    const glm::dquat qPitch = glm::angleAxis(pitch, glm::dvec3(1, 0, 0));
    const glm::dvec3 omega = yawRate * glm::dvec3(0, 1, 0) + qYaw * (pitchRate * glm::dvec3(1, 0, 0));

    const double a = 2 * kPi * 0.5, b = 2 * kPi * 1.3, c = 2 * kPi * 0.8;
    const glm::dvec3 pos(0.1 * std::sin(a * t), 1.6 + 0.03 * std::sin(b * t), 0.05 * std::cos(c * t));
    const glm::dvec3 vel(0.1 * a * std::cos(a * t), 0.03 * b * std::cos(b * t), -0.05 * c * std::sin(c * t));

    PathPose p;
    p.headPos = glm::vec3(pos);
    p.headRot = glm::quat(qYaw * qPitch);
    p.headLinVel = glm::vec3(vel);
    p.headAngVel = glm::vec3(omega);
    const double d = 2 * kPi * 1.2, e = 2 * kPi * 0.9;
    p.leftPos = glm::vec3(pos + glm::dvec3(-0.2 + 0.15 * std::sin(d * t), -0.3 + 0.1 * std::cos(e * t), -0.3));
    p.leftRot = glm::quat(glm::angleAxis(0.8 * std::sin(2 * kPi * t), glm::dvec3(0, 0, 1)));
    p.rightPos = glm::vec3(pos + glm::dvec3(0.2 + 0.12 * std::cos(e * t), -0.3, -0.3 + 0.1 * std::sin(d * t)));
    p.rightRot = glm::quat(glm::angleAxis(0.6 * std::sin(2 * kPi * 0.6 * t), glm::dvec3(1, 0, 0)));
    return p;
}

// A calmer user for the accuracy checks: head turns up to about 120 deg/s, as in the lab's standard path.
PathPose GentlePathAt(double t)
{
    const double w1 = 2 * kPi * 0.5, w2 = 2 * kPi * 1.3, w3 = 2 * kPi * 0.9;
    const double yaw = 0.4 * std::sin(w1 * t) + 0.1 * std::sin(w2 * t + 0.4);
    const double yawRate = 0.4 * w1 * std::cos(w1 * t) + 0.1 * w2 * std::cos(w2 * t + 0.4);
    const double pitch = 0.15 * std::sin(w3 * t);
    const double pitchRate = 0.15 * w3 * std::cos(w3 * t);
    const glm::dquat qYaw = glm::angleAxis(yaw, glm::dvec3(0, 1, 0));
    const glm::dquat qPitch = glm::angleAxis(pitch, glm::dvec3(1, 0, 0));
    const glm::dvec3 omega = yawRate * glm::dvec3(0, 1, 0) + qYaw * (pitchRate * glm::dvec3(1, 0, 0));

    const double a = 2 * kPi * 0.4, b = 2 * kPi * 1.0, c = 2 * kPi * 0.7;
    const glm::dvec3 pos(0.08 * std::sin(a * t), 1.6 + 0.02 * std::sin(b * t), 0.05 * std::cos(c * t));
    const glm::dvec3 vel(0.08 * a * std::cos(a * t), 0.02 * b * std::cos(b * t), -0.05 * c * std::sin(c * t));

    PathPose p;
    p.headPos = glm::vec3(pos);
    p.headRot = glm::quat(qYaw * qPitch);
    p.headLinVel = glm::vec3(vel);
    p.headAngVel = glm::vec3(omega);
    const double d = 2 * kPi * 0.8, e = 2 * kPi * 0.6;
    p.leftPos = glm::vec3(pos + glm::dvec3(-0.2 + 0.1 * std::sin(d * t), -0.3 + 0.05 * std::cos(e * t), -0.3));
    p.leftRot = glm::quat(glm::angleAxis(0.5 * std::sin(2 * kPi * 0.4 * t), glm::dvec3(0, 0, 1)));
    p.rightPos = glm::vec3(pos + glm::dvec3(0.2 + 0.08 * std::cos(e * t), -0.3, -0.3 + 0.06 * std::sin(d * t)));
    p.rightRot = glm::quat(glm::angleAxis(0.5 * std::sin(2 * kPi * 0.5 * t + 1.0), glm::dvec3(1, 0, 0)));
    return p;
}

void PutVec(float* dst, const glm::vec3& v)
{
    dst[0] = v.x;
    dst[1] = v.y;
    dst[2] = v.z;
}

void PutQuat(float* dst, const glm::quat& q)
{
    dst[0] = q.x;
    dst[1] = q.y;
    dst[2] = q.z;
    dst[3] = q.w;
}

// The Quest's sample with id idNs: its pose and velocities at that time (the id is the time it was predicted for).
TrackingPacket SampleAt(int64_t idNs, bool velocities, bool controllers, bool gentle = false)
{
    const double t = static_cast<double>(idNs) * 1e-9;
    const PathPose p = gentle ? GentlePathAt(t) : PathAt(t);
    TrackingPacket packet = {};
    packet.timestampNs = idNs;
    PutVec(packet.headPosition, p.headPos);
    PutQuat(packet.headOrientation, p.headRot);
    if (velocities)
    {
        PutVec(packet.headLinearVelocity, p.headLinVel);
        PutVec(packet.headAngularVelocity, p.headAngVel);
        packet.trackingFlags |= TRACKING_FLAG_HEAD_LINEAR_VELOCITY_VALID | TRACKING_FLAG_HEAD_ANGULAR_VELOCITY_VALID;
    }
    if (controllers)
    {
        PutVec(packet.leftControllerPos, p.leftPos);
        PutQuat(packet.leftControllerRot, p.leftRot);
        PutVec(packet.rightControllerPos, p.rightPos);
        PutQuat(packet.rightControllerRot, p.rightRot);
        packet.trackingFlags |= TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE | TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
    }
    else
    {
        packet.leftControllerRot[3] = 1.0f;
        packet.rightControllerRot[3] = 1.0f;
    }
    return packet;
}

void Inject(TrackingReceiver& receiver, const TrackingPacket& packet)
{
    receiver.InjectPacket(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
}

struct TraceHash
{
    uint64_t h = 1469598103934665603ULL;
    void AddBytes(const void* data, size_t size)
    {
        const auto* bytes = static_cast<const uint8_t*>(data);
        for (size_t i = 0; i < size; ++i)
        {
            h ^= bytes[i];
            h *= 1099511628211ULL;
        }
    }
    template <typename T>
    void Add(const T& value)
    {
        AddBytes(&value, sizeof(value));
    }
};

void HashPose(TraceHash& hash, const TrackingPacket& out, const oxrsys::lab_records::SampleInfo& sample)
{
    hash.Add(out.timestampNs);
    hash.Add(out.trackingFlags);
    hash.AddBytes(out.headPosition, sizeof(out.headPosition));
    hash.AddBytes(out.headOrientation, sizeof(out.headOrientation));
    hash.AddBytes(out.leftControllerPos, sizeof(out.leftControllerPos));
    hash.AddBytes(out.leftControllerRot, sizeof(out.leftControllerRot));
    hash.AddBytes(out.rightControllerPos, sizeof(out.rightControllerPos));
    hash.AddBytes(out.rightControllerRot, sizeof(out.rightControllerRot));
    hash.Add(sample.id);
    hash.Add(sample.horizonMs);
}

struct GoldenScenario
{
    float horizonMs;
    bool velocities;
    bool controllers;
};

// 20 s at 120 Hz, three samples a refresh. One sample in 37 refreshes is lost, every 211th refresh none comes, and
// the reads use whatever is newest, so the stream has stale reads in it.
// site and offSettings: the variants that must not matter with the option off (a site given, the option set to off).
uint64_t GoldenTrace(const GoldenScenario& s, oxrsys::pose_age::Site site = oxrsys::pose_age::Site::Other,
                     bool offSettings = false)
{
    TrackingReceiver receiver;
    receiver.SetPredictionHorizonMs(s.horizonMs);
    if (offSettings)
    {
        receiver.SetRefreshRateHz(120);
        receiver.SetPoseAgeSettings({false, 9, 3.0f});
    }
    TraceHash hash;
    const int64_t start = 5'000'000'000LL;
    for (int refresh = 0; refresh < 2400; ++refresh)
    {
        for (int k = 0; k < 3; ++k)
        {
            if ((refresh % 37 == 5 && k == 2) || refresh % 211 == 100)
            {
                continue;
            }
            Inject(receiver, SampleAt(start + refresh * kPeriod120 + k * kPeriod120 / 3, s.velocities, s.controllers));
        }
        TrackingPacket out = {};
        oxrsys::lab_records::SampleInfo sample;
        REQUIRE(receiver.GetPredictedPose(out, &sample, site));
        HashPose(hash, out, sample);
    }
    return hash.h;
}

const std::vector<GoldenScenario>& GoldenScenarios()
{
    static const std::vector<GoldenScenario> scenarios = {
        {33.5f, true, true}, {12.5f, true, false}, {20.0f, false, true}, {0.0f, true, true}};
    return scenarios;
}

} // namespace

// Taken at lab/keep-warm 6cbd2ab, before pose_age_compensation existed: with the option off, every predicted pose and
// recorded horizon is bit for bit what it was.
TEST_CASE("Pose age off: predictions are bit for bit those of before", "[tracking][pose-age]")
{
    const std::vector<uint64_t> expected = {0x890ade061cb871dbULL, 0x75028f9c03e9f37cULL, 0x635bed60eac83513ULL,
                                            0xb6664661e1b4bfa5ULL};
    const auto& scenarios = GoldenScenarios();
    REQUIRE(scenarios.size() == expected.size());
    for (size_t i = 0; i < scenarios.size(); ++i)
    {
        const uint64_t trace = GoldenTrace(scenarios[i]);
        INFO("scenario " << i << " trace 0x" << std::hex << trace);
        printf("pose-age golden scenario %zu 0x%016llx\n", i, static_cast<unsigned long long>(trace));
        CHECK(trace == expected[i]);
        CHECK(GoldenTrace(scenarios[i], oxrsys::pose_age::Site::LocateViews) == expected[i]);
        CHECK(GoldenTrace(scenarios[i], oxrsys::pose_age::Site::WaitFrame, true) == expected[i]);
    }
}

// ---- The estimator ----------------------------------------------------------------------------------------------

namespace
{

using oxrsys::pose_age::Estimator;
using oxrsys::pose_age::Outcome;
using oxrsys::pose_age::Result;
using oxrsys::pose_age::Site;

constexpr int64_t kOffset = 3'700'123'456'789LL; // the Mac's clock minus the headset's: unknown to the estimator
constexpr int64_t kClamp120 = 16'666'667;         // two refreshes at 120 Hz

// The Mac's read jitter, deterministic, -100 to +100 us.
int64_t Jitter(int n)
{
    return (static_cast<int64_t>((n * 7919) % 201) - 100) * 1000;
}

// One sample a refresh; read n takes sample n, 1.2 ms after its id (plus the clocks' offset and the jitter).
struct Stream
{
    int64_t start = 20'000'000'000LL;
    int64_t Id(int n) const { return start + n * kPeriod120; }
    int64_t Read(int n) const { return Id(n) + kOffset + 1'200'000 + Jitter(n); }
};

void Warm(Estimator& estimator, const Stream& stream, int reads)
{
    for (int n = 0; n < reads; ++n)
    {
        estimator.Observe(stream.Read(n), stream.Id(n), kClamp120);
    }
    REQUIRE(estimator.Warm());
}

} // namespace

TEST_CASE("Pose age estimator: a steady stream has no excess beyond the read jitter", "[pose-age]")
{
    Estimator estimator(31);
    const Stream stream;
    int compensated = 0;
    for (int n = 0; n < 1000; ++n)
    {
        const Result r = estimator.Observe(stream.Read(n), stream.Id(n), kClamp120);
        CAPTURE(n, r.excessNs);
        if (n < 31)
        {
            CHECK(r.outcome == Outcome::WarmingUp);
            CHECK(r.excessNs == 0);
            continue;
        }
        CHECK((r.outcome == Outcome::Usual || r.outcome == Outcome::Compensated));
        CHECK(r.excessNs >= 0);
        CHECK(r.excessNs <= 200'000);
        compensated += r.outcome == Outcome::Compensated ? 1 : 0;
    }
    CHECK(compensated > 100); // the jitter above the median is real, if small
    CHECK(compensated < 600);
}

TEST_CASE("Pose age estimator: one stale sample is as old as it is, and the next fresh one is usual", "[pose-age]")
{
    Estimator estimator(31);
    const Stream stream;
    Warm(estimator, stream, 100);

    // The read of refresh 100 got refresh 99's sample again (a pause of the link).
    Result r = estimator.Observe(stream.Read(100), stream.Id(99), kClamp120);
    CHECK(r.outcome == Outcome::Compensated);
    CHECK(r.excessNs > kPeriod120 - 250'000);
    CHECK(r.excessNs < kPeriod120 + 250'000);

    r = estimator.Observe(stream.Read(101), stream.Id(101), kClamp120);
    CHECK(r.excessNs <= 200'000);

    // A new sample, but a third of a refresh older than usual (an extra sample of the headset's).
    r = estimator.Observe(stream.Read(102), stream.Id(102) - kPeriod120 / 3, kClamp120);
    CHECK(r.outcome == Outcome::Compensated);
    CHECK(r.excessNs > kPeriod120 / 3 - 250'000);
    CHECK(r.excessNs < kPeriod120 / 3 + 250'000);

    // A sample fresher than usual: nothing, never a negative excess.
    r = estimator.Observe(stream.Read(103), stream.Id(103) + 3'000'000, kClamp120);
    CHECK(r.outcome == Outcome::Usual);
    CHECK(r.excessNs == 0);
}

TEST_CASE("Pose age estimator: a long pause is clamped and leaves the usual age alone", "[pose-age]")
{
    Estimator estimator(31);
    const Stream stream;
    Warm(estimator, stream, 100);
    const int64_t median = estimator.MedianNs();

    // Tracking lost: 100 reads, all with refresh 99's sample.
    for (int n = 100; n < 200; ++n)
    {
        const Result r = estimator.Observe(stream.Read(n), stream.Id(99), kClamp120);
        CAPTURE(n, r.excessNs);
        CHECK(r.excessNs > 0);
        CHECK(r.excessNs <= kClamp120);
        if (n >= 103)
        {
            CHECK(r.outcome == Outcome::Clamped);
            CHECK(r.excessNs == kClamp120);
        }
    }
    CHECK(estimator.MedianNs() == median);

    const Result r = estimator.Observe(stream.Read(200), stream.Id(200), kClamp120);
    CHECK(r.excessNs <= 200'000);

    // A new sample 200 ms older than usual (a burst after a long stall of the link): still this clock, clamped.
    const Result old = estimator.Observe(stream.Read(201), stream.Id(201) - 200'000'000, kClamp120);
    CHECK(old.outcome == Outcome::Clamped);
    CHECK(old.excessNs == kClamp120);
}

TEST_CASE("Pose age estimator: samples of another clock start the window again", "[pose-age]")
{
    for (int64_t jump : {5'000'000'000LL, -5'000'000'000LL, 400'000'000LL})
    {
        CAPTURE(jump);
        Estimator estimator(31);
        const Stream stream;
        Warm(estimator, stream, 100);

        Stream other = stream;
        other.start += jump; // the new client's ids on the same reads: read - id is off by -jump
        Result r = estimator.Observe(stream.Read(100), other.Id(100), kClamp120);
        CHECK(r.outcome == Outcome::ClockJump);
        CHECK(r.excessNs == 0);
        CHECK_FALSE(estimator.Warm());

        // Nothing while the window fills again, a stale read included.
        for (int n = 101; n < 131; ++n)
        {
            const int sample = n == 120 ? 119 : n;
            r = estimator.Observe(stream.Read(n), other.Id(sample), kClamp120);
            CAPTURE(n);
            CHECK(r.outcome == Outcome::WarmingUp);
            CHECK(r.excessNs == 0);
        }
        for (int n = 131; n < 160; ++n)
        {
            r = estimator.Observe(stream.Read(n), other.Id(n), kClamp120);
            CHECK(r.excessNs <= 200'000);
        }
        r = estimator.Observe(stream.Read(160), other.Id(159), kClamp120);
        CHECK(r.excessNs > kPeriod120 - 250'000);
        CHECK(r.excessNs < kPeriod120 + 250'000);
    }
}

TEST_CASE("Pose age estimator: nothing before the window is full", "[pose-age]")
{
    Estimator estimator(31);
    CHECK_FALSE(estimator.Warm());
    const Stream stream;
    CHECK(estimator.Observe(stream.Read(0), 0, kClamp120).outcome == Outcome::NoSample);

    // 31 distinct samples fill it; stale reads among them (same sample again) add nothing and get nothing.
    int distinct = 0;
    for (int n = 0; distinct < 31; ++n)
    {
        const bool stale = n % 4 == 3;
        const Result r = estimator.Observe(stream.Read(n), stream.Id(stale ? n - 1 : n), kClamp120);
        CAPTURE(n);
        CHECK(r.outcome == Outcome::WarmingUp);
        CHECK(r.excessNs == 0);
        distinct += stale ? 0 : 1;
    }
    CHECK(estimator.Warm());
    const Result r = estimator.Observe(stream.Read(100), stream.Id(99), kClamp120);
    CHECK(r.outcome == Outcome::Compensated);
    CHECK(r.excessNs > kPeriod120 - 250'000);

    estimator.Reset();
    CHECK_FALSE(estimator.Warm());
    CHECK(estimator.Observe(stream.Read(101), stream.Id(100), kClamp120).outcome == Outcome::WarmingUp);
}

TEST_CASE("Pose age settings are clamped", "[pose-age][config]")
{
    using namespace oxrsys::pose_age;
    CHECK(ClampWindow(1) == 5);
    CHECK(ClampWindow(31) == 31);
    CHECK(ClampWindow(1000) == 127);
    CHECK(ClampMaxPeriods(std::nanf("")) == 0.25f);
    CHECK(ClampMaxPeriods(-1.0f) == 0.25f);
    CHECK(ClampMaxPeriods(2.0f) == 2.0f);
    CHECK(ClampMaxPeriods(10.0f) == 4.0f);
    CHECK(MaxExcessNs(2.0f, 120) == 16'666'667);
    CHECK(MaxExcessNs(2.0f, 90) == 22'222'222);
    CHECK(MaxExcessNs(2.0f, 0) == 0);
    CHECK(Estimator(3).Window() == 5);
    CHECK(Estimator(500).Window() == 127);
}

TEST_CASE("Pose age stats count and bin the excess", "[pose-age]")
{
    oxrsys::pose_age::Stats stats;
    stats.Add({0, Outcome::Usual}, kPeriod120);
    stats.Add({100'000, Outcome::Compensated}, kPeriod120);
    stats.Add({8'400'000, Outcome::Compensated}, kPeriod120);
    stats.Add({kClamp120, Outcome::Clamped}, kPeriod120);
    stats.Add({0, Outcome::WarmingUp}, kPeriod120);
    stats.Add({0, Outcome::ClockJump}, kPeriod120);
    stats.Add({0, Outcome::NoSample}, kPeriod120);
    CHECK(stats.reads == 7);
    CHECK(stats.compensated == 3);
    CHECK(stats.stale == 2);
    CHECK(stats.clamped == 1);
    CHECK(stats.warmingUp == 1);
    CHECK(stats.clockJumps == 1);
    CHECK(stats.noSample == 1);
    CHECK(stats.excessMaxNs == kClamp120);
    CHECK(stats.histogram[0] == 1);
    CHECK(stats.histogram[1] == 1);  // < 250 us
    CHECK(stats.histogram[8] == 1);  // 8-10 ms
    CHECK(stats.histogram[10] == 1); // >= 13 ms
}

// ---- The prediction ---------------------------------------------------------------------------------------------

namespace
{

constexpr int64_t kStart = 7'000'000'000LL;

int64_t SampleId(int refresh, int k)
{
    return kStart + refresh * kPeriod120 + k * kPeriod120 / 3;
}

// The views read of a refresh: 1 ms after its last sample's id, on the Mac's clock.
int64_t ViewsRead(int refresh)
{
    return SampleId(refresh, 2) + kOffset + 1'000'000 + Jitter(refresh);
}

struct Rig
{
    TrackingReceiver receiver;
    Rig(bool on, float horizonMs)
    {
        receiver.SetPredictionHorizonMs(horizonMs);
        receiver.SetRefreshRateHz(120);
        if (on)
        {
            receiver.SetPoseAgeSettings({true, 31, 2.0f});
        }
    }

    void Send(int refresh, int k) { Inject(receiver, SampleAt(SampleId(refresh, k), true, true, true)); }

    TrackingPacket Read(int64_t readNs, float* horizonMs = nullptr, Site site = Site::LocateViews)
    {
        TrackingPacket out = {};
        oxrsys::lab_records::SampleInfo sample;
        REQUIRE(receiver.GetPredictedPoseAt(out, &sample, site, readNs));
        if (horizonMs != nullptr)
        {
            *horizonMs = sample.horizonMs;
        }
        return out;
    }

    // Refreshes [from, to): all three samples, then the views read.
    void Run(int from, int to)
    {
        for (int n = from; n < to; ++n)
        {
            for (int k = 0; k < 3; ++k)
            {
                Send(n, k);
            }
            Read(ViewsRead(n));
        }
    }
};

glm::quat Quat(const float* q)
{
    return glm::normalize(glm::quat(q[3], q[0], q[1], q[2]));
}

glm::vec3 Vec(const float* v)
{
    return glm::vec3(v[0], v[1], v[2]);
}

// In double and by atan2: acos of a float dot near 1 rounds small angles to steps of about 0.04 deg.
double AngleDeg(const glm::quat& a, const glm::quat& b)
{
    const glm::dquat d = glm::normalize(glm::dquat(a)) * glm::conjugate(glm::normalize(glm::dquat(b)));
    return glm::degrees(2.0 * std::atan2(glm::length(glm::dvec3(d.x, d.y, d.z)), std::abs(d.w)));
}

double Mm(const glm::vec3& a, const glm::vec3& b)
{
    return 1000.0 * glm::length(glm::dvec3(a - b));
}

struct Errors
{
    std::vector<double> headDeg, headMm, handDeg, handMm;
    void Add(const TrackingPacket& got, const TrackingPacket& want)
    {
        headDeg.push_back(AngleDeg(Quat(got.headOrientation), Quat(want.headOrientation)));
        headMm.push_back(Mm(Vec(got.headPosition), Vec(want.headPosition)));
        handDeg.push_back(std::max(AngleDeg(Quat(got.leftControllerRot), Quat(want.leftControllerRot)),
                                   AngleDeg(Quat(got.rightControllerRot), Quat(want.rightControllerRot))));
        handMm.push_back(std::max(Mm(Vec(got.leftControllerPos), Vec(want.leftControllerPos)),
                                  Mm(Vec(got.rightControllerPos), Vec(want.rightControllerPos))));
    }
};

double Quantile(std::vector<double> v, double q)
{
    std::sort(v.begin(), v.end());
    return v[static_cast<size_t>(q * (v.size() - 1))];
}

double P95(const std::vector<double>& v)
{
    return Quantile(v, 0.95);
}

double P50(const std::vector<double>& v)
{
    return Quantile(v, 0.5);
}

} // namespace

// The fix's claim: a read whose newest sample is a refresh (or a third of one) older than usual, compensated, shows
// about the pose that a read with the usual sample shows; without the option it lags by that age.
TEST_CASE("Pose age on: a stale sample predicts about what a fresh one does", "[tracking][pose-age]")
{
    constexpr float kHorizonMs = 30.0f;
    for (int missing : {3, 1})
    {
        CAPTURE(missing); // the samples of the read's refresh that did not come: 3 = a refresh old, 1 = a third
        Errors compensated, plain, truthFresh, truthCompensated, truthPlain;
        for (int n = 40; n < 280; n += 3)
        {
            Rig fresh(true, kHorizonMs), stale(true, kHorizonMs), off(false, kHorizonMs);
            fresh.Run(n - 40, n + 1);
            for (Rig* rig : {&stale, &off})
            {
                rig->Run(n - 40, n);
                for (int k = 0; k < 3 - missing; ++k)
                {
                    rig->Send(n, k);
                }
            }
            const TrackingPacket want = fresh.Read(ViewsRead(n) + 1);
            float horizon = 0.0f;
            const TrackingPacket got = stale.Read(ViewsRead(n), &horizon);
            const float expectedMs = kHorizonMs + (missing == 3 ? 8.333f : 2.778f);
            CHECK(std::abs(horizon - expectedMs) < 0.25f);
            compensated.Add(got, want);
            const TrackingPacket lagging = off.Read(ViewsRead(n));
            plain.Add(lagging, want);

            // Against the path itself (head orientation, which is predicted by the full horizon): no worse than fresh.
            TrackingPacket truth = SampleAt(SampleId(n, 2) + static_cast<int64_t>(kHorizonMs * 1e6), true, true, true);
            truthFresh.Add(want, truth);
            truthCompensated.Add(got, truth);
            truthPlain.Add(lagging, truth);
        }
        INFO("p95 compensated vs fresh: head " << P95(compensated.headDeg) << " deg " << P95(compensated.headMm)
             << " mm, hands " << P95(compensated.handDeg) << " deg " << P95(compensated.handMm) << " mm");
        INFO("p95 off vs fresh: head " << P95(plain.headDeg) << " deg " << P95(plain.headMm) << " mm, hands "
             << P95(plain.handDeg) << " deg " << P95(plain.handMm) << " mm");
        INFO("p95 vs path, head and hands deg: fresh " << P95(truthFresh.headDeg) << " " << P95(truthFresh.handDeg)
             << ", compensated " << P95(truthCompensated.headDeg) << " " << P95(truthCompensated.handDeg) << ", off "
             << P95(truthPlain.headDeg) << " " << P95(truthPlain.handDeg));
        INFO("p50 hands deg vs fresh: compensated " << P50(compensated.handDeg) << " off " << P50(plain.handDeg));
        // What is left is of second order: the old sample's velocity is that of Δ earlier, so the residual is about
        // acceleration * Δ * (horizon + Δ/2), against velocity * Δ without the option. On this path (up to 10 rad/s²)
        // that is a fifth of the lag for rotations; translations are smoother here. The controllers' rotation comes
        // from finite differences of float quaternions a third of a refresh apart; their rounding (and the predictor
        // giving up on tiny steps) makes its tail noisy for fresh and stale alike, so the median is compared there.
        CHECK(P95(compensated.headDeg) < 0.3 * P95(plain.headDeg));
        CHECK(P50(compensated.handDeg) < 0.3 * P50(plain.handDeg));
        CHECK(P95(compensated.headMm) < 0.15 * P95(plain.headMm));
        CHECK(P95(compensated.handMm) < 0.15 * P95(plain.handMm));
        CHECK(P95(compensated.headDeg) < 0.25);
        CHECK(P95(compensated.headMm) < 0.3);
        CHECK(P95(truthCompensated.headDeg) < P95(truthFresh.headDeg) + 0.25);
    }
}

TEST_CASE("Pose age on: fresh reads keep the horizon, the bench sees the one used", "[tracking][pose-age]")
{
    constexpr float kHorizonMs = 30.0f;
    Rig rig(true, kHorizonMs);
    Rig off(false, kHorizonMs);
    rig.Run(0, 40);
    off.Run(0, 40);
    for (int n = 40; n < 200; ++n)
    {
        const bool stale = n % 17 == 0;
        for (int k = 0; k < 3 && !stale; ++k)
        {
            rig.Send(n, k);
            off.Send(n, k);
        }
        float horizon = 0.0f, offHorizon = 0.0f;
        rig.Read(ViewsRead(n), &horizon);
        off.Read(ViewsRead(n), &offHorizon);
        CAPTURE(n);
        CHECK(offHorizon == kHorizonMs);
        if (stale)
        {
            CHECK(std::abs(horizon - (kHorizonMs + 8.333f)) < 0.25f);
        }
        else
        {
            CHECK(horizon >= kHorizonMs);
            CHECK(horizon < kHorizonMs + 0.25f);
        }
    }
    const oxrsys::pose_age::Stats stats = rig.receiver.GetPoseAgeStats(Site::LocateViews);
    CHECK(stats.reads == 200);
    CHECK(stats.warmingUp == 31);
    CHECK(stats.stale == 9); // 51, 68, ..., 187
}

TEST_CASE("Pose age on: a stream that stops is predicted no further than the clamp", "[tracking][pose-age]")
{
    constexpr float kHorizonMs = 30.0f;
    Rig rig(true, kHorizonMs);
    rig.Run(0, 40);
    // The same samples predicted by the clamp's horizon: the rotations reach exactly that far (the positions get half
    // of the horizon and the whole excess, so they are checked against the first clamped read instead).
    Rig reference(false, kHorizonMs + 16.666667f);
    reference.Run(0, 40);
    TrackingPacket first = {};
    for (int n = 40; n < 100; ++n)
    {
        float horizon = 0.0f;
        const TrackingPacket got = rig.Read(ViewsRead(n), &horizon);
        CAPTURE(n, horizon);
        CHECK(horizon <= kHorizonMs + 16.6667f + 1e-3f);
        if (n < 42)
        {
            continue;
        }
        CHECK(std::abs(horizon - (kHorizonMs + 16.666667f)) < 1e-3f);
        const TrackingPacket want = reference.Read(ViewsRead(n));
        CHECK(AngleDeg(Quat(got.headOrientation), Quat(want.headOrientation)) < 1e-3);
        CHECK(AngleDeg(Quat(got.leftControllerRot), Quat(want.leftControllerRot)) < 1e-3);
        if (n == 42)
        {
            first = got;
        }
        CHECK(Mm(Vec(got.headPosition), Vec(first.headPosition)) < 1e-3);
        CHECK(Mm(Vec(got.leftControllerPos), Vec(first.leftControllerPos)) < 1e-3);
        CHECK(Mm(Vec(got.rightControllerPos), Vec(first.rightControllerPos)) < 1e-3);
    }
    CHECK(rig.receiver.GetPoseAgeStats(Site::LocateViews).clamped >= 58);
}

TEST_CASE("Pose age on: a new client's clock is not taken for an old sample", "[tracking][pose-age]")
{
    constexpr float kHorizonMs = 30.0f;
    for (bool reset : {true, false})
    {
        CAPTURE(reset); // a new client (history reset) or a client whose clock jumped 50 s forward
        Rig rig(true, kHorizonMs);
        rig.Run(0, 40);
        if (reset)
        {
            rig.receiver.ResetHistory();
        }
        // The same refreshes on the Mac's clock, ids 50 s later: read - id is 50 s smaller.
        constexpr int kJump = 6000; // refreshes, 50 s at 120 Hz
        for (int n = 40; n < 120; ++n)
        {
            const bool stale = n == 60 || n == 100;
            for (int k = 0; k < 3 && !stale; ++k)
            {
                rig.Send(n + kJump, k);
            }
            float horizon = 0.0f;
            rig.Read(ViewsRead(n), &horizon);
            CAPTURE(n, horizon);
            if (n < 71) // warming up again (n = 60 is stale and adds no sample)
            {
                CHECK(horizon == kHorizonMs);
            }
            else if (stale)
            {
                CHECK(std::abs(horizon - (kHorizonMs + 8.333f)) < 0.25f);
            }
            else
            {
                CHECK(horizon < kHorizonMs + 0.25f);
            }
        }
        CHECK(rig.receiver.GetPoseAgeStats(Site::LocateViews).clockJumps == (reset ? 0u : 1u));
    }
}

// xrWaitFrame reads a few ms before xrLocateViews, often with an older sample. Each call has its own usual age: in a
// window of both, the later reads would all look stale.
TEST_CASE("Pose age on: each reading call has its own usual age", "[tracking][pose-age]")
{
    constexpr float kHorizonMs = 30.0f;
    Rig rig(true, kHorizonMs);
    for (int n = 0; n < 200; ++n)
    {
        rig.Send(n, 0);
        rig.Send(n, 1);
        float waitHorizon = 0.0f, viewsHorizon = 0.0f;
        rig.Read(ViewsRead(n) - 4'000'000, &waitHorizon, Site::WaitFrame);
        rig.Send(n, 2);
        rig.Read(ViewsRead(n), &viewsHorizon, Site::LocateViews);
        CAPTURE(n, waitHorizon, viewsHorizon);
        CHECK(waitHorizon < kHorizonMs + 0.25f);
        CHECK(viewsHorizon < kHorizonMs + 0.25f);
    }
}
