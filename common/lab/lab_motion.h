// VR Lab: the injected movement path and the pose correction. Frozen contract, change only in quest-unity-template.
//
// Header only, C++17 or later. No allocation, no state, no maths library except sqrt, so that the Mac and the Quest
// compute the same bits. Metres, radians, seconds. Quaternions are x, y, z, w. Poses are in the Quest app's room space
// (its appSpace_), y up, -z forward. Linear and angular velocities are in the same room space, as OpenXR defines them.
//
// The path is a function of time, never of a frame number:
//     path time = predicted display time of THIS refresh - time of the PathStart event (lab_records.h)
// always, in the warm-up and in the measured time. Before PathStart it is negative and the path stands still at its
// rest pose. The path then moves during the whole warm-up; measuring starts with a repeat, see MeasureStartPathTimeNs.

#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <initializer_list>

#if defined(__FAST_MATH__)
#error "lab_motion.h needs exact IEEE arithmetic: compile without -ffast-math"
#endif

#pragma STDC FP_CONTRACT OFF // no fused multiply-add: it would change the last bits from compiler to compiler

namespace lab
{

struct Vec3
{
    double x = 0, y = 0, z = 0;
};

struct Quat
{
    double x = 0, y = 0, z = 0, w = 1;
};

struct Pose
{
    Vec3 p;
    Quat q;
};

inline Vec3 Add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 Scale(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 Cross(const Vec3& a, const Vec3& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline Quat Multiply(const Quat& a, const Quat& b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

inline Quat Normalize(const Quat& q)
{
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

inline Vec3 Rotate(const Quat& q, const Vec3& v)
{
    const Vec3 u = {q.x, q.y, q.z};
    const Vec3 t = Scale(Cross(u, v), 2.0);
    return Add(v, Add(Scale(t, q.w), Cross(u, t)));
}

// a x b: first b, then a, as with matrices.
inline Pose Compose(const Pose& a, const Pose& b) { return {Add(a.p, Rotate(a.q, b.p)), Multiply(a.q, b.q)}; }

inline Pose Inverse(const Pose& a)
{
    const Quat q = {-a.q.x, -a.q.y, -a.q.z, a.q.w};
    return {Scale(Rotate(q, a.p), -1.0), q};
}

// to x inverse(from) x pose: carries a pose that is known relative to `from` over to `to`.
inline Pose Rebase(const Pose& to, const Pose& from, const Pose& pose)
{
    const Pose a = {to.p, Normalize(to.q)}, b = {from.p, Normalize(from.q)}, c = {pose.p, Normalize(pose.q)};
    return Compose(a, Compose(Inverse(b), c));
}

// Design section 5.1: S = R x inverse(H) x P, all for the same refresh.
//   R  real headset pose at this refresh's predicted display time
//   H  path's head pose at the SAME predicted display time, not the one the picture was drawn for
//   P  pose the picture was drawn with
// Valid for the head centre and for each eye's P alike. Compute it anew in every refresh, also for a repeated picture.
inline Pose SubmittedPose(const Pose& R, const Pose& H, const Pose& P) { return Rebase(R, H, P); }

// Eye pose that replaces the real one after xrLocateViews: the real eye's place in the head, put on the path's head.
inline Pose InjectedEye(const Pose& H, const Pose& R, const Pose& realEye) { return Rebase(H, R, realEye); }

inline void ToFloats(const Pose& pose, float position[3], float orientation[4])
{
    position[0] = static_cast<float>(pose.p.x);
    position[1] = static_cast<float>(pose.p.y);
    position[2] = static_cast<float>(pose.p.z);
    orientation[0] = static_cast<float>(pose.q.x);
    orientation[1] = static_cast<float>(pose.q.y);
    orientation[2] = static_cast<float>(pose.q.z);
    orientation[3] = static_cast<float>(pose.q.w);
}

// A pose with its velocities.
struct Motion
{
    Pose pose;
    Vec3 linear;  // m/s of pose.p
    Vec3 angular; // rad/s
};

// The movement of something fixed to `body`, for example the aim pose on the grip pose.
inline Motion Attach(const Motion& body, const Pose& offset)
{
    const Vec3 arm = Rotate(body.pose.q, offset.p);
    return {Compose(body.pose, offset), Add(body.linear, Cross(body.angular, arm)), body.angular};
}

// --- End of the injected movement (design section 5.3, rule 3) --------------------------------------------------------
// Judged in the main loop with the headset's CLOCK_BOOTTIME, in nanoseconds. CLOCK_MONOTONIC would be wrong: it stops
// while the headset sleeps, and the movement could go on long after the end time. Never compare this clock with a time
// in the record files.

inline constexpr int kEndClockId = 7; // CLOCK_BOOTTIME; tests/path_digest.cpp compares it with Android's header

// When the order is accepted: CLOCK_BOOTTIME now (ns), the headset's wall clock now and the order's end_s (Unix seconds).
// The app ends as soon as CLOCK_BOOTTIME in ns is not below the result.
inline int64_t EndDeadlineNs(int64_t bootTimeNowNs, int64_t wallNowS, int64_t endS)
{
    return bootTimeNowNs + (endS - wallNowS) * 1000000000;
}

// --- standard-v1 ----------------------------------------------------------------------------------------------------
// paths/standard-v1.json is written from these tables and describes the formulas. Never change them after the baseline:
// a new movement is a new path with a new name.

namespace standard_v1
{

inline constexpr char kName[] = "standard-v1";
// SHA-256 of paths/standard-v1.json. This is the path hash in the order file, the Quest header and the JSON line.
inline constexpr char kSha256[] = "3bd6fa6e570edeace162a5bdc76299500659ca95bacf5daa8614efdc899aa29c";
// Value of Digest(). The app compares it once at start, which proves that this device computes the same path.
inline constexpr uint64_t kDigest = 0xe0b8749d0041a503ull;

inline constexpr int64_t kNsPerMs = 1000000;
inline constexpr int64_t kPeriodNs = 120000 * kNsPerMs;
inline constexpr int64_t kFadeInMs = 2000;

struct Segment
{
    const char* name;
    int64_t startMs;
    int64_t lengthMs;
};
inline constexpr Segment kSegments[] = {
    {"hold", 0, 20000},         {"slow_look", 20000, 20000}, {"fast_turn", 40000, 20000},
    {"side_step", 60000, 30000}, {"carry", 90000, 30000},
};

enum Channel
{
    kHeadYaw,       // degrees about y, around the neck
    kHeadX,         // metres
    kRightHandX,    // metres
    kRightHandRoll, // degrees about the hand's z
    kChannelCount
};

// `count` moves of `moveMs`, one every `stepMs`. The first adds `delta`, the next takes it away again, and so on.
struct MoveTrain
{
    Channel channel;
    int64_t startMs; // from the start of the period
    int64_t moveMs;
    int64_t stepMs;
    int64_t count;
    double delta;
};
inline constexpr MoveTrain kMoves[] = {
    {kHeadYaw, 20500, 2000, 2000, 1, -20.0},      // slow_look: to one side,
    {kHeadYaw, 23000, 2500, 3000, 5, 40.0},       //   40 degrees in 2.5 s,
    {kHeadYaw, 38000, 1500, 1500, 1, -20.0},      //   back to the middle
    {kHeadYaw, 40500, 1500, 1500, 1, -35.0},      // fast_turn
    {kHeadYaw, 42500, 660, 1500, 10, 70.0},       //   70 degrees in 0.66 s
    {kHeadYaw, 57500, 1500, 1500, 1, 35.0},
    {kHeadX, 60500, 1500, 1500, 1, -0.2},         // side_step
    {kHeadX, 62500, 1500, 2000, 12, 0.4},         //   40 cm in 1.5 s
    {kHeadX, 86500, 1500, 1500, 1, 0.2},
    {kRightHandX, 90500, 1500, 1500, 1, -0.2},    // carry
    {kRightHandX, 92500, 750, 1250, 20, 0.4},     //   40 cm in 0.75 s
    {kRightHandX, 117500, 1500, 1500, 1, 0.2},
    {kRightHandRoll, 90500, 1500, 1500, 1, -17.0},
    {kRightHandRoll, 92500, 750, 1250, 20, 34.0}, //   with 34 degrees
    {kRightHandRoll, 117500, 1500, 1500, 1, 17.0},
    {kHeadYaw, 90500, 2500, 2500, 1, -10.0},      //   head slow: 20 degrees in 5 s
    {kHeadYaw, 93500, 5000, 5500, 4, 20.0},
    {kHeadYaw, 115500, 2500, 2500, 1, 10.0},
};

// Drift and tremor run through the whole path: sums of sines with a whole number of cycles in the period.
inline constexpr int kSinesPerBand = 3;
inline constexpr int64_t kDriftCycles[kSinesPerBand] = {29, 47, 71};     // 0.24, 0.39, 0.59 Hz
inline constexpr int64_t kTremorCycles[kSinesPerBand] = {787, 947, 1123}; // 6.6, 7.9, 9.4 Hz

// Size of drift and tremor: root mean square of the length of the 3D vector. Metres and degrees.
struct Sway
{
    double driftMetres, tremorMetres, driftDegrees, tremorDegrees;
};
inline constexpr Sway kHeadSway = {0.002, 0.000066, 0.4, 0.0};
inline constexpr Sway kHandSway = {0.002, 0.000066, 0.5, 0.03};

inline constexpr Vec3 kNeck = {0.0, 1.48, 0.08};         // the head turns about this point
inline constexpr Vec3 kNeckToHead = {0.0, 0.12, -0.08};  // head centre (middle between the eyes), in the head's axes
inline constexpr Vec3 kLeftHand = {-0.12, 1.25, -0.38};  // grip poses
inline constexpr Vec3 kRightHand = {0.12, 1.25, -0.38};
// Aim pose on the grip pose: 45 degrees down about x. No figure depends on it.
inline constexpr Pose kAimOnGrip = {{0.0, 0.0, 0.0}, {-0.3826834323650898, 0.0, 0.0, 0.9238795325112867}};

struct State
{
    Motion head;      // head centre
    Motion leftHand;  // grip
    Motion rightHand; // grip. This is "the hand" of the records
};

namespace detail
{

inline constexpr double kTwoPi = 6.283185307179586;
inline constexpr double kRadiansPerDegree = 0.017453292519943295;
inline constexpr double kSineAmplitude = 0.4714045207910317; // sqrt(2 / (3 sines * 3 axes)), gives the rms above

struct Value
{
    double value = 0, rate = 0; // rate per second
};

struct SinCos
{
    double s, c;
};

// |x| <= pi/4. Taylor series, error below 1e-16.
inline SinCos SmallSinCos(double x)
{
    const double y = x * x;
    const double s =
        x * (1 - y / 6 * (1 - y / 20 * (1 - y / 42 * (1 - y / 72 * (1 - y / 110 * (1 - y / 156 * (1 - y / 210)))))));
    const double c =
        1 - y / 2 * (1 - y / 12 * (1 - y / 30 * (1 - y / 56 * (1 - y / 90 * (1 - y / 132 * (1 - y / 182 * (1 - y / 240)))))));
    return {s, c};
}

// turns >= 0, small.
inline SinCos SinCosOfTurns(double turns)
{
    const int64_t quarter = static_cast<int64_t>(turns * 4 + 0.5);
    const SinCos r = SmallSinCos((turns - static_cast<double>(quarter) * 0.25) * kTwoPi);
    switch (quarter & 3)
    {
    case 0: return {r.s, r.c};
    case 1: return {r.c, -r.s};
    case 2: return {-r.s, -r.c};
    default: return {-r.c, r.s};
    }
}

// Minimum-jerk step from 0 to 1 while u goes from 0 to 1: no jump in speed or acceleration at either end.
inline double Step(double u) { return u * u * u * (10 + u * (-15 + u * 6)); }
inline double StepRate(double u) { return 30 * u * u * (1 - u) * (1 - u); }

inline Value Move(Channel channel, int64_t inPeriodNs)
{
    Value out;
    for (const MoveTrain& train : kMoves)
    {
        const int64_t t = inPeriodNs - train.startMs * kNsPerMs;
        if (train.channel != channel || t < 0)
        {
            continue;
        }
        const int64_t index = t / (train.stepMs * kNsPerMs);
        if (index >= train.count)
        {
            out.value += (train.count & 1) ? train.delta : 0.0;
            continue;
        }
        const double from = (index & 1) ? train.delta : 0.0;
        const double delta = (index & 1) ? -train.delta : train.delta;
        const int64_t inMove = t - index * train.stepMs * kNsPerMs;
        const int64_t length = train.moveMs * kNsPerMs;
        if (inMove >= length)
        {
            out.value += from + delta;
            continue;
        }
        const double u = static_cast<double>(inMove) / static_cast<double>(length);
        out.value += from + delta * Step(u);
        out.rate += delta * StepRate(u) / (static_cast<double>(train.moveMs) / 1000.0);
    }
    return out;
}

// Channel numbers: 6 per body (head 0, left hand 6, right hand 12), position x y z, then pitch yaw roll.
inline Value SwayAxis(int channel, double drift, double tremor, int64_t inPeriodNs, const Value& fade)
{
    Value sum;
    for (int band = 0; band < 2; ++band)
    {
        const double amplitude = (band == 0 ? drift : tremor) * kSineAmplitude;
        for (int i = 0; i < kSinesPerBand; ++i)
        {
            const int64_t cycles = band == 0 ? kDriftCycles[i] : kTremorCycles[i];
            const int sine = band * kSinesPerBand + i;
            const int phase = (37 + 173 * channel + 389 * sine + 61 * channel * sine) % 997;
            const double turns =
                static_cast<double>((cycles * inPeriodNs) % kPeriodNs) / static_cast<double>(kPeriodNs) +
                static_cast<double>(phase) / 997.0;
            const SinCos r = SinCosOfTurns(turns);
            sum.value += amplitude * r.s;
            sum.rate += amplitude * r.c * (kTwoPi * static_cast<double>(cycles) / 120.0);
        }
    }
    return {sum.value * fade.value, sum.rate * fade.value + sum.value * fade.rate};
}

// Yaw about y, then pitch about x, then roll about z (q = yaw x pitch x roll). Degrees in, below 90.
inline void Rotation(const Value& pitch, const Value& yaw, const Value& roll, Quat& q, Vec3& angular)
{
    const double k = kRadiansPerDegree;
    const SinCos p = SmallSinCos(pitch.value * k * 0.5);
    const SinCos y = SmallSinCos(yaw.value * k * 0.5);
    const SinCos r = SmallSinCos(roll.value * k * 0.5);
    const Quat qy = {0, y.s, 0, y.c};
    const Quat qyp = Multiply(qy, {p.s, 0, 0, p.c});
    q = Multiply(qyp, {0, 0, r.s, r.c});
    angular = Add({0, yaw.rate * k, 0}, Add(Rotate(qy, {pitch.rate * k, 0, 0}), Rotate(qyp, {0, 0, roll.rate * k})));
}

inline Motion Body(int firstChannel, const Sway& sway, const Vec3& pivot, const Vec3& arm, const Value& moveX,
                   const Value& moveYaw, const Value& moveRoll, int64_t inPeriodNs, const Value& fade)
{
    Value v[6];
    for (int i = 0; i < 6; ++i)
    {
        v[i] = SwayAxis(firstChannel + i, i < 3 ? sway.driftMetres : sway.driftDegrees,
                        i < 3 ? sway.tremorMetres : sway.tremorDegrees, inPeriodNs, fade);
    }
    const Value yaw = {moveYaw.value + v[4].value, moveYaw.rate + v[4].rate};
    const Value roll = {moveRoll.value + v[5].value, moveRoll.rate + v[5].rate};
    Motion pivotMotion;
    pivotMotion.pose.p = Add(pivot, {moveX.value + v[0].value, v[1].value, v[2].value});
    pivotMotion.linear = {moveX.rate + v[0].rate, v[1].rate, v[2].rate};
    Rotation(v[3], yaw, roll, pivotMotion.pose.q, pivotMotion.angular);
    return Attach(pivotMotion, {arm, {}});
}

} // namespace detail

// The path at a path time in nanoseconds. Pure function.
inline State Evaluate(int64_t pathTimeNs)
{
    using namespace detail;
    const int64_t t = pathTimeNs < 0 ? 0 : pathTimeNs;
    const int64_t inPeriod = t % kPeriodNs;
    // Drift and tremor grow from nothing in the first 2 s of the FIRST period, so that the start has no jump in speed.
    Value fade = {1.0, 0.0};
    if (t < kFadeInMs * kNsPerMs)
    {
        const double u = static_cast<double>(t) / static_cast<double>(kFadeInMs * kNsPerMs);
        fade = {Step(u), StepRate(u) / (static_cast<double>(kFadeInMs) / 1000.0)};
    }
    const Value none;
    State state;
    state.head = Body(0, kHeadSway, kNeck, kNeckToHead, Move(kHeadX, inPeriod), Move(kHeadYaw, inPeriod), none,
                      inPeriod, fade);
    state.leftHand = Body(6, kHandSway, kLeftHand, {}, none, none, none, inPeriod, fade);
    state.rightHand = Body(12, kHandSway, kRightHand, {}, Move(kRightHandX, inPeriod), none,
                           Move(kRightHandRoll, inPeriod), inPeriod, fade);
    return state;
}

// Earliest path time of the MeasureStart event: a whole number of periods, at least one, and not before warmupS seconds
// of path. MeasureStart is the first refresh whose path time is not below this.
inline int64_t MeasureStartPathTimeNs(int64_t warmupS)
{
    const int64_t periodS = kPeriodNs / 1000000000;
    const int64_t periods = (warmupS + periodS - 1) / periodS;
    return (periods < 1 ? 1 : periods) * kPeriodNs;
}

// Index into kSegments, or -1 before the start.
inline int SegmentAt(int64_t pathTimeNs)
{
    if (pathTimeNs < 0)
    {
        return -1;
    }
    const int64_t ms = (pathTimeNs % kPeriodNs) / kNsPerMs;
    int index = 0;
    while (ms >= kSegments[index].startMs + kSegments[index].lengthMs)
    {
        ++index;
    }
    return index;
}

// FNV-1a over the 32-bit floats of 1200 states across one and a bit periods. Takes a few milliseconds.
inline uint64_t Digest()
{
    uint64_t hash = 14695981039346656037ull;
    const auto add = [&hash](double number) {
        const float value = static_cast<float>(number);
        uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        for (int i = 0; i < 4; ++i)
        {
            hash = (hash ^ ((bits >> (8 * i)) & 0xff)) * 1099511628211ull;
        }
    };
    for (int64_t i = 0; i < 1200; ++i)
    {
        const State state = Evaluate(i * 101234567);
        for (const Motion* m : {&state.head, &state.leftHand, &state.rightHand})
        {
            for (const double number : {m->pose.p.x, m->pose.p.y, m->pose.p.z, m->pose.q.x, m->pose.q.y, m->pose.q.z,
                                        m->pose.q.w, m->linear.x, m->linear.y, m->linear.z, m->angular.x, m->angular.y,
                                        m->angular.z})
            {
                add(number);
            }
        }
    }
    return hash;
}

} // namespace standard_v1
} // namespace lab

#pragma STDC FP_CONTRACT DEFAULT
