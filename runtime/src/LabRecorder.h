// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <lab/lab_records.h>
#include <openxr/openxr.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

// Records for measuring the stream from outside: which tracking sample each submitted frame was drawn with, and when
// the frame passed each stage. Written only when OXRSYS_LAB_DIR names a folder. Layouts: common/lab/lab_records.h.
// The functions here that a frame passes through take no lock, allocate nothing and do not log; Start, Stop and AddEvent
// do. Outside them, the session looks up the layer's space once per frame, which takes the lock of the handle table.
namespace oxrsys::lab_records
{

// The tracking sample that a pose came from. id 0: not known.
struct SampleInfo
{
    int64_t id = 0;
    int64_t packetReceivedNs = 0;
    int64_t poseReadNs = 0;
    float horizonMs = -1.0f;
    uint32_t reserved = 0;
};

// Views as xrLocateViews returned them.
struct LocatedViews
{
    int64_t displayTime = 0;
    uint64_t space = 0;
    SampleInfo sample;
    XrPosef eyes[2] = {};
    XrPosef head = {}; // room space
};

// The right grip pose as the app got it.
struct LocatedHand
{
    int64_t displayTime = 0;
    int64_t sampleId = 0;
    XrPosef pose = {}; // room space
    uint32_t reserved = 0;
};

// One value that any thread may replace and any thread may copy. A copy is whole or is refused.
template <typename T>
class SharedSlot
{
    static_assert(std::is_trivially_copyable_v<T>);

public:
    // False when another thread is writing the slot; the value is then lost.
    bool Store(uint64_t number, const T& value)
    {
        uint32_t version = version_.load(std::memory_order_relaxed);
        if ((version & 1) != 0 || !version_.compare_exchange_strong(version, version + 1, std::memory_order_acquire))
        {
            return false;
        }
        std::atomic_thread_fence(std::memory_order_release);
        std::array<uint64_t, kWords> words = {};
        std::memcpy(words.data(), &value, sizeof(T));
        for (size_t i = 0; i < kWords; ++i)
        {
            words_[i].store(words[i], std::memory_order_relaxed);
        }
        number_.store(number, std::memory_order_relaxed);
        version_.store(version + 2, std::memory_order_release);
        return true;
    }

    // False when the slot holds no value with this number, or is being written.
    bool Load(uint64_t number, T& value) const
    {
        const uint32_t version = version_.load(std::memory_order_acquire);
        if (version == 0 || (version & 1) != 0 || number_.load(std::memory_order_relaxed) != number)
        {
            return false;
        }
        std::array<uint64_t, kWords> words;
        for (size_t i = 0; i < kWords; ++i)
        {
            words[i] = words_[i].load(std::memory_order_relaxed);
        }
        std::atomic_thread_fence(std::memory_order_acquire);
        if (version_.load(std::memory_order_relaxed) != version)
        {
            return false;
        }
        std::memcpy(&value, words.data(), sizeof(T));
        return true;
    }

private:
    static constexpr size_t kWords = (sizeof(T) + sizeof(uint64_t) - 1) / sizeof(uint64_t);
    std::atomic<uint32_t> version_{0}; // odd while being written
    std::atomic<uint64_t> number_{0};
    std::array<std::atomic<uint64_t>, kWords> words_ = {};
};

// The last N values.
template <typename T, size_t N>
class SharedRing
{
public:
    static constexpr size_t kSize = N;

    void Push(const T& value)
    {
        const uint64_t number = next_.fetch_add(1, std::memory_order_acq_rel);
        slots_[number % N].Store(number, value);
    }

    // Calls visit(value), newest first, until it returns false.
    template <typename Visit>
    void VisitNewestFirst(Visit visit) const
    {
        const uint64_t end = next_.load(std::memory_order_acquire);
        T value;
        for (uint64_t back = 1; back <= N && back <= end; ++back)
        {
            if (slots_[(end - back) % N].Load(end - back, value) && !visit(value))
            {
                return;
            }
        }
    }

private:
    std::atomic<uint64_t> next_{0};
    std::array<SharedSlot<T>, N> slots_;
};

// What the app was given lately. An app may already ask for the poses of the next frame before it submits this one.
struct PoseHistory
{
    SharedRing<LocatedViews, 64> views;
    SharedRing<LocatedHand, 64> hands;
};

// Largest difference, in metres and per quaternion number, between a pose that xrLocateViews returned and the same
// pose in the submitted layer. Engines convert the pose to their own axes and back; the test of this limit does that.
inline constexpr float kPoseTolerance = 1e-5f;

bool SamePose(const XrPosef& a, const XrPosef& b);

struct DrawnSample
{
    ::lab::SampleMatch match = ::lab::SampleMatch::Unmatched;
    SampleInfo sample;       // all unknown unless match is Exact or TieBroken
    int timesLocated = 0;    // xrLocateViews calls for the submitted displayTime, whatever pose they gave
    bool hasHead = false;
    XrPosef head = {};       // head pose of the newest match, room space
};

// Which sample the submitted eye poses were drawn with. The poses decide; displayTime only chooses between several
// samples that all had these poses.
DrawnSample FindDrawnSample(const PoseHistory& history, const XrPosef submittedEyes[2], uint64_t space,
                            int64_t displayTime);

// The hand pose that the app was given last for this displayTime. False when there is none.
bool FindHand(const PoseHistory& history, int64_t displayTime, LocatedHand& hand);

::lab::PoseF ToRecord(const XrPosef& pose);
// Middle between the eyes with the left eye's orientation.
XrPosef HeadCentre(const XrPosef eyes[2]);

enum class Stamp
{
    EncodeStart,
    CopyDone,
    EncodeDone,
    FirstWrite,
    LastWrite,
    Count,
};

// The record files of this process. The frame functions never wait: a record without a free place is lost, which
// leaves a gap in `seq`.
class Recorder
{
public:
    static constexpr size_t kFrames = 1024; // over 10 s at 90 Hz
    static constexpr size_t kEvents = 64;

    static Recorder& Get();

    // One pair per session. The first Start opens the files named by OXRSYS_LAB_DIR; a later session with the same
    // folder goes on in the same files. The last Stop writes everything and ends the writer thread.
    void Start(const char* commit);
    void Stop();
    bool Recording() const { return recording_.load(std::memory_order_acquire); }

    // Takes a place for one frame and returns its token, or 0 when nothing is recorded. Only the thread that submits
    // frames calls this. All later calls accept 0 and tokens whose record is already written, and then do nothing.
    uint64_t BeginFrame(const ::lab::MacFrame& frame);
    void SetStamp(uint64_t token, Stamp stamp, int64_t timeNs);
    void SetEncoded(uint64_t token, uint32_t bytes, bool keyframe);
    // The first outcome counts. Call it after the last stamp.
    void Finish(uint64_t token, ::lab::FrameOutcome outcome);

    // Rare, so this one takes a lock, which the writer thread holds only to copy waiting events.
    // A Connected event also writes the LOCAL origin in use, if there is one: a reconnect that the session does not
    // see, between two frames or while the app submits none, keeps the old origin, and the records must say so.
    void AddEvent(::lab::EventType type, int64_t timeNs, int64_t value = 0, const ::lab::PoseF& pose = {});
    // The LOCAL origin in use, or none while the next streamed pose will set it. Writes a LocalOrigin event for an origin.
    void SetLocalOrigin(const std::optional<::lab::PoseF>& origin, int64_t timeNs);

private:
    static constexpr uint8_t kOpen = 0xff;

    struct Slot
    {
        std::atomic<uint64_t> token{0}; // 0: free
        std::atomic<uint32_t> users{0}; // threads that are adding a value right now
        std::atomic<uint8_t> outcome{kOpen};
        std::atomic<uint8_t> keyframe{0};
        std::atomic<uint32_t> bytes{0};
        std::array<std::atomic<int64_t>, static_cast<size_t>(Stamp::Count)> stamps = {};
        ::lab::MacFrame frame;
    };

    Recorder() = default;

    void AddEventLocked(::lab::EventType type, int64_t timeNs, int64_t value, const ::lab::PoseF& pose);
    bool OpenFiles(const std::string& folder, const char* commit);
    void CloseFiles();
    void WriterThread();
    void WriteReady(bool all);
    bool WriteAll(int& file, const void* data, size_t size);
    template <typename Change>
    void ChangeSlot(uint64_t token, Change change);

    std::atomic<bool> recording_{false};
    std::unique_ptr<Slot[]> slots_; // made once, never freed: late callbacks may still look at a slot
    std::atomic<uint64_t> nextToken_{1};
    uint64_t firstToken_ = 1; // of this pair of files
    uint64_t nextWritten_ = 1;

    std::mutex eventMutex_;
    std::vector<::lab::Event> events_;
    uint32_t nextEvent_ = 0;
    std::optional<::lab::PoseF> localOrigin_; // kept also while nothing is recorded

    std::mutex sessionMutex_;
    int sessions_ = 0;
    std::string folder_;
    int frameFile_ = -1;
    int eventFile_ = -1;
    std::vector<::lab::MacFrame> frameBatch_;
    std::vector<::lab::Event> eventBatch_;

    std::thread writer_;
    std::mutex writerMutex_;
    std::condition_variable writerCv_;
    bool stopWriter_ = false;
};

} // namespace oxrsys::lab_records
