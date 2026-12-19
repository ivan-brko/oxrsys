// SPDX-License-Identifier: MPL-2.0

#include "LabRecorder.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>

#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>

namespace oxrsys::lab_records
{

namespace
{

constexpr auto kWriteInterval = std::chrono::seconds(1);
constexpr int64_t kLateValueWaitNs = 1'000'000'000;

int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool IsRunId(const std::string& name)
{
    const auto isAlphanumeric = [](char c) {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9');
    };
    return !name.empty() && name.size() <= 47 && isAlphanumeric(name[0]) &&
           std::all_of(name.begin(), name.end(), [&](char c) {
               return isAlphanumeric(c) || c == '.' || c == '_' || c == '-';
           });
}

::lab::FileHeader MakeHeader(::lab::RecordKind kind, uint32_t recordSize, const std::string& runId, const char* commit)
{
    ::lab::FileHeader header;
    header.record_kind = kind;
    header.header_size = sizeof(header);
    header.record_size = recordSize;
    runId.copy(header.run_id, sizeof(header.run_id) - 1);
    std::strncpy(header.commit, commit, sizeof(header.commit) - 1);
    std::strncpy(header.app_id, "oxrsys-runtime", sizeof(header.app_id) - 1);
    return header;
}

bool Near(float a, float b)
{
    return std::fabs(a - b) <= kPoseTolerance;
}

} // namespace

bool SamePose(const XrPosef& a, const XrPosef& b)
{
    const XrQuaternionf& p = a.orientation;
    const XrQuaternionf& q = b.orientation;
    // q and -q are the same rotation.
    const float sign = p.x * q.x + p.y * q.y + p.z * q.z + p.w * q.w < 0.0f ? -1.0f : 1.0f;
    return Near(a.position.x, b.position.x) && Near(a.position.y, b.position.y) &&
           Near(a.position.z, b.position.z) && Near(p.x, sign * q.x) && Near(p.y, sign * q.y) &&
           Near(p.z, sign * q.z) && Near(p.w, sign * q.w);
}

DrawnSample FindDrawnSample(const PoseHistory& history, const XrPosef submittedEyes[2], uint64_t space,
                            int64_t displayTime)
{
    // Samples that had these poses, and those of them that were given out for this displayTime.
    struct Candidates
    {
        SampleInfo newest;
        bool any = false;
        bool several = false;

        void Add(const SampleInfo& sample)
        {
            several = several || (any && sample.id != newest.id);
            if (!any)
            {
                newest = sample;
                any = true;
            }
        }
    } all, sameTime;

    DrawnSample result;
    history.views.VisitNewestFirst([&](const LocatedViews& views) {
        result.timesLocated += views.displayTime == displayTime ? 1 : 0;
        if (views.space != space || !SamePose(views.eyes[0], submittedEyes[0]) ||
            !SamePose(views.eyes[1], submittedEyes[1]))
        {
            return true;
        }
        if (!all.any)
        {
            result.hasHead = true;
            result.head = views.head;
        }
        all.Add(views.sample);
        if (views.displayTime == displayTime)
        {
            sameTime.Add(views.sample);
        }
        return true;
    });

    if (!all.any)
    {
        return result;
    }
    const Candidates& chosen = all.several ? sameTime : all;
    if (!chosen.any || chosen.several)
    {
        result.match = ::lab::SampleMatch::Ambiguous;
        return result;
    }
    if (chosen.newest.id == 0)
    {
        result.match = ::lab::SampleMatch::Unknown;
        return result;
    }
    result.match = all.several ? ::lab::SampleMatch::TieBroken : ::lab::SampleMatch::Exact;
    result.sample = chosen.newest;
    return result;
}

bool FindHand(const PoseHistory& history, int64_t displayTime, LocatedHand& hand)
{
    bool found = false;
    history.hands.VisitNewestFirst([&](const LocatedHand& given) {
        if (given.displayTime != displayTime)
        {
            return true;
        }
        hand = given;
        found = true;
        return false;
    });
    return found;
}

::lab::PoseF ToRecord(const XrPosef& pose)
{
    return {{pose.position.x, pose.position.y, pose.position.z},
            {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}};
}

XrPosef HeadCentre(const XrPosef eyes[2])
{
    XrPosef head = eyes[0];
    head.position.x = (eyes[0].position.x + eyes[1].position.x) * 0.5f;
    head.position.y = (eyes[0].position.y + eyes[1].position.y) * 0.5f;
    head.position.z = (eyes[0].position.z + eyes[1].position.z) * 0.5f;
    return head;
}

Recorder& Recorder::Get()
{
    static Recorder* recorder = new Recorder();
    return *recorder;
}

void Recorder::Start(const char* commit)
{
    std::lock_guard<std::mutex> lock(sessionMutex_);
    if (sessions_++ > 0)
    {
        return;
    }
    const char* folder = std::getenv("OXRSYS_LAB_DIR");
    if (folder == nullptr || folder[0] == '\0')
    {
        return;
    }
    if (folder_ != folder && !OpenFiles(folder, commit))
    {
        return;
    }
    if (frameFile_ < 0 || eventFile_ < 0)
    {
        return; // an earlier write to this folder failed
    }
    stopWriter_ = false;
    recording_.store(true, std::memory_order_release);
    writer_ = std::thread(&Recorder::WriterThread, this);
}

void Recorder::Stop()
{
    std::lock_guard<std::mutex> lock(sessionMutex_);
    if (sessions_ == 0 || --sessions_ > 0 || !writer_.joinable())
    {
        return;
    }
    recording_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> writerLock(writerMutex_);
        stopWriter_ = true;
    }
    writerCv_.notify_all();
    writer_.join();
}

bool Recorder::OpenFiles(const std::string& folder, const char* commit)
{
    const auto refuse = [&](const char* reason) {
        spdlog::error("LabRecorder: no records, OXRSYS_LAB_DIR \"{}\" {}", folder, reason);
        CloseFiles();
        return false;
    };
    CloseFiles();

    std::filesystem::path path(folder);
    if (!path.has_filename())
    {
        path = path.parent_path(); // a slash at the end
    }
    const std::string runId = path.filename().string();
    std::error_code error;
    if (!path.is_absolute() || !std::filesystem::is_directory(path, error))
    {
        return refuse("is not an absolute path of an existing folder");
    }
    if (!IsRunId(runId))
    {
        return refuse("does not end in a run id");
    }

    const std::string framePath = (path / "mac-frames.labrec").string();
    const std::string eventPath = (path / "mac-events.labrec").string();
    constexpr int kFlags = O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC;
    if (std::filesystem::exists(std::filesystem::symlink_status(eventPath, error)))
    {
        return refuse("already has records");
    }
    frameFile_ = open(framePath.c_str(), kFlags, 0644);
    if (frameFile_ < 0)
    {
        return refuse(errno == EEXIST ? "already has records" : "cannot be written");
    }
    eventFile_ = open(eventPath.c_str(), kFlags, 0644);
    const auto frameHeader = MakeHeader(::lab::RecordKind::MacFrame, sizeof(::lab::MacFrame), runId, commit);
    const auto eventHeader = MakeHeader(::lab::RecordKind::Event, sizeof(::lab::Event), runId, commit);
    if (eventFile_ < 0 || !WriteAll(frameFile_, &frameHeader, sizeof(frameHeader)) ||
        !WriteAll(eventFile_, &eventHeader, sizeof(eventHeader)))
    {
        return refuse("cannot be written");
    }

    if (slots_ == nullptr)
    {
        slots_ = std::make_unique<Slot[]>(kFrames);
    }
    for (size_t i = 0; i < kFrames; ++i)
    {
        slots_[i].token.store(0); // left over from a frame that came while the last session stopped
    }
    frameBatch_.reserve(kFrames);
    eventBatch_.reserve(kEvents);
    folder_ = folder;
    firstToken_ = nextWritten_ = nextToken_.load();
    {
        std::lock_guard<std::mutex> lock(eventMutex_);
        events_.clear();
        events_.reserve(kEvents);
        nextEvent_ = 0;
    }
    spdlog::info("LabRecorder: writing records of run {} to {}", runId, folder);
    return true;
}

void Recorder::CloseFiles()
{
    for (int* file : {&frameFile_, &eventFile_})
    {
        if (*file >= 0)
        {
            close(*file);
            *file = -1;
        }
    }
    folder_.clear();
}

uint64_t Recorder::BeginFrame(const ::lab::MacFrame& frame)
{
    if (!Recording())
    {
        return 0;
    }
    const uint64_t token = nextToken_.load(std::memory_order_relaxed);
    Slot& slot = slots_[token % kFrames];
    const bool free = slot.token.load(std::memory_order_acquire) == 0;
    if (free)
    {
        slot.frame = frame;
        slot.outcome.store(kOpen, std::memory_order_relaxed);
        slot.keyframe.store(0, std::memory_order_relaxed);
        slot.bytes.store(0, std::memory_order_relaxed);
        for (auto& stamp : slot.stamps)
        {
            stamp.store(0, std::memory_order_relaxed);
        }
        slot.token.store(token);
    }
    // Only now may the writer look at this token. A slot without it then means a lost record.
    nextToken_.store(token + 1, std::memory_order_release);
    return free ? token : 0;
}

template <typename Change>
void Recorder::ChangeSlot(uint64_t token, Change change)
{
    if (token == 0)
    {
        return;
    }
    Slot& slot = slots_[token % kFrames];
    // Sequentially consistent with the writer, which first takes the token away and then waits for users.
    slot.users.fetch_add(1);
    if (slot.token.load() == token)
    {
        change(slot);
    }
    slot.users.fetch_sub(1);
}

void Recorder::SetStamp(uint64_t token, Stamp stamp, int64_t timeNs)
{
    ChangeSlot(token, [&](Slot& slot) {
        slot.stamps[static_cast<size_t>(stamp)].store(timeNs, std::memory_order_relaxed);
    });
}

void Recorder::SetEncoded(uint64_t token, uint32_t bytes, bool keyframe)
{
    ChangeSlot(token, [&](Slot& slot) {
        slot.bytes.store(bytes, std::memory_order_relaxed);
        slot.keyframe.store(keyframe ? 1 : 0, std::memory_order_relaxed);
    });
}

void Recorder::Finish(uint64_t token, ::lab::FrameOutcome outcome)
{
    ChangeSlot(token, [&](Slot& slot) {
        uint8_t open = kOpen;
        slot.outcome.compare_exchange_strong(open, static_cast<uint8_t>(outcome), std::memory_order_release,
                                             std::memory_order_relaxed);
    });
}

void Recorder::AddEvent(::lab::EventType type, int64_t timeNs, int64_t value, const ::lab::PoseF& pose)
{
    std::lock_guard<std::mutex> lock(eventMutex_);
    AddEventLocked(type, timeNs, value, pose);
    if (type == ::lab::EventType::Connected && localOrigin_)
    {
        AddEventLocked(::lab::EventType::LocalOrigin, timeNs, 0, *localOrigin_);
    }
}

void Recorder::SetLocalOrigin(const std::optional<::lab::PoseF>& origin, int64_t timeNs)
{
    std::lock_guard<std::mutex> lock(eventMutex_);
    localOrigin_ = origin;
    if (origin)
    {
        AddEventLocked(::lab::EventType::LocalOrigin, timeNs, 0, *origin);
    }
}

void Recorder::AddEventLocked(::lab::EventType type, int64_t timeNs, int64_t value, const ::lab::PoseF& pose)
{
    if (!Recording())
    {
        return;
    }
    ::lab::Event event;
    event.time_ns = timeNs;
    event.value = value;
    event.pose = pose;
    event.type = type;
    event.seq = nextEvent_++;
    if (events_.size() < kEvents)
    {
        events_.push_back(event);
    }
}

void Recorder::WriterThread()
{
    pthread_setname_np("oxrsys-lab-records");
    pthread_set_qos_class_self_np(QOS_CLASS_UTILITY, 0);
    bool stop = false;
    while (!stop)
    {
        {
            std::unique_lock<std::mutex> lock(writerMutex_);
            stop = writerCv_.wait_for(lock, kWriteInterval, [this] { return stopWriter_; });
        }
        WriteReady(stop);
    }
}

void Recorder::WriteReady(bool all)
{
    frameBatch_.clear();
    const uint64_t end = nextToken_.load(std::memory_order_acquire);
    const int64_t now = NowNs();
    for (; nextWritten_ < end && frameBatch_.size() < kFrames; ++nextWritten_)
    {
        Slot& slot = slots_[nextWritten_ % kFrames];
        if (slot.token.load() != nextWritten_)
        {
            continue; // lost: its place was taken
        }
        if (!all && slot.outcome.load(std::memory_order_acquire) == kOpen &&
            now - slot.frame.submitted_ns < kLateValueWaitNs)
        {
            break; // records are written in the order of seq
        }
        // Not 0 yet, so that BeginFrame does not take the slot, and not a token that a late caller could hold.
        slot.token.store(UINT64_MAX);
        while (slot.users.load() != 0)
        {
            std::this_thread::yield();
        }
        ::lab::MacFrame record = slot.frame;
        const uint8_t outcome = slot.outcome.load(std::memory_order_acquire);
        record.outcome = outcome == kOpen ? ::lab::FrameOutcome::Unknown : static_cast<::lab::FrameOutcome>(outcome);
        record.keyframe = slot.keyframe.load(std::memory_order_relaxed);
        record.bytes = slot.bytes.load(std::memory_order_relaxed);
        const auto stamp = [&](Stamp which) {
            return slot.stamps[static_cast<size_t>(which)].load(std::memory_order_relaxed);
        };
        record.encode_start_ns = stamp(Stamp::EncodeStart);
        record.copy_done_ns = stamp(Stamp::CopyDone);
        record.encode_done_ns = stamp(Stamp::EncodeDone);
        record.first_write_ns = stamp(Stamp::FirstWrite);
        record.last_write_ns = stamp(Stamp::LastWrite);
        record.seq = static_cast<uint32_t>(nextWritten_ - firstToken_);
        frameBatch_.push_back(record);
        slot.token.store(0, std::memory_order_release);
    }
    {
        std::lock_guard<std::mutex> lock(eventMutex_);
        eventBatch_.swap(events_); // both were reserved to the full size
        events_.clear();
    }
    const bool written =
        WriteAll(frameFile_, frameBatch_.data(), frameBatch_.size() * sizeof(::lab::MacFrame)) &&
        WriteAll(eventFile_, eventBatch_.data(), eventBatch_.size() * sizeof(::lab::Event));
    eventBatch_.clear();
    if (!written && recording_.exchange(false))
    {
        spdlog::error("LabRecorder: writing to {} failed, recording ends here", folder_);
    }
}

bool Recorder::WriteAll(int& file, const void* data, size_t size)
{
    const auto* bytes = static_cast<const char*>(data);
    while (size > 0 && file >= 0)
    {
        const ssize_t written = write(file, bytes, size);
        if (written < 0 && errno == EINTR)
        {
            continue;
        }
        if (written <= 0)
        {
            close(file);
            file = -1;
            return false;
        }
        bytes += written;
        size -= static_cast<size_t>(written);
    }
    return file >= 0;
}

} // namespace oxrsys::lab_records
