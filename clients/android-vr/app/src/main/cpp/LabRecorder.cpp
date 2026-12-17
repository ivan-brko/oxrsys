// SPDX-License-Identifier: MPL-2.0

#include "LabRecorder.h"

#include <android/log.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <pthread.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#define LOG_TAG "OXRSys-Lab"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace lab
{

namespace
{

#ifndef OXRSYS_LAB_WRITE_PERIOD_MS // the tests run faster than a headset
#define OXRSYS_LAB_WRITE_PERIOD_MS 1000
#endif
constexpr int64_t kWaitForDecoderNs = 1000000000;
constexpr const char* kFileNames[] = {"quest-samples.labrec", "quest-frames.labrec", "quest-intervals.labrec",
                                      "quest-events.labrec"};

int64_t SteadyClockNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Like mkdir -p for the last two folders of the path: lab/<run id>.
bool MakeFolder(const std::string& folder)
{
    const std::string parent = folder.substr(0, folder.rfind('/'));
    return (mkdir(parent.c_str(), 0770) == 0 || errno == EEXIST) &&
           (mkdir(folder.c_str(), 0770) == 0 || errno == EEXIST);
}

} // namespace

PieceBits ClassifyPiece(const uint8_t* data, size_t size, bool h264)
{
    size_t start = 0;
    while (start < size && start < 3 && data[start] == 0)
    {
        ++start;
    }
    if (start < 2 || start + 1 >= size || data[start] != 1)
    {
        return kPieceOther;
    }
    const uint8_t header = data[start + 1];
    if (h264)
    {
        const int type = header & 0x1F;
        return type == 7 || type == 8 ? kPieceParameters
             : type == 5              ? kPieceKeyPicture
             : type >= 1 && type <= 4 ? kPiecePicture
                                      : kPieceOther;
    }
    const int type = (header >> 1) & 0x3F;
    return type >= 32 && type <= 34 ? kPieceParameters
         : type == 19 || type == 20 ? kPieceKeyPicture
         : type < 32                ? kPiecePicture
                                    : kPieceOther;
}

// --- FrameRing ------------------------------------------------------------------------------------------------------

void FrameRing::RenderPose(int64_t presentationTimeUs, int64_t sampleId)
{
    samples_[nextSample_++ % samples_.size()] = {presentationTimeUs, sampleId};
}

void FrameRing::Piece(int64_t presentationTimeUs, uint32_t frameIndex, int64_t receiveNs, PieceBits piece)
{
    if (nextSeq_ == 0 || presentationTimeUs != currentPresentationTimeUs_)
    {
        currentPresentationTimeUs_ = presentationTimeUs;
        const uint32_t seq = nextSeq_++;
        const uint32_t end = end_.load(std::memory_order_relaxed);
        ready_.store(end, std::memory_order_release);
        current_ = nullptr;
        if (end - begin_.load(std::memory_order_acquire) < kCapacity)
        {
            Slot& slot = slots_[end % kCapacity];
            current_ = &slot.frame;
            *current_ = {};
            current_->presentation_time_us = presentationTimeUs;
            current_->frame_index = frameIndex;
            current_->seq = seq;
            current_->first_receive_ns = receiveNs;
            for (const SampleOfPicture& sample : samples_)
            {
                if (sample.presentationTimeUs == presentationTimeUs)
                {
                    current_->sample_id = sample.sampleId;
                }
            }
            slot.decoderOutputNs.store(0, std::memory_order_relaxed);
            slot.presentationTimeUs.store(presentationTimeUs, std::memory_order_relaxed);
            end_.store(end + 1, std::memory_order_release);
        }
    }
    currentPiece_ = piece;
    if (current_ != nullptr)
    {
        current_->last_receive_ns = receiveNs;
        current_->pieces = static_cast<uint16_t>(current_->pieces | piece);
    }
}

void FrameRing::PieceSubmitted(int64_t submitNs)
{
    if (current_ != nullptr && (currentPiece_ == kPieceKeyPicture || currentPiece_ == kPiecePicture))
    {
        current_->last_submit_ns = submitNs;
    }
}

void FrameRing::PieceFailed(SubmitFailure reason)
{
    if (current_ == nullptr)
    {
        return;
    }
    SubmitFailure& first = currentPiece_ == kPieceParameters ? current_->fail_parameters
                         : currentPiece_ == kPieceOther      ? current_->fail_other
                                                             : current_->fail_picture;
    if (first == SubmitFailure::None)
    {
        first = reason;
    }
}

void FrameRing::DecoderOutput(int64_t presentationTimeUs, int64_t outputNs)
{
    // Only the newest frames. A slot is used again after kCapacity frames, so it cannot change during this search.
    const uint32_t end = end_.load(std::memory_order_acquire);
    for (uint32_t back = 1; back <= 128 && back <= end; ++back)
    {
        Slot& slot = slots_[(end - back) % kCapacity];
        if (slot.presentationTimeUs.load(std::memory_order_relaxed) == presentationTimeUs)
        {
            int64_t unknown = 0;
            slot.decoderOutputNs.compare_exchange_strong(unknown, outputNs, std::memory_order_release,
                                                         std::memory_order_relaxed);
            return;
        }
    }
}

bool FrameRing::Pop(int64_t nowNs, bool all, QuestFrame* frame)
{
    const uint32_t begin = begin_.load(std::memory_order_relaxed);
    if (begin == (all ? end_ : ready_).load(std::memory_order_acquire))
    {
        return false;
    }
    Slot& slot = slots_[begin % kCapacity];
    const int64_t outputNs = slot.decoderOutputNs.load(std::memory_order_acquire);
    if (!all && outputNs == 0 && nowNs - slot.frame.last_receive_ns < kWaitForDecoderNs)
    {
        return false;
    }
    *frame = slot.frame;
    frame->decoder_output_ns = outputNs;
    begin_.store(begin + 1, std::memory_order_release);
    return true;
}

// --- Recorder -------------------------------------------------------------------------------------------------------

bool Recorder::Create(const std::string& folder, std::string* reason)
{
    if (!MakeFolder(folder))
    {
        *reason = std::string("cannot make the record folder: ") + std::strerror(errno);
        return false;
    }
    File* files[] = {&sampleFile_, &frameFile_, &intervalFile_, &eventFile_};
    for (int i = 0; i < 4; ++i)
    {
        files[i]->descriptor = open((folder + "/" + kFileNames[i]).c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0660);
        if (files[i]->descriptor < 0)
        {
            *reason = std::string("cannot create ") + kFileNames[i] + ": " + std::strerror(errno);
            for (int made = 0; made < i; ++made)
            {
                close(files[made]->descriptor);
                files[made]->descriptor = -1;
                unlink((folder + "/" + kFileNames[made]).c_str());
            }
            return false;
        }
    }
    return true;
}

void Recorder::Start(QuestFileHeader header)
{
    if (sampleFile_.descriptor < 0 || writer_.joinable())
    {
        return;
    }
    const auto writeHeader = [this, &header](File& file, RecordKind kind, size_t recordSize) {
        header.common.record_kind = kind;
        header.common.header_size = sizeof(header);
        header.common.record_size = static_cast<uint32_t>(recordSize);
        Write(file, &header, sizeof(header));
    };
    writeHeader(sampleFile_, RecordKind::QuestSample, sizeof(QuestSample));
    writeHeader(frameFile_, RecordKind::QuestFrame, sizeof(QuestFrame));
    writeHeader(intervalFile_, RecordKind::QuestInterval, sizeof(QuestInterval));
    writeHeader(eventFile_, RecordKind::Event, sizeof(lab::Event));
    writer_ = std::thread(&Recorder::WriterMain, this);
    recording_.store(true, std::memory_order_release);
}

void Recorder::Finish()
{
    recording_.store(false, std::memory_order_release);
    if (writer_.joinable())
    {
        {
            std::lock_guard<std::mutex> lock(writerMutex_);
            writerStop_ = true;
        }
        writerWake_.notify_one();
        writer_.join();
        WriteReady(true);
    }
    for (File* file : {&sampleFile_, &frameFile_, &intervalFile_, &eventFile_})
    {
        if (file->descriptor >= 0)
        {
            close(file->descriptor);
            file->descriptor = -1;
        }
    }
}

void Recorder::Sample(const QuestSample& sample)
{
    if (IsRecording())
    {
        samples_.Push(sample);
    }
}

void Recorder::Interval(const QuestInterval& interval)
{
    if (IsRecording())
    {
        intervals_.Push(interval);
    }
}

void Recorder::Event(EventType type, int64_t timeNs, int64_t value)
{
    if (IsRecording())
    {
        lab::Event event;
        event.type = type;
        event.time_ns = timeNs;
        event.value = value;
        std::lock_guard<std::mutex> lock(eventProducers_);
        events_.Push(event);
    }
}

void Recorder::RenderPose(int64_t presentationTimeUs, int64_t sampleId)
{
    if (IsRecording())
    {
        frames_.RenderPose(presentationTimeUs, sampleId);
    }
}

void Recorder::Piece(int64_t presentationTimeUs, uint32_t frameIndex, int64_t receiveNs, PieceBits piece)
{
    if (IsRecording())
    {
        frames_.Piece(presentationTimeUs, frameIndex, receiveNs, piece);
    }
}

void Recorder::PieceSubmitted(int64_t submitNs)
{
    if (IsRecording())
    {
        frames_.PieceSubmitted(submitNs);
    }
}

void Recorder::PieceFailed(SubmitFailure reason)
{
    if (IsRecording())
    {
        frames_.PieceFailed(reason);
    }
}

void Recorder::DecoderOutput(int64_t presentationTimeUs, int64_t outputNs)
{
    if (IsRecording())
    {
        frames_.DecoderOutput(presentationTimeUs, outputNs);
    }
}

void Recorder::WriterMain()
{
#if defined(__ANDROID__)
    setpriority(PRIO_PROCESS, static_cast<id_t>(gettid()), 19);
    pthread_setname_np(pthread_self(), "lab-writer");
#endif
    std::unique_lock<std::mutex> lock(writerMutex_);
    while (!writerWake_.wait_for(lock, std::chrono::milliseconds(OXRSYS_LAB_WRITE_PERIOD_MS), [this] { return writerStop_; }))
    {
        WriteReady(false);
    }
}

void Recorder::WriteReady(bool all)
{
    const int64_t nowNs = SteadyClockNowNs();
    // One write per file and round instead of one per record: the files lie behind Android's storage service.
    const auto writeAll = [this](File& file, auto record, auto pop) {
        size_t used = 0;
        while (pop(&record))
        {
            if (used + sizeof(record) > buffer_.size())
            {
                Write(file, buffer_.data(), used);
                used = 0;
            }
            std::memcpy(buffer_.data() + used, &record, sizeof(record));
            used += sizeof(record);
        }
        Write(file, buffer_.data(), used);
    };
    writeAll(sampleFile_, QuestSample{}, [this](QuestSample* record) { return samples_.Pop(record); });
    writeAll(intervalFile_, QuestInterval{}, [this](QuestInterval* record) { return intervals_.Pop(record); });
    writeAll(eventFile_, lab::Event{}, [this](lab::Event* record) { return events_.Pop(record); });
    writeAll(frameFile_, QuestFrame{},
             [this, nowNs, all](QuestFrame* record) { return frames_.Pop(nowNs, all, record); });
}

void Recorder::Write(File& file, const void* data, size_t size)
{
    // After an error nothing more is written to this file: a later record would start at the wrong place.
    const auto* bytes = static_cast<const uint8_t*>(data);
    while (size > 0 && !file.failed)
    {
        const ssize_t written = write(file.descriptor, bytes, size);
        if (written < 0 && errno == EINTR)
        {
            continue;
        }
        if (written <= 0)
        {
            LOGE("LAB cannot write records: %s", std::strerror(errno));
            file.failed = true;
            return;
        }
        bytes += written;
        size -= static_cast<size_t>(written);
    }
}

} // namespace lab
