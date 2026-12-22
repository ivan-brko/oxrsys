// SPDX-License-Identifier: MPL-2.0
// Writes the Quest records of common/lab/lab_records.h.
//
// The threads of the frame path only copy a record into memory that was allocated at start: no lock, no allocation, no
// file access, no log line. A thread of its own, at the lowest priority, writes once a second. When a ring is full, the
// record is dropped and leaves a gap in seq.
//
// Who may call what: each ring has ONE producer thread, named below. Without an accepted order nothing is recorded.

#pragma once

#include <lab/lab_records.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace lab
{

// What a piece of video is, from its first bytes. h264: otherwise H.265.
PieceBits ClassifyPiece(const uint8_t* data, size_t size, bool h264);

template <typename Record, uint32_t Capacity>
class RecordRing
{
public:
    void Push(Record record)
    {
        record.seq = nextSeq_++;
        const uint32_t end = end_.load(std::memory_order_relaxed);
        if (end - begin_.load(std::memory_order_acquire) == Capacity)
        {
            return;
        }
        records_[end % Capacity] = record;
        end_.store(end + 1, std::memory_order_release);
    }

    // Writer thread.
    bool Pop(Record* record)
    {
        const uint32_t begin = begin_.load(std::memory_order_relaxed);
        if (begin == end_.load(std::memory_order_acquire))
        {
            return false;
        }
        *record = records_[begin % Capacity];
        begin_.store(begin + 1, std::memory_order_release);
        return true;
    }

private:
    std::array<Record, Capacity> records_ = {};
    std::atomic<uint32_t> begin_{0}, end_{0};
    uint32_t nextSeq_ = 0;
};

// Video frames: made by the receive thread, completed by the decoder's output thread.
class FrameRing
{
public:
    static constexpr uint32_t kCapacity = 1024; // 11 s at 90 Hz

    // Receive thread. The pieces of one frame arrive one after the other, and its RenderPose message comes before them.
    void RenderPose(int64_t presentationTimeUs, int64_t sampleId);
    void Piece(int64_t presentationTimeUs, uint32_t frameIndex, int64_t receiveNs, PieceBits piece);
    void PieceSubmitted(int64_t submitNs); // the piece of the last Piece() call
    void PieceFailed(SubmitFailure reason);

    // Decoder output thread.
    void DecoderOutput(int64_t presentationTimeUs, int64_t outputNs);

    // Writer thread. A frame is ready when the next one has begun and its decoder output is known or 1 s late. `all`
    // takes everything; only when the other threads have ended.
    bool Pop(int64_t nowNs, bool all, QuestFrame* frame);

private:
    struct Slot
    {
        QuestFrame frame; // receive thread, until the next frame begins; then the writer
        std::atomic<int64_t> presentationTimeUs{0};
        std::atomic<int64_t> decoderOutputNs{0};
    };
    struct SampleOfPicture
    {
        int64_t presentationTimeUs = 0;
        int64_t sampleId = 0;
    };

    std::array<Slot, kCapacity> slots_;
    std::atomic<uint32_t> begin_{0}; // writer
    std::atomic<uint32_t> ready_{0}; // frames before this one get no more pieces
    std::atomic<uint32_t> end_{0};

    // Receive thread only.
    std::array<SampleOfPicture, 64> samples_ = {};
    uint32_t nextSample_ = 0;
    int64_t currentPresentationTimeUs_ = 0;
    QuestFrame* current_ = nullptr; // null: not stored, or no frame yet
    PieceBits currentPiece_ = kPieceOther;
    uint32_t nextSeq_ = 0;
};

class Recorder
{
public:
    ~Recorder() { Finish(); }

    // Creates the folder and its four files. False if one exists already or cannot be made; then none is left behind.
    bool Create(const std::string& folder, std::string* reason);
    // Writes the file headers and starts recording. record_kind and the sizes are filled in here.
    void Start(QuestFileHeader header);
    bool IsRecording() const { return recording_.load(std::memory_order_acquire); }
    // When the threads that record have ended: writes the rest and closes the files.
    void Finish();

    // Samples: the render thread, or with more than one tracking sample per refresh the tracking thread alone (XrApp.h).
    void Sample(const QuestSample& sample);
    // Render thread.
    void Interval(const QuestInterval& interval);

    // Any thread. Events are rare and not part of the frame path, so their producers share a lock. The writer never
    // takes it.
    void Event(EventType type, int64_t timeNs, int64_t value = 0);

    // Receive thread and decoder output thread, see FrameRing.
    void RenderPose(int64_t presentationTimeUs, int64_t sampleId);
    void Piece(int64_t presentationTimeUs, uint32_t frameIndex, int64_t receiveNs, PieceBits piece);
    void PieceSubmitted(int64_t submitNs);
    void PieceFailed(SubmitFailure reason);
    void DecoderOutput(int64_t presentationTimeUs, int64_t outputNs);

private:
    struct File
    {
        int descriptor = -1;
        bool failed = false;
    };

    void WriterMain();
    void WriteReady(bool all);
    void Write(File& file, const void* data, size_t size);

    std::atomic<bool> recording_{false};
    RecordRing<QuestSample, 1024> samples_;
    RecordRing<QuestInterval, 1024> intervals_;
    RecordRing<lab::Event, 64> events_;
    std::mutex eventProducers_;
    FrameRing frames_;

    File sampleFile_, frameFile_, intervalFile_, eventFile_;
    std::array<uint8_t, 65536> buffer_ = {}; // writer thread
    std::thread writer_;
    std::mutex writerMutex_;
    std::condition_variable writerWake_;
    bool writerStop_ = false;
};

} // namespace lab
