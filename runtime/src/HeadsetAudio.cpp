// SPDX-License-Identifier: MPL-2.0

#include "HeadsetAudio.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <poll.h>
#include <pthread.h>
#include <pthread/qos.h>

#include <spdlog/spdlog.h>

namespace oxrsys::headset_audio
{

namespace
{

constexpr long kPollUs = 100 * 1000; // also how long Stop may take
constexpr std::chrono::milliseconds kBlockWait{50};
// About 85 ms of sound: more would only pile up in front of a link that stands still.
constexpr int kSendBufferBytes = 32 * 1024;
constexpr int64_t kStaleBlockNs = 100'000'000;
constexpr int kRecordTimeoutMs = 200;             // for the rest of a record that has been begun
constexpr int64_t kBlockedClientNs = 1'000'000'000; // then the connection ends, and with it all that waits in the link
// The headset opens its output at the first sound, and ends the connection within 0.8 s if it does not run. So after
// this much sound the headset plays, and only then the Mac falls silent.
constexpr uint64_t kFramesBeforeMute = oxr::audio::kSampleRateHz;
constexpr uint32_t kJoinFrames = 120; // 2.5 ms, as the headset's fades

int64_t SteadyClockNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// Of full scale. Digital silence is -inf.
float Decibels(float peak)
{
    return 20.0f * std::log10(peak);
}

double Seconds(uint64_t frames)
{
    return static_cast<double>(frames) / oxr::audio::kSampleRateHz;
}

} // namespace

// ─── CaptureQueue ────────────────────────────────────────────────────────────

CaptureQueue::CaptureQueue() : arrived_(dispatch_semaphore_create(0)) {}

CaptureQueue::~CaptureQueue()
{
    dispatch_release(arrived_);
}

uint32_t CaptureQueue::Submit(const float* samples, uint32_t frames, uint32_t channels, uint32_t sampleRateHz,
                              int64_t captureNs)
{
    const uint32_t state = State();
    if ((state & kHeadsetListens) == 0 || samples == nullptr || frames == 0)
    {
        return state;
    }
    if (channels < 1 || channels > 2 || sampleRateHz < kLowestRateHz || sampleRateHz > kHighestRateHz)
    {
        refusedBlocks_.fetch_add(1, std::memory_order_relaxed);
        return state & ~kMuteMac;
    }
    if (submitting_.exchange(true, std::memory_order_acquire))
    {
        droppedFrames_.fetch_add(frames, std::memory_order_relaxed); // a second thread at the same time
        gap_.store(true, std::memory_order_relaxed);
        return state;
    }

    uint64_t written = written_.load(std::memory_order_relaxed);
    for (uint32_t done = 0; done < frames;)
    {
        if (written - read_.load(std::memory_order_acquire) == kBlocks)
        {
            droppedFrames_.fetch_add(frames - done, std::memory_order_relaxed);
            gap_.store(true, std::memory_order_relaxed);
            break;
        }
        Block& block = blocks_[written % kBlocks];
        block.frames = std::min(frames - done, kBlockFrames);
        block.sampleRateHz = sampleRateHz;
        block.afterGap = gap_.exchange(false, std::memory_order_relaxed);
        block.captureNs = captureNs + static_cast<int64_t>(done) * 1'000'000'000 / sampleRateHz;
        if (channels == 2)
        {
            std::memcpy(block.samples.data(), samples + 2 * done, block.frames * 2 * sizeof(float));
        }
        else
        {
            for (uint32_t frame = 0; frame < block.frames; ++frame)
            {
                block.samples[2 * frame] = block.samples[2 * frame + 1] = samples[done + frame];
            }
        }
        done += block.frames;
        written_.store(++written, std::memory_order_release);
    }
    submitting_.store(false, std::memory_order_release);
    dispatch_semaphore_signal(arrived_);
    return state;
}

void CaptureQueue::WaitForBlock(std::chrono::milliseconds timeout)
{
    if (Front() == nullptr)
    {
        dispatch_semaphore_wait(
            arrived_, dispatch_time(DISPATCH_TIME_NOW, std::chrono::nanoseconds(timeout).count()));
    }
}

const CaptureQueue::Block* CaptureQueue::Front() const
{
    const uint64_t read = read_.load(std::memory_order_relaxed);
    return written_.load(std::memory_order_acquire) == read ? nullptr : &blocks_[read % kBlocks];
}

void CaptureQueue::Pop()
{
    read_.store(read_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
}

void CaptureQueue::Clear()
{
    read_.store(written_.load(std::memory_order_acquire), std::memory_order_release);
}

CaptureQueue& ApplicationQueue()
{
    static CaptureQueue* const queue = new CaptureQueue; // never deleted, see the header
    return *queue;
}

// ─── Server ──────────────────────────────────────────────────────────────────

void Server::Start(runtime_socket::SocketHandle listenSocket, bool muteMac, std::chrono::milliseconds logEvery)
{
    Stop();
    listenSocket_ = listenSocket;
    stopRequested_.store(false);
    sentFrames_.store(0);
    droppedBlocks_.store(0);
    queue_.SetState(kEnabled);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread(&Server::Loop, this, muteMac, logEvery);
}

void Server::Stop()
{
    stopRequested_.store(true);
    if (thread_.joinable())
    {
        thread_.join();
        queue_.SetState(0);
    }
    running_.store(false, std::memory_order_release);
    runtime_socket::ShutdownAndClose(listenSocket_);
}

Server::Totals Server::GetTotals() const
{
    return {sentFrames_.load(std::memory_order_relaxed), droppedBlocks_.load(std::memory_order_relaxed)};
}

void Server::Loop(bool muteMac, std::chrono::milliseconds logEvery)
{
    pthread_setname_np("oxrsys.audio");
    // Below the video threads (user-interactive), above other programs' work.
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
    record_.resize(oxr::audio::kHeaderBytes + oxr::audio::kMaxRecordFrames * oxr::audio::kBytesPerFrame);
    while (!stopRequested_.load())
    {
        if (runtime_socket::SelectOneReadable(listenSocket_, 0, kPollUs) <= 0)
        {
            continue;
        }
        runtime_socket::SocketHandle client = runtime_socket::Accept(listenSocket_);
        if (!runtime_socket::IsValid(client))
        {
            std::this_thread::sleep_for(std::chrono::microseconds(kPollUs));
            continue;
        }
        runtime_socket::SetTcpNoDelay(client);
        runtime_socket::SetNoSigpipe(client);
        runtime_socket::SetSendBuffer(client, kSendBufferBytes);
        runtime_socket::SetNonBlocking(client, true);

        spdlog::info("Headset audio: headset connected, the Mac's own output is {}",
                     muteMac ? "muted when it plays" : "left on");
        const Totals before = GetTotals();
        const uint64_t droppedBefore = queue_.DroppedFrames();
        const uint64_t refusedBefore = queue_.RefusedBlocks();
        queue_.Clear();
        resamplerRateHz_ = 0;
        blockedSinceNs_ = 0;
        lastSent_ = {};
        joinLeft_ = 0;
        peak_ = 0.0f;
        connectionPeak_ = 0.0f;
        queue_.SetState(kEnabled | kHeadsetListens);
        Serve(client, muteMac, logEvery);
        queue_.SetState(kEnabled);
        runtime_socket::ShutdownAndClose(client);
        const Totals after = GetTotals();
        spdlog::info("Headset audio: headset disconnected ({:.1f} s sent, {} blocks dropped, {} frames without room, "
                     "{} blocks in a format that is not supported, peak {:.1f} dBFS since the last line, {:.1f} dBFS "
                     "in all)",
                     Seconds(after.sentFrames - before.sentFrames), after.droppedBlocks - before.droppedBlocks,
                     queue_.DroppedFrames() - droppedBefore, queue_.RefusedBlocks() - refusedBefore, Decibels(peak_),
                     Decibels(std::max(connectionPeak_, peak_)));
    }
}

void Server::Serve(runtime_socket::SocketHandle client, bool muteMac, std::chrono::milliseconds logEvery)
{
    const uint64_t sentBefore = sentFrames_.load(std::memory_order_relaxed);
    const int64_t logEveryNs = std::chrono::nanoseconds(logEvery).count();
    int64_t loggedNs = SteadyClockNowNs();
    while (!stopRequested_.load())
    {
        queue_.WaitForBlock(kBlockWait);
        // A headset that vanished can leave its connection half open: the next one takes over.
        if (!ClientIsThere(client) || runtime_socket::SelectOneReadable(listenSocket_, 0, 0) > 0)
        {
            return;
        }
        while (const CaptureQueue::Block* block = queue_.Front())
        {
            bool alive = true;
            if (SteadyClockNowNs() - block->captureNs > kStaleBlockNs)
            {
                droppedBlocks_.fetch_add(1, std::memory_order_relaxed);
                NoteGap();
            }
            else
            {
                alive = SendBlock(client, *block);
            }
            queue_.Pop();
            if (!alive || stopRequested_.load())
            {
                return;
            }
            if (muteMac && sentFrames_.load(std::memory_order_relaxed) - sentBefore >= kFramesBeforeMute)
            {
                queue_.SetState(kEnabled | kHeadsetListens | kMuteMac);
            }
        }
        if (const int64_t nowNs = SteadyClockNowNs(); nowNs - loggedNs >= logEveryNs)
        {
            // An open connection is no proof of sound: an application can hand over silence all the time. Written here,
            // where no block waits.
            loggedNs = nowNs;
            spdlog::info("Headset audio: {:.1f} s sent, peak {:.1f} dBFS since the last line",
                         Seconds(sentFrames_.load(std::memory_order_relaxed) - sentBefore), Decibels(peak_));
            connectionPeak_ = std::max(connectionPeak_, peak_);
            peak_ = 0.0f;
        }
    }
}

// The headset sends nothing on this connection; it only closes it.
bool Server::ClientIsThere(runtime_socket::SocketHandle client) const
{
    uint8_t ignored[256];
    const int received = runtime_socket::Receive(client, ignored, sizeof(ignored), MSG_DONTWAIT);
    return received > 0 || (received < 0 && runtime_socket::IsInterruptedOrWouldBlock());
}

bool Server::SendBlock(runtime_socket::SocketHandle client, const CaptureQueue::Block& block)
{
    auto* samples = reinterpret_cast<float*>(record_.data() + oxr::audio::kHeaderBytes);
    uint32_t frames = block.frames;
    if (block.sampleRateHz == oxr::audio::kSampleRateHz)
    {
        std::memcpy(samples, block.samples.data(), frames * oxr::audio::kBytesPerFrame);
    }
    else
    {
        const double step = static_cast<double>(block.sampleRateHz) / oxr::audio::kSampleRateHz;
        if (resamplerRateHz_ != block.sampleRateHz)
        {
            resampler_ = std::make_unique<oxr::audio::StereoResampler>(step);
            resamplerRateHz_ = block.sampleRateHz;
        }
        frames = static_cast<uint32_t>(resampler_->OutputFramesUsingUp(block.frames, step));
        resampler_->Process(block.samples.data(), block.frames, samples, frames, step);
    }
    if (block.afterGap)
    {
        NoteGap();
    }
    if (frames == 0)
    {
        return true;
    }
    JoinAfterGap(samples, frames);
    const auto header = oxr::audio::MakeRecordHeader(frames, block.captureNs);
    std::memcpy(record_.data(), header.data(), header.size());
    return SendRecord(client, header.size() + frames * oxr::audio::kBytesPerFrame, frames);
}

// False when the connection has to end.
bool Server::SendRecord(runtime_socket::SocketHandle client, size_t size, uint32_t frames)
{
    size_t sent = 0;
    while (sent < size)
    {
        const int result = runtime_socket::Send(client, record_.data() + sent, size - sent, 0);
        if (result > 0)
        {
            sent += static_cast<size_t>(result);
            continue;
        }
        if (result == 0 || !runtime_socket::IsInterruptedOrWouldBlock())
        {
            return false;
        }
        if (sent == 0 && errno != EINTR)
        {
            // The link stands still. This block is dropped whole, so that the records stay readable.
            droppedBlocks_.fetch_add(1, std::memory_order_relaxed);
            NoteGap();
            const int64_t nowNs = SteadyClockNowNs();
            blockedSinceNs_ = blockedSinceNs_ == 0 ? nowNs : blockedSinceNs_;
            return nowNs - blockedSinceNs_ < kBlockedClientNs;
        }
        pollfd writable = {client, POLLOUT, 0};
        if (poll(&writable, 1, kRecordTimeoutMs) == 0 || stopRequested_.load())
        {
            return false;
        }
    }
    blockedSinceNs_ = 0;
    std::memcpy(lastSent_.data(), record_.data() + size - oxr::audio::kBytesPerFrame, oxr::audio::kBytesPerFrame);
    sentFrames_.fetch_add(frames, std::memory_order_relaxed);
    const auto* samples = reinterpret_cast<const float*>(record_.data() + oxr::audio::kHeaderBytes);
    for (size_t sample = 0; sample < frames * oxr::audio::kChannels; ++sample)
    {
        peak_ = std::max(peak_, std::abs(samples[sample]));
    }
    return true;
}

void Server::NoteGap()
{
    joinFrom_ = lastSent_;
    joinLeft_ = kJoinFrames;
}

// Sound is missing before it. The headset does not know that, so it would click: go over from the last frame that it
// got into the new sound.
void Server::JoinAfterGap(float* samples, uint32_t frames)
{
    for (uint32_t frame = 0; frame < frames && joinLeft_ > 0; ++frame, --joinLeft_)
    {
        const float old = static_cast<float>(joinLeft_) / kJoinFrames;
        for (size_t channel = 0; channel < oxr::audio::kChannels; ++channel)
        {
            float& sample = samples[frame * oxr::audio::kChannels + channel];
            sample += (joinFrom_[channel] - sample) * old;
        }
    }
}

} // namespace oxrsys::headset_audio

// ─── For the application ─────────────────────────────────────────────────────

uint32_t oxrsysAudioState(void)
{
    return oxrsys::headset_audio::ApplicationQueue().State();
}

uint32_t oxrsysAudioSubmit(const float* samples, uint32_t frames, uint32_t channels, uint32_t sampleRateHz)
{
    return oxrsys::headset_audio::ApplicationQueue().Submit(samples, frames, channels, sampleRateHz,
                                                            oxrsys::headset_audio::SteadyClockNowNs());
}
