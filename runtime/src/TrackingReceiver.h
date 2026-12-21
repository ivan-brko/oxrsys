// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>

#include "LabRecorder.h"
#include "PoseAge.h"
#include "RuntimeSockets.h"

#include <Protocol.h>

/**
 * Receives 6DOF tracking data from the headset client via UDP.
 *
 * Runs a background thread that listens for TrackingPackets.
 * The latest pose data is stored and can be read by InputManager
 * to feed into the OpenXR runtime.
 */
class TrackingReceiver
{
public:
    TrackingReceiver() = default;
    ~TrackingReceiver();

    // Non-copyable
    TrackingReceiver(const TrackingReceiver&) = delete;
    TrackingReceiver& operator=(const TrackingReceiver&) = delete;

    bool Start();
    void Stop();
    void Reset();

    // Get the latest tracking data (thread-safe)
    bool GetLatestPose(oxr::protocol::TrackingPacket& outPacket) const;
    bool GetFreshPose(oxr::protocol::TrackingPacket& outPacket) const;
    // sample, when given, gets the newest packet's id and times and the horizon used here (with
    // pose_age_compensation, the horizon plus the sample's excess age). site: which call reads, for
    // pose_age_compensation's per-site windows; without the option it changes nothing.
    bool GetPredictedPose(oxr::protocol::TrackingPacket& outPacket,
                          oxrsys::lab_records::SampleInfo* sample = nullptr,
                          oxrsys::pose_age::Site site = oxrsys::pose_age::Site::Other) const;
    // The same with the read at readNs (steady clock) instead of now: for tests and replays.
    bool GetPredictedPoseAt(oxr::protocol::TrackingPacket& outPacket,
                            oxrsys::lab_records::SampleInfo* sample, oxrsys::pose_age::Site site,
                            int64_t readNs) const;

    // pose_age_compensation (lab, PoseAge.h): settings (window and clamp clamped) and the display rate that the
    // clamp's refreshes are of. Setting them forgets every site's window and the counts.
    void SetPoseAgeSettings(const oxrsys::pose_age::Settings& settings);
    oxrsys::pose_age::Settings GetPoseAgeSettings() const;
    void SetRefreshRateHz(uint32_t refreshHz) { refreshRateHz_.store(refreshHz); }
    // The counts since the last summary line (every 10 s of reads), per site.
    oxrsys::pose_age::Stats GetPoseAgeStats(oxrsys::pose_age::Site site) const;

    // The sample of the last GetPredictedPose and when that read was (sample_phase): id 0 before the first.
    struct PoseRead
    {
        int64_t sampleId = 0;
        int64_t receivedNs = 0;
        int64_t readNs = 0;
    };
    PoseRead GetLastPoseRead() const;

    // Inject a tracking packet from TCP (USB mode) — same effect as receiving via UDP
    void InjectPacket(const uint8_t* data, size_t size);

    // A UDP tracking datagram. It is stored only when its source is the connected client's
    // address (see SetClientAddress); any other sender is ignored.
    void ReceivePacket(const uint8_t* data, size_t size, const sockaddr_in& source);

    // The admitted WiFi client's IPv4 address in network byte order, or 0 when no WiFi
    // client is connected (UDP tracking is then ignored). The port is not compared. When the
    // client changes, set the address before Reset or ResetHistory.
    void SetClientAddress(uint32_t address) { clientAddress_.store(address); }

    void SetPredictionHorizonMs(float predictionHorizonMs);
    float GetPredictionHorizonMs() const { return predictionHorizonMs_.load(); }

    // Check if we're receiving tracking data
    bool IsReceiving() const { return hasData_.load(); }
    bool IsRunning() const { return running_.load(); }

    // Stats
    uint64_t GetPacketCount() const { return packetCount_.load(); }

    // Forget the previous client's samples. The reorder guard in StorePacket compares client
    // timestamps, and clients do not share a clock: a headset whose XrTime is seconds of uptime
    // would have every packet dropped as "reordered" behind a simulator that ran for days.
    void ResetHistory();
    uint64_t GetReorderedDropCount() const { return reorderedDropCount_.load(); }

private:
    struct HistorySample
    {
        oxr::protocol::TrackingPacket packet = {};
        int64_t receiveTimeNs = 0;
    };

    bool PredictLocked(oxr::protocol::TrackingPacket& outPacket, oxrsys::lab_records::SampleInfo* sample,
                       oxrsys::pose_age::Site site, int64_t readNs) const;
    void LogPoseAgeSummaryLocked(int64_t readNs) const;
    void ResetPoseAgeLocked() const;

    void ReceiveThread();
    // udpSource is the sender of a UDP datagram, or nullptr for TCP tracking, which is not filtered.
    void StorePayload(const uint8_t* data, size_t size, const uint32_t* udpSource);
    void StorePacket(const oxr::protocol::TrackingPacket& packet, int64_t receiveTimeNs,
                     const uint32_t* udpSource);

    oxrsys::runtime_socket::SocketHandle socket_ = oxrsys::runtime_socket::InvalidSocket;
    std::thread receiveThread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> hasData_{false};
    std::atomic<uint64_t> packetCount_{0};
    std::atomic<uint64_t> reorderedDropCount_{0};
    std::atomic<uint32_t> clientAddress_{0};

    mutable std::mutex poseMutex_;
    oxr::protocol::TrackingPacket latestPacket_ = {};
    mutable PoseRead lastPoseRead_ = {}; // guarded by poseMutex_
    std::deque<HistorySample> history_;
    std::atomic<float> predictionHorizonMs_{0.0f};
    mutable std::atomic<int64_t> lastPredictionDiagnosticNs_{0};

    // pose_age_compensation, guarded by poseMutex_.
    oxrsys::pose_age::Settings poseAge_ = {};
    mutable std::array<oxrsys::pose_age::Estimator, oxrsys::pose_age::kSiteCount> poseAgeEstimators_;
    mutable std::array<oxrsys::pose_age::Stats, oxrsys::pose_age::kSiteCount> poseAgeStats_ = {};
    mutable int64_t poseAgeSummaryNs_ = 0; // the read time of the next summary line, 0: the next read starts the 10 s
    std::atomic<uint32_t> refreshRateHz_{0};

    static constexpr size_t MaxHistorySamples = 8;
};
