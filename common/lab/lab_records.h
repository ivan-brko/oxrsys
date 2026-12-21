// VR Lab: the record files that the Mac runtime, the Quest app and the player write. Frozen contract, change only in
// quest-unity-template. Header only, C++17 or later. tests/ checks it against lab_records.py.
//
// FILE      One header, then records of one kind and one size. Little-endian, no padding, no compression.
//           File names and folders: order.md.
// SEQUENCE  `seq` counts every record that was MADE, from 0. A record that could not be stored still uses its number,
//           so a gap means lost records. Records are written in the order of `seq`. Values that arrive later (decoder
//           output, last byte) are waited for, at most 1 s; after that the record is written with what is known.
// END       A file may end inside a record if the program was killed. Readers ignore that last piece.
// CLOCKS    Every time is a 64-bit count of nanoseconds on ONE of these clocks. Never subtract one from the other.
//             Quest: std::chrono::steady_clock, which is CLOCK_MONOTONIC. Four values are OpenXR times instead, stored as
//                    OpenXR gives them: QuestSample.id (and so every sample_id), QuestInterval.display_ns, and time_ns of
//                    PathStart and MeasureStart. To subtract one kind from the other, ALWAYS use the ClockOffset events:
//                        OpenXR time = monotonic time + offset
//                    with the offset on the straight line between the first and the last event. If either is missing,
//                    such differences are unknown and the run is invalid. Never assume 0.
//                    The end of the path is judged with a third clock, CLOCK_BOOTTIME (lab_motion.h, kEndClockId). It
//                    appears in no record.
//             Mac:   std::chrono::steady_clock, which is CLOCK_MONOTONIC_RAW. It goes on while the Mac sleeps.
//                    Python: time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW), NOT time.monotonic_ns().
//                    C#: clock_gettime_nsec_np(4) from libSystem.
// UNKNOWN   0 for a time, an id, a byte count or an enum. All seven numbers 0 for a pose. -1 for horizon_ms.
// POSES     Room space of the Quest app (appSpace_), metres, quaternion x y z w. "Head" is the head centre: the middle
//           between the two eyes, with the left eye's orientation, as in TrackingPacket. "Hand" is the right grip pose.
//           On the Mac this is the space of the tracking packet, before any OpenXR reference space is applied.
// JOINS     Pictures (MacFrame, QuestFrame, QuestInterval): presentation_time_us. It is a Mac time, but on the Quest it
//           is only a name. frame_index starts at 0 again after a reconnect: information only, never a key.
//           Samples and intervals: QuestSample.id = QuestInterval.display_ns.
//           Samples and pictures: sample_id = QuestSample.id.

#pragma once

#include <cstddef>
#include <cstdint>

namespace lab
{

inline constexpr char kMagic[8] = {'V', 'R', 'L', 'A', 'B', 'R', 'E', 'C'};
inline constexpr uint32_t kFormatVersion = 1;

enum class RecordKind : uint32_t
{
    MacFrame = 1,
    QuestSample = 2,
    QuestFrame = 3,
    QuestInterval = 4,
    PlayerFrame = 5,
    Event = 6, // written by the Mac runtime and by the Quest app, each on its own clock
};

// Starts every file. The Mac runtime and the player use it alone, the Quest app uses QuestFileHeader.
struct FileHeader
{
    char magic[8] = {'V', 'R', 'L', 'A', 'B', 'R', 'E', 'C'};
    uint32_t version = kFormatVersion;
    RecordKind record_kind = RecordKind::Event;
    uint32_t header_size = 0; // whole header; the first record starts here
    uint32_t record_size = 0;
    char run_id[48] = {};     // text, zero-terminated, like all texts here. Joins the files of one run
    char commit[48] = {};     // source commit of the program that writes, "-dirty" added if it had changes
    char app_id[64] = {};     // "oxrsys-runtime", or the application id of the Quest app or player
};

enum class RoomSpace : uint32_t
{
    Unknown = 0,
    Stage = 1, // origin on the floor
    Local = 2, // the app falls back to this when STAGE is missing; origin at the headset's start position
};

struct QuestFileHeader
{
    FileHeader common;
    char path[32] = {};        // "standard-v1", or "none"
    char path_sha256[72] = {}; // 64 hex digits, or "none"
    RoomSpace room_space = RoomSpace::Unknown;
    uint32_t reserved = 0;
};

struct PoseF
{
    float position[3] = {};
    float orientation[4] = {}; // all 0 = unknown
};

// --- Quest ----------------------------------------------------------------------------------------------------------

// One per tracking packet.
struct QuestSample
{
    int64_t id = 0;        // TrackingPacket.timestampNs = predicted display time of this refresh
    int64_t sample_ns = 0; // read immediately before xrLocateViews, before the path is evaluated
    int64_t sent_ns = 0;   // immediately before the packet is written
    PoseF head;            // as put into the packet: the path's pose, or the real one when the path is off
    PoseF hand;
    uint32_t view_state_flags = 0; // XrViewState.viewStateFlags of the REAL headset: 1 and 2 orientation and position
                                   // valid, 4 and 8 orientation and position tracked
    uint32_t seq = 0;
};

enum PieceBits : uint16_t
{
    kPieceParameters = 1, // VPS, SPS or PPS
    kPieceKeyPicture = 2, // IDR
    kPiecePicture = 4,    // any other picture piece
    kPieceOther = 8,      // for example SEI
};

// Why a piece did not go into the decoder. The first three are the three ways in VideoDecoder::SubmitNalUnit.
enum class SubmitFailure : uint16_t
{
    None = 0,
    NoInputBuffer = 1,
    BufferTooSmall = 2,
    QueueRefused = 3,
    AwaitingKeyframe = 4, // develop throws pieces away after a failure until the next keyframe
    NoDecoder = 5,
};

// One per video frame that arrived, shown or not. Made when its first piece arrives.
struct QuestFrame
{
    int64_t presentation_time_us = 0; // TcpVideoNalHeader.presentationTimeNs / 1000, as the decoder gets it
    int64_t sample_id = 0;            // from the RenderPose message with exactly this presentation time, else 0
    int64_t first_receive_ns = 0;     // after the first piece was read completely
    int64_t last_receive_ns = 0;      // after the last piece was read completely
    int64_t last_submit_ns = 0;       // before AMediaCodec_queueInputBuffer of the last picture piece that went in
    int64_t decoder_output_ns = 0;    // after AMediaCodec_dequeueOutputBuffer gave the frame, before it is released
    uint32_t frame_index = 0;
    uint32_t seq = 0;
    uint16_t pieces = 0;              // PieceBits of everything that arrived
    SubmitFailure fail_parameters = SubmitFailure::None; // first failure of each sort of piece
    SubmitFailure fail_picture = SubmitFailure::None;
    SubmitFailure fail_other = SubmitFailure::None;
};

enum class PoseSource : uint16_t
{
    Unknown = 0,
    Exact = 1,    // the RenderPose message of the shown frame
    Fallback = 2, // the latest RenderPose message instead
    None = 3,     // no message used: drawn at the app's own current head pose
};

// One per display refresh that the app took part in (per xrEndFrame). A refresh that it missed leaves a hole in
// display_ns, not in seq.
struct QuestInterval
{
    int64_t display_ns = 0;           // XrFrameState.predictedDisplayTime
    int64_t presentation_time_us = 0; // video frame shown, also when repeated. 0 = none
    int64_t acquire_ns = 0;           // set only in the interval that shows the frame first: after AcquireFrame
    int64_t end_ns = 0;               // after xrEndFrame returned. Later than display_ns (with the offset): too late
    PoseF drawn_head;                 // P: pose given to the compositor before the correction
    PoseF real_head;                  // R: real headset at display_ns
    PoseF path_head;                  // H: path at display_ns of THIS refresh. Unknown when the path is off
    PoseF submitted_head;             // S = R x inverse(H) x P, head centre. Equals P when the path is off
    uint32_t display_period_ns = 0;   // XrFrameState.predictedDisplayPeriod
    int32_t end_result = 0;           // XrResult of xrEndFrame; 0 is success here, not unknown
    uint16_t should_render = 0;       // XrFrameState.shouldRender, 0 or 1. With 0 nothing is drawn and no packet sent
    PoseSource pose_source = PoseSource::Unknown;
    uint32_t seq = 0;
};

// --- Mac ------------------------------------------------------------------------------------------------------------

// Result of design section 2.2: which tracking sample the submitted picture was drawn with.
enum class SampleMatch : uint8_t
{
    Unknown = 0,
    Exact = 1,
    TieBroken = 2, // several samples had this pose, displayTime chose one
    Ambiguous = 3, // sample_id is 0
    Unmatched = 4, // sample_id is 0
};

enum class FrameOutcome : uint8_t
{
    Unknown = 0,
    Sent = 1,
    Replaced = 2,     // a newer frame took its place before encoding
    SendDropped = 3,  // encoded, then thrown out of the send queue
    EncodeFailed = 4,
    SendFailed = 5,   // the socket refused a piece
};

// One per StreamingServer::SendFrame that made a frame, sent or not.
struct MacFrame
{
    int64_t presentation_time_us = 0; // submitted_ns / 1000, rounded down
    int64_t sample_id = 0;            // sent to the Quest with SplitId
    int64_t packet_received_ns = 0;   // receiveTimeNs of that sample's packet
    int64_t pose_read_ns = 0;         // when GetPredictedPose gave the pose that was drawn
    int64_t submitted_ns = 0;         // StreamingFrame.timestampNs: EndFrame hands the frame over
    int64_t encode_start_ns = 0;      // EncodeFrameContext.encodeStart
    int64_t copy_done_ns = 0;         // start of the Metal completion handler, before the frame goes to the encoder
    int64_t encode_done_ns = 0;       // start of FinalizeEncodeFrame
    int64_t first_write_ns = 0;       // before the first VideoNal record is written (after the RenderPose message)
    int64_t last_write_ns = 0;        // after the last VideoNal record was written
    int64_t hand_sample_id = 0;       // sample of `hand`, 0 if `hand` is unknown
    PoseF drawn_head;                 // head centre of the submitted projection layer
    PoseF sent_head;                  // as sent in TcpRenderPose. 1.3.0 may send a newer pose than the drawn one
    PoseF hand;                       // right grip pose that xrLocateSpace(s) gave the app for time = the displayTime of
                                      // this submitted frame, the last one if there were several. NOT simply the last
                                      // before EndFrame: that may belong to the next frame. Unknown if there was none
    float horizon_ms = -1.0f;         // prediction horizon that GetPredictedPose used at pose_read_ns. 0 is a real value
    uint32_t frame_index = 0;
    uint32_t bytes = 0;               // video payload of all pieces
    uint32_t seq = 0;
    SampleMatch match = SampleMatch::Unknown;
    FrameOutcome outcome = FrameOutcome::Unknown;
    uint8_t keyframe = 0;             // 0 or 1
    uint8_t reserved = 0;
};

// One per rendered frame of the Unity player for which Unity gave a GPU time.
struct PlayerFrame
{
    int64_t time_ns = 0; // Mac clock, when the value was read. Places it inside or outside the measured time
    int64_t gpu_ns = 0;
    uint32_t scene_work = 0; // the heavy scene's `work` setting in use
    uint32_t seq = 0;
};

// --- Events, both sides ---------------------------------------------------------------------------------------------

enum class EventType : uint32_t
{
    Unknown = 0,
    // Quest
    MeasureStart = 1, // time_ns: predicted display time of the first refresh at or after PathStart + k x 120 s, k at
                      // least 1 (lab_motion.h, MeasureStartPathTimeNs). NOT path time 0. Rule with the path off: order.md
    ClockOffset = 2,  // value: OpenXR time minus CLOCK_MONOTONIC, ns, at time_ns (CLOCK_MONOTONIC). Once at start, once
                      // at the end. Left out, not 0, if it cannot be measured
    Exit = 3,         // value: ExitReason
    // Both
    Connected = 4,    // a streaming connection is up. More than one in a run means a reconnect
    // Mac
    LocalOrigin = 5,  // pose: origin of the runtime's LOCAL space in room space (position, yaw only). Set again after a
                      // reconnect. pose in room space = LOCAL origin x pose in LOCAL
    // Quest
    PathStart = 6,    // time_ns: predicted display time of the refresh with path time 0. From here on
                      // path time = display_ns - this time. Not written when the path is off
    // Quest, lab word allow3dof, path on: 6DOF came back after the movement stop was armed in 3DOF (order.md, "6DOF
    // after arming in 3DOF"). The refreshes from RearmStart to RearmEnd, both included, are left out of the measured
    // time. Without a RearmEnd the run ended before the stop was armed again
    RearmStart = 7,   // time_ns: predicted display time of the first refresh with 6DOF. value: distance in micrometres
                      // from the armed pose's position
    RearmEnd = 8,     // time_ns: predicted display time of the refresh in which the stop is armed again. value: movements
                      // that started its 10 s again
};

enum class ExitReason : int64_t
{
    Unknown = 0,
    EndTime = 1, // judged with CLOCK_BOOTTIME
    HeadsetMoved = 2,
    TrackingLost = 3,
    Other = 4,
    StreamLost = 5,     // the connection ended; with the path on the app does not reconnect
    SessionStopped = 6, // the OpenXR session stopped or the app was paused
    TrackingJump = 7,   // with the path on: too many corrections of the tracking of a headset that lay still
};

struct Event
{
    int64_t time_ns = 0;
    int64_t value = 0;
    PoseF pose;
    EventType type = EventType::Unknown;
    uint32_t seq = 0;
    uint32_t reserved = 0;
};

// --- The id on the wire ---------------------------------------------------------------------------------------------
// TcpRenderPose.reserved = low 32 bits, TcpRenderPose.reserved2 = high 32 bits.
// Test vector: 0x0123456789ABCDEF (81985529216486895) -> reserved 0x89ABCDEF, reserved2 0x01234567.

struct IdHalves
{
    uint32_t reserved, reserved2;
};
constexpr IdHalves SplitId(int64_t id)
{
    return {static_cast<uint32_t>(static_cast<uint64_t>(id)), static_cast<uint32_t>(static_cast<uint64_t>(id) >> 32)};
}
constexpr int64_t JoinId(uint32_t reserved, uint32_t reserved2)
{
    return static_cast<int64_t>(static_cast<uint64_t>(reserved2) << 32 | reserved);
}
static_assert(SplitId(0x0123456789ABCDEF).reserved == 0x89ABCDEFu);
static_assert(SplitId(0x0123456789ABCDEF).reserved2 == 0x01234567u);
static_assert(JoinId(0x89ABCDEFu, 0x01234567u) == 0x0123456789ABCDEF);

// --- Fixed layout. Any compiler that disagrees stops here -----------------------------------------------------------

#define LAB_AT(type, field, offset) static_assert(offsetof(type, field) == offset, #type "." #field)
#if defined(__BYTE_ORDER__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
#endif
static_assert(sizeof(PoseF) == 28);

static_assert(sizeof(FileHeader) == 184);
LAB_AT(FileHeader, version, 8);
LAB_AT(FileHeader, record_kind, 12);
LAB_AT(FileHeader, header_size, 16);
LAB_AT(FileHeader, record_size, 20);
LAB_AT(FileHeader, run_id, 24);
LAB_AT(FileHeader, commit, 72);
LAB_AT(FileHeader, app_id, 120);

static_assert(sizeof(QuestFileHeader) == 296);
LAB_AT(QuestFileHeader, path, 184);
LAB_AT(QuestFileHeader, path_sha256, 216);
LAB_AT(QuestFileHeader, room_space, 288);

static_assert(sizeof(QuestSample) == 88);
LAB_AT(QuestSample, sample_ns, 8);
LAB_AT(QuestSample, sent_ns, 16);
LAB_AT(QuestSample, head, 24);
LAB_AT(QuestSample, hand, 52);
LAB_AT(QuestSample, view_state_flags, 80);
LAB_AT(QuestSample, seq, 84);

static_assert(sizeof(QuestFrame) == 64);
LAB_AT(QuestFrame, sample_id, 8);
LAB_AT(QuestFrame, first_receive_ns, 16);
LAB_AT(QuestFrame, last_receive_ns, 24);
LAB_AT(QuestFrame, last_submit_ns, 32);
LAB_AT(QuestFrame, decoder_output_ns, 40);
LAB_AT(QuestFrame, frame_index, 48);
LAB_AT(QuestFrame, seq, 52);
LAB_AT(QuestFrame, pieces, 56);
LAB_AT(QuestFrame, fail_parameters, 58);
LAB_AT(QuestFrame, fail_picture, 60);
LAB_AT(QuestFrame, fail_other, 62);

static_assert(sizeof(QuestInterval) == 160);
LAB_AT(QuestInterval, presentation_time_us, 8);
LAB_AT(QuestInterval, acquire_ns, 16);
LAB_AT(QuestInterval, end_ns, 24);
LAB_AT(QuestInterval, drawn_head, 32);
LAB_AT(QuestInterval, real_head, 60);
LAB_AT(QuestInterval, path_head, 88);
LAB_AT(QuestInterval, submitted_head, 116);
LAB_AT(QuestInterval, display_period_ns, 144);
LAB_AT(QuestInterval, end_result, 148);
LAB_AT(QuestInterval, should_render, 152);
LAB_AT(QuestInterval, pose_source, 154);
LAB_AT(QuestInterval, seq, 156);

static_assert(sizeof(MacFrame) == 192);
LAB_AT(MacFrame, sample_id, 8);
LAB_AT(MacFrame, packet_received_ns, 16);
LAB_AT(MacFrame, pose_read_ns, 24);
LAB_AT(MacFrame, submitted_ns, 32);
LAB_AT(MacFrame, encode_start_ns, 40);
LAB_AT(MacFrame, copy_done_ns, 48);
LAB_AT(MacFrame, encode_done_ns, 56);
LAB_AT(MacFrame, first_write_ns, 64);
LAB_AT(MacFrame, last_write_ns, 72);
LAB_AT(MacFrame, hand_sample_id, 80);
LAB_AT(MacFrame, drawn_head, 88);
LAB_AT(MacFrame, sent_head, 116);
LAB_AT(MacFrame, hand, 144);
LAB_AT(MacFrame, horizon_ms, 172);
LAB_AT(MacFrame, frame_index, 176);
LAB_AT(MacFrame, bytes, 180);
LAB_AT(MacFrame, seq, 184);
LAB_AT(MacFrame, match, 188);
LAB_AT(MacFrame, outcome, 189);
LAB_AT(MacFrame, keyframe, 190);

static_assert(sizeof(PlayerFrame) == 24);
LAB_AT(PlayerFrame, gpu_ns, 8);
LAB_AT(PlayerFrame, scene_work, 16);
LAB_AT(PlayerFrame, seq, 20);

static_assert(sizeof(Event) == 56);
LAB_AT(Event, value, 8);
LAB_AT(Event, pose, 16);
LAB_AT(Event, type, 44);
LAB_AT(Event, seq, 48);
#undef LAB_AT

} // namespace lab
