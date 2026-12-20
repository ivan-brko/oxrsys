"""Reads and writes the files of lab_records.h. Standard library only. Meanings and units: lab_records.h.

read(path) gives (header, records): a dict and a list of dicts with the field names of the header file.
Poses are tuples of seven numbers: x y z, then quaternion x y z w.
"""

import struct
from bisect import bisect_left
from pathlib import Path
from statistics import median

MAGIC = b"VRLABREC"
VERSION = 1

# (field, struct code); "pose" stands for seven 32-bit floats, "Ns" for zero-terminated text.
COMMON = [("magic", "8s"), ("version", "I"), ("record_kind", "I"), ("header_size", "I"), ("record_size", "I"),
          ("run_id", "48s"), ("commit", "48s"), ("app_id", "64s")]
QUEST = COMMON + [("path", "32s"), ("path_sha256", "72s"), ("room_space", "I"), ("reserved", "I")]

RECORDS = {
    1: ("MacFrame", [
        ("presentation_time_us", "q"), ("sample_id", "q"), ("packet_received_ns", "q"), ("pose_read_ns", "q"),
        ("submitted_ns", "q"), ("encode_start_ns", "q"), ("copy_done_ns", "q"), ("encode_done_ns", "q"),
        ("first_write_ns", "q"), ("last_write_ns", "q"), ("hand_sample_id", "q"), ("drawn_head", "pose"),
        ("sent_head", "pose"), ("hand", "pose"), ("horizon_ms", "f"), ("frame_index", "I"), ("bytes", "I"),
        ("seq", "I"), ("match", "B"), ("outcome", "B"), ("keyframe", "B"), ("reserved", "B")]),
    2: ("QuestSample", [
        ("id", "q"), ("sample_ns", "q"), ("sent_ns", "q"), ("head", "pose"), ("hand", "pose"),
        ("view_state_flags", "I"), ("seq", "I")]),
    3: ("QuestFrame", [
        ("presentation_time_us", "q"), ("sample_id", "q"), ("first_receive_ns", "q"), ("last_receive_ns", "q"),
        ("last_submit_ns", "q"), ("decoder_output_ns", "q"), ("frame_index", "I"), ("seq", "I"), ("pieces", "H"),
        ("fail_parameters", "H"), ("fail_picture", "H"), ("fail_other", "H")]),
    4: ("QuestInterval", [
        ("display_ns", "q"), ("presentation_time_us", "q"), ("acquire_ns", "q"), ("end_ns", "q"),
        ("drawn_head", "pose"), ("real_head", "pose"), ("path_head", "pose"), ("submitted_head", "pose"),
        ("display_period_ns", "I"), ("end_result", "i"), ("should_render", "H"), ("pose_source", "H"), ("seq", "I")]),
    5: ("PlayerFrame", [("time_ns", "q"), ("gpu_ns", "q"), ("scene_work", "I"), ("seq", "I")]),
    6: ("Event", [
        ("time_ns", "q"), ("value", "q"), ("pose", "pose"), ("type", "I"), ("seq", "I"), ("reserved", "I")]),
}
EVENTS = {"MeasureStart": 1, "ClockOffset": 2, "Exit": 3, "Connected": 4, "LocalOrigin": 5, "PathStart": 6, "RearmStart": 7,
          "RearmEnd": 8}
EXIT_REASONS = {"EndTime": 1, "HeadsetMoved": 2, "TrackingLost": 3, "Other": 4, "StreamLost": 5, "SessionStopped": 6, "TrackingJump": 7}
# The other enums of lab_records.h, without their "Unknown = 0".
ENUMS = {
    "RoomSpace": {"Stage": 1, "Local": 2},
    "PieceBits": {"Parameters": 1, "KeyPicture": 2, "Picture": 4, "Other": 8},
    "SubmitFailure": {"None": 0, "NoInputBuffer": 1, "BufferTooSmall": 2, "QueueRefused": 3, "AwaitingKeyframe": 4,
                      "NoDecoder": 5},
    "PoseSource": {"Exact": 1, "Fallback": 2, "None": 3},
    "SampleMatch": {"Exact": 1, "TieBroken": 2, "Ambiguous": 3, "Unmatched": 4},
    "FrameOutcome": {"Sent": 1, "Replaced": 2, "SendDropped": 3, "EncodeFailed": 4, "SendFailed": 5},
}
MAX_CLOCK_OFFSET_CHANGE_NS = 1_000_000  # used twice in clock_offset_faults
END_GAP_NS = 100_000_000  # 9 refreshes. More between the last record and the end of the run: records are missing
FULL_TRACKING = 15  # all four bits of QuestSample.view_state_flags: position and orientation valid and tracked
UNKNOWN_POSE = (0.0,) * 7


class FormatError(Exception):
    pass


def _struct(fields):
    return struct.Struct("<" + "".join("7f" if code == "pose" else code for _, code in fields))


def layout(fields):
    """[(field, offset, size)], for comparing with the C++ side."""
    out, offset = [], 0
    for name, code in fields:
        size = struct.calcsize("<7f" if code == "pose" else "<" + code)
        out.append((name, offset, size))
        offset += size
    return out


def _unpack(fields, values):
    out, i = {}, 0
    for name, code in fields:
        if code == "pose":
            out[name] = tuple(values[i:i + 7])
            i += 7
            continue
        value = values[i]
        i += 1
        if code.endswith("s") and name != "magic":
            value = value.split(b"\0", 1)[0].decode("utf-8")
        out[name] = value
    return out


def _pack(fields, record):
    values = []
    for name, code in fields:
        value = record.get(name, UNKNOWN_POSE if code == "pose" else "" if code.endswith("s") else 0)
        if code == "pose":
            values.extend(value)
        elif code.endswith("s") and name != "magic":
            data = value.encode("utf-8")
            if len(data) >= int(code[:-1]):
                raise FormatError(f"{name} is too long")
            values.append(data)
        else:
            values.append(value)
    return _struct(fields).pack(*values)


def read(path):
    data = Path(path).read_bytes()
    common = _struct(COMMON)
    if len(data) < common.size or data[:8] != MAGIC:
        raise FormatError(f"{path}: not a record file")
    header = _unpack(COMMON, common.unpack_from(data))
    if header["version"] != VERSION:
        raise FormatError(f"{path}: format version {header['version']}, expected {VERSION}")
    if header["record_kind"] not in RECORDS:
        raise FormatError(f"{path}: unknown record kind {header['record_kind']}")
    quest = _struct(QUEST)
    if header["header_size"] == quest.size and len(data) >= quest.size:
        header = _unpack(QUEST, quest.unpack_from(data))
    elif header["header_size"] != common.size:
        raise FormatError(f"{path}: header size {header['header_size']}")
    name, fields = RECORDS[header["record_kind"]]
    record = _struct(fields)
    if header["record_size"] != record.size:
        raise FormatError(f"{path}: {name} has {header['record_size']} bytes, expected {record.size}")
    body = data[header["header_size"]:]
    whole = len(body) - len(body) % record.size  # a killed program may leave part of a record
    return header, [_unpack(fields, values) for values in record.iter_unpack(body[:whole])]


def write(path, header, records):
    """header: run_id, commit, app_id, record_kind, and for a Quest file also path, path_sha256, room_space."""
    fields = RECORDS[header["record_kind"]][1]
    head = QUEST if "room_space" in header else COMMON
    header = dict(header, magic=MAGIC, version=VERSION, header_size=_struct(head).size,
                  record_size=_struct(fields).size)
    Path(path).write_bytes(_pack(head, header) + b"".join(_pack(fields, r) for r in records))


def lost_records(records, end_ns=None):
    """How many records of a WHOLE file are missing, 0 if none. Do not cut the list to the measured time first.

    At the start and in between, `seq` tells the number. At the end nothing tells it, so a file that stops more than
    END_GAP_NS before `end_ns` counts as one more: then the result is a lower bound. `end_ns` is on the clock of the
    records: quest_end_ns(events) for the Quest files, mac_end_ns(quest_frames) for the Mac files. With None the end is
    not checked.
    """
    lost, last = 0, -1
    for record in records:
        lost += max(record["seq"] - last - 1, 0)
        last = record["seq"]
    if end_ns is not None:
        time = next((k for k in ("sample_ns", "first_receive_ns", "submitted_ns", "end_ns", "time_ns")
                     if records and k in records[0]), None)
        lost += time is None or end_ns - records[-1][time] > END_GAP_NS
    return lost


def quest_end_ns(events):
    """Time of the Exit event, monotonic. None without one, and for every other reason than EndTime: after a lost
    connection or lost tracking the records may rightly stop earlier."""
    return next((e["time_ns"] for e in events
                 if e["type"] == EVENTS["Exit"] and e["value"] == EXIT_REASONS["EndTime"]), None)


def reconnects(quest_events):
    """(before, after) the start, which is PathStart, or MeasureStart without one. Those before are normal, one after
    makes the run invalid. Without any start all count as before."""
    kinds = [e["type"] for e in sorted(quest_events, key=lambda e: e["seq"])]
    start = next((kinds.index(EVENTS[name]) for name in ("PathStart", "MeasureStart") if EVENTS[name] in kinds),
                 len(kinds))
    before = kinds[:start].count(EVENTS["Connected"])
    return max(before - 1, 0), kinds[start:].count(EVENTS["Connected"])


def mac_end_ns(quest_frames):
    """The Mac knows no Exit event. Its files must reach the last frame that arrived at the Quest, whose presentation
    time is a Mac time. None if no frame arrived."""
    return max((f["presentation_time_us"] * 1000 for f in quest_frames), default=None)


def _offset_points(events):
    """[(monotonic ns, offset ns)] of all ClockOffset events, in the order of time. Empty if one end is missing."""
    points = sorted({e["time_ns"]: e["value"] for e in events if e["type"] == EVENTS["ClockOffset"]}.items())
    return points if len(points) > 1 else []


def _on_line(t, a, b):
    return a[1] + (b[1] - a[1]) * (t - a[0]) // (b[0] - a[0])


def clock_offset_change_ns(events):
    """Last minus first ClockOffset value. None if either is missing."""
    points = _offset_points(events)
    return points[-1][1] - points[0][1] if points else None


def clock_offset_faults(events):
    """Why the clock offset makes the run invalid, as texts. Empty if it does not. Rules: order.md."""
    points, limit = _offset_points(events), MAX_CLOCK_OFFSET_CHANGE_NS
    if not points:
        return ["a ClockOffset event is missing"]
    out, values = [], [v for _, v in points]
    if max(values) - min(values) > limit:
        out.append(f"the clock offset differs by {(max(values) - min(values)) / 1e6} ms between its extremes")
    off = max((abs(v - _on_line(t, a, b)) for a, (t, v), b in zip(points, points[1:], points[2:])), default=0)
    if off > limit:
        out.append(f"a ClockOffset event is {off / 1e6} ms off the line between its neighbours")
    return out


def clock_offset(events):
    """Function: monotonic ns on the Quest -> OpenXR time minus monotonic time, ns, there. None if it is unknown.

    OpenXR time = t + offset(t), in a straight line from each ClockOffset event to the next. Needs the one of the start
    and the one of the end. With None, every difference between display_ns and a monotonic time is unknown, and the run
    is invalid. See also clock_offset_faults.
    """
    points = _offset_points(events)
    if not points:
        return None
    times = [t for t, _ in points]

    def offset(t):
        i = min(max(bisect_left(times, t), 1), len(points) - 1)
        return _on_line(t, points[i - 1], points[i])
    return offset


def refresh_numbers(intervals):
    """Number of the refresh of each QuestInterval, from 0. A jump by more than 1 means refreshes missed by the app.

    Counted from neighbour to neighbour. Elapsed time divided by the period would be wrong: the real period differs a
    little from display_period_ns, and in a long run that adds up to whole refreshes.
    A period of 0 is unknown: the median of the known ones stands in, or else the median distance of two neighbours.
    """
    numbers = [0] if intervals else []
    steps = [b["display_ns"] - a["display_ns"] for a, b in zip(intervals, intervals[1:])]
    known = [v["display_period_ns"] for v in intervals if v["display_period_ns"] > 0] or [s for s in steps if s > 0]
    usual = median(known) if known else 1
    for step, b in zip(steps, intervals[1:]):
        numbers.append(numbers[-1] + max(round(step / (b["display_period_ns"] or usual)), 1))
    return numbers
