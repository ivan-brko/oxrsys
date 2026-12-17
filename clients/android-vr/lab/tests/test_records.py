# SPDX-License-Identifier: MPL-2.0
"""The Quest client's records, checked against what the fake headset and the fake Mac saw."""
import re
import struct
import unittest

from client import DISPLAY_0, PERIOD, XR_MINUS_MONOTONIC, ClientTest, lab_records, order_text

ZERO = (0.0,) * 7


def floats(values):
    return struct.unpack("7f", struct.pack("7f", *values))


class Records(ClientTest):
    def test_one_run(self):
        out = self.client(order_text(), refreshes=13000, hands=1)
        self.assertFalse(out.order_left)
        self.assertIn("LAB order accepted: run", out.log)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual((out.header["run_id"], out.header["path"], out.header["path_sha256"], out.header["room_space"]),
                         ("run", "none", "none", 1))
        self.assertEqual(out.header["app_id"], "net.demonixis.oxrsys.android.labtest")
        self.assertRegex(out.header["commit"], "^[0-9a-f]{40}$")
        samples, frames, intervals = (out.records[n] for n in ("samples", "frames", "intervals"))
        # The main loop of develop does not draw again after the order to end.
        self.assertEqual([v["display_ns"] for v in intervals], [DISPLAY_0 + n * PERIOD for n in range(1, 13001)])

        # One sample per packet, with exactly what the packet contains. The last packet is not read by the fake Mac.
        self.assertEqual([s["id"] for s in samples][:len(out.packets)], [p[0] for p in out.packets])
        self.assertGreaterEqual(len(out.packets), len(samples) - 1)
        for s, p in zip(samples, out.packets):
            self.assertEqual(s["head"], floats(p[9:16]))
            self.assertEqual(s["hand"], floats(p[35:42]))
            self.assertLessEqual(s["sample_ns"], s["sent_ns"])
            self.assertEqual(s["view_state_flags"], 15)

        # Every picture was drawn with the sample of the refresh before, and is shown one refresh later.
        self.assertGreater(len(frames), 12990)
        shown = {v["presentation_time_us"]: v for v in intervals}
        by_id = {s["id"]: s for s in samples}
        for f in frames[:-1]:
            first = shown[f["presentation_time_us"]]
            self.assertEqual(f["sample_id"], first["display_ns"] - PERIOD)
            self.assertEqual((first["pose_source"], first["end_result"], first["should_render"]), (1, 0, 1))
            times = [by_id[f["sample_id"]]["sent_ns"], f["first_receive_ns"], f["last_receive_ns"], f["last_submit_ns"],
                     f["decoder_output_ns"], first["acquire_ns"], first["end_ns"]]
            self.assertEqual(times, sorted(times))
            self.assertNotIn(0, times)
            self.assertEqual(f["pieces"], 3 if f["frame_index"] % 100 == 1 else 4)
            self.assertEqual((f["fail_parameters"], f["fail_picture"], f["fail_other"]), (0, 0, 0))
            for a, b in zip(first["drawn_head"], by_id[f["sample_id"]]["head"]):
                self.assertAlmostEqual(a, b, places=6)
        for v in intervals:
            self.assertEqual(v["submitted_head"], v["drawn_head"])
            self.assertEqual(v["path_head"], ZERO)
            self.assertEqual(v["display_period_ns"], PERIOD)
        # 10 s of steady tracking, then one period. The path is off, so only MeasureStart is written.
        self.assertEqual([e[0] for e in out.events],
                         ["ClockOffset", "Connected", "ClockOffset", "ClockOffset", "ClockOffset",
                          "MeasureStart", "ClockOffset", "ClockOffset", "Exit"])
        start = next(i for i in range(1, 2000) if i * PERIOD >= 10_000_000_000)
        length = next(i for i in range(1, 20000) if i * PERIOD >= 120_000_000_000)
        self.assertEqual(out.events[5][1], DISPLAY_0 + (1 + start + length) * PERIOD)

    def test_decoder_is_described_once(self):
        out = self.client(order_text(), refreshes=300)
        lines = [line.split(": ", 2)[1:] for line in out.log.splitlines() if line.startswith("OXRSys-Decoder: LAB decoder")]
        self.assertEqual([what for what, _ in lines],
                         ["LAB decoder image reader", "LAB decoder component", "LAB decoder format asked",
                          "LAB decoder input format", "LAB decoder output format at start", "LAB decoder first buffer"])
        text = dict(lines)
        self.assertEqual(text["LAB decoder component"], "c2.qti.hevc.decoder.low_latency (createCodecByName)")
        self.assertIn("low-latency: int32(1)", text["LAB decoder input format"])
        for key, value in (("operating-rate", 32767), ("priority", 0)):
            self.assertIn(f"{key}: int32({value})", text["LAB decoder format asked"])
        self.assertIn("usage=0x", text["LAB decoder first buffer"])

    def test_low_latency_component_and_its_fallbacks(self):
        for low_latency, component, note in (
                (1, "c2.qti.hevc.decoder.low_latency (createCodecByName)", None),
                (0, "c2.fake.hevc.decoder (createDecoderByType)",
                 "Low-latency decoder c2.qti.hevc.decoder.low_latency is not available, using createDecoderByType"),
                (2, "c2.fake.hevc.decoder (createDecoderByType)",
                 "Low-latency decoder c2.qti.hevc.decoder.low_latency refused the format (-10002), using createDecoderByType")):
            with self.subTest(low_latency=low_latency):
                out = self.client(order_text(), refreshes=300, low_latency=low_latency)
                components = re.findall("LAB decoder component: (.*)", out.log)
                self.assertEqual(components[-1], component)
                if note:
                    self.assertIn(note, out.log)
                asked = re.search("LAB decoder format asked: (.*)", out.log).group(1)
                for key in ("low-latency", "vendor.qti-ext-dec-low-latency.enable",
                            "vendor.qti-ext-dec-picture-order.enable"):
                    self.assertIn(f"{key}: int32(1)", asked)
                self.assertGreater(len(out.records["frames"]), 280)
                self.assertTrue(any(v["acquire_ns"] for v in out.records["intervals"][-10:]))

    def test_unknown_ids_and_fallback_poses(self):
        out = self.client(order_text(), refreshes=900, no_pose_every=7, no_id_every=5)
        frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        seen = set()
        for v in out.records["intervals"]:
            if v["presentation_time_us"]:
                f = frames[v["presentation_time_us"]]
                without_pose = f["frame_index"] % 7 == 0
                self.assertEqual(v["pose_source"], 2 if without_pose else 1, "fallback")
                self.assertEqual(f["sample_id"] == 0, without_pose or f["frame_index"] % 5 == 0)
                seen.add((v["pose_source"], f["sample_id"] == 0))
            else:
                self.assertEqual(v["pose_source"], 3)
        self.assertEqual(seen, {(1, False), (1, True), (2, True)})

    def test_stamps_are_on_the_right_side_of_the_calls(self):
        out = self.client(order_text(), refreshes=600)
        intervals = {v["display_ns"]: v for v in out.records["intervals"]}
        self.assertGreater(len(out.records["samples"]), 590)
        acquired = 0
        for s in out.records["samples"]:
            locate, header, send = (out.calls[name, s["id"]] for name in ("locate", "header", "send"))
            self.assertLessEqual(s["sample_ns"], locate[0], "sample time is taken before xrLocateViews")
            self.assertLess(locate[1], s["sent_ns"], "sent time is taken after it")
            self.assertLessEqual(s["sent_ns"], header[0], "and before the first byte is sent")
            self.assertLess(header[0], send[0])
            if ("acquire", s["id"]) in out.calls:  # not before the decoder exists
                acquired += 1
                self.assertLess(send[1], out.calls["acquire", s["id"]][0], "the sample is sent before the picture is drawn")
            end = intervals[s["id"]]["end_ns"]
            self.assertLessEqual(out.calls["end", s["id"]][1], end, "end of frame is taken after xrEndFrame")
        self.assertGreater(acquired, 580)
        outputs = [f for f in out.records["frames"] if f["decoder_output_ns"]]
        self.assertGreater(len(outputs), 590)
        for f in outputs:
            release = out.calls["release", f["presentation_time_us"]]
            self.assertLessEqual(f["decoder_output_ns"], release[0], "output time is taken before the release")
            self.assertLess(f["last_submit_ns"], f["decoder_output_ns"])

    def test_measuring_starts_while_the_headset_is_worn(self):
        out = self.client(order_text(), refreshes=12000, worn=1, untracked_at=500)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual([e[1] for e in out.events if e[0] == "MeasureStart"], [DISPLAY_0 + (1 + 901 + 10801) * PERIOD])

    def test_steady_time_starts_again(self):
        for options in ({"no_render_at": 500}, {"invalid_at": 500}, {"locate_fails_at": 500}):
            with self.subTest(options):
                out = self.client(order_text(), refreshes=12700, **options)
                start = [e[1] for e in out.events if e[0] == "MeasureStart"]
                self.assertEqual(start, [DISPLAY_0 + (501 + 901 + 10801) * PERIOD])

    def test_repeated_picture(self):
        out = self.client(order_text(), refreshes=300, hold_at=100)
        pictures = [(v["presentation_time_us"], v["acquire_ns"] != 0) for v in out.records["intervals"]]
        repeats = [i for i in range(1, 300) if pictures[i][0] == pictures[i - 1][0] != 0]
        for i, (picture, first) in enumerate(pictures):
            self.assertEqual(first, picture != 0 and i not in repeats)

    def test_lost_pieces(self):
        # After a piece that the decoder did not take, develop throws pieces away until the next keyframe. The parameter
        # sets of a keyframe go into the decoder together with its picture, in one input buffer.
        # With one buffer per keyframe, every 8th buffer lost hits only P frames and every 6th only keyframes: both runs.
        asked_in_all = 0
        for lose_every in (8, 6):
            with self.subTest(lose_every=lose_every):
                asked_in_all += self.check_lost_pieces(lose_every)
        self.assertGreater(asked_in_all, 0)

    def check_lost_pieces(self, lose_every):
        out = self.client(order_text(), refreshes=600, lose_every=lose_every, keyframe_every=3)
        frames = out.records["frames"]
        taken, waiting = 0, False
        count = {"NoInputBuffer": 0, "AwaitingKeyframe": 0}
        for f in frames:
            keyframe = f["pieces"] == 3
            want = {"parameters": 0, "picture": 0}
            for kind in ["picture"] if keyframe else ["picture", "picture"]:
                if waiting and not keyframe:
                    failure = 4  # AwaitingKeyframe: the decoder is not asked
                else:
                    taken += 1
                    failure = 1 if taken % lose_every == 0 else 0  # NoInputBuffer
                    waiting = failure != 0
                if failure and not want[kind]:
                    want[kind] = failure
                if failure:
                    count["NoInputBuffer" if failure == 1 else "AwaitingKeyframe"] += 1
            self.assertEqual((f["fail_parameters"], f["fail_picture"], f["fail_other"]),
                             (want["parameters"], want["picture"], 0))
        self.assertTrue(all(count.values()))
        # A keyframe that did not go in is asked for again at once, and the request says why (FRAME_LOSS |
        # KEYFRAME_FAILED): at most one such request per failed keyframe, none for a failed P frame.
        failed_keyframes = sum(f["pieces"] == 3 and (f["fail_parameters"] or f["fail_picture"]) for f in frames)
        asked = out.log.count("Requested keyframe reasons=0x9 ")
        self.assertEqual(asked > 0, failed_keyframes > 0)
        self.assertLessEqual(asked, failed_keyframes)
        return asked

    def test_failed_p_frame_is_not_a_failed_keyframe(self):
        # Only the first frame is a keyframe; the 7th piece (a P frame) finds no input buffer. The client then waits
        # for a keyframe and asks with FRAME_LOSS every 150 ms, never with KEYFRAME_FAILED.
        out = self.client(order_text(), refreshes=300, lose_every=7, keyframe_every=100000)
        self.assertIn("Requested keyframe reasons=0x1 ", out.log)
        self.assertNotIn("Requested keyframe reasons=0x9 ", out.log)

    def test_refresh_without_drawing_and_failed_locate(self):
        out = self.client(order_text(), refreshes=300, no_render_at=100, locate_fails_at=200)
        self.assertNotIn(DISPLAY_0 + 100 * PERIOD, [s["id"] for s in out.records["samples"]])
        dark = out.records["intervals"][99]
        self.assertEqual((dark["should_render"], dark["pose_source"], dark["drawn_head"], dark["real_head"]),
                         (0, 0, ZERO, ZERO))
        failed = out.records["intervals"][199]
        self.assertEqual((failed["should_render"], failed["real_head"]), (1, ZERO))
        self.assertEqual({s["id"]: s for s in out.records["samples"]}[failed["display_ns"]]["view_state_flags"], 0)

    def test_reconnect_is_recorded(self):
        out = self.client(order_text(), refreshes=1500, drop_at=300)
        self.assertGreaterEqual([e[0] for e in out.events].count("Connected"), 2)
        self.assertEqual(out.log.count("Reconnecting to server..."), 1)  # once, by the client's own reconnect
        self.assertEqual(self.exit_reason(out), "SessionStopped")

    def test_ends(self):
        for options, reason, last in (
                ({"stop_at": 500}, "SessionStopped", 500), ({"pause_at": 500}, "SessionStopped", 500),
                ({"boot_jump_at": 500}, "EndTime", 500)):
            with self.subTest(options):
                out = self.client(order_text(), refreshes=5000, **options)
                self.assertEqual(self.exit_reason(out), reason)
                self.assertLessEqual(out.ends[-1][0], last + 1)
                end = lab_records.quest_end_ns(out.records["events"])
                self.assertEqual(end is None, reason != "EndTime")
                for name in ("samples", "frames", "intervals"):
                    self.assertEqual(lab_records.lost_records(out.records[name], end), 0, name)

    def test_end_time_without_any_picture(self):
        for resume in (0, 1):
            out = self.client(order_text(), session=0, resume=resume, boot_jump_pass=50)
            self.assertEqual((self.exit_reason(out), out.ends), ("EndTime", []))

    def test_order_is_refused(self):
        def older_run(files):
            (files / "lab/run").mkdir(parents=True)
            (files / "lab/run/quest-frames.labrec").write_text("older")
        for order, prepare in ((order_text(created=-121), None), (order_text(end=0), None), ("", None),
                               (order_text("standard-v2", "0" * 64), None), (order_text(), older_run)):
            with self.subTest(order):
                out = self.client(order, prepare, refreshes=1500, drop_at=300) if prepare is None else \
                    self.normal_start_with_older_run(order, prepare)
                self.assertFalse(out.order_left)
                self.assertIn("LAB order refused: ", out.log)
                self.assertIn("android_main returned", out.log)

    def normal_start_with_older_run(self, order, prepare):
        # Reading the older, broken file is not the point here.
        folder_files = {}
        real = self.client.__func__
        def keep(files):
            prepare(files)
            folder_files["frames"] = files / "lab/run/quest-frames.labrec"
        out = real(self, order, keep, refreshes=100)
        self.assertEqual(folder_files["frames"].read_text(), "older")
        self.assertEqual([p.name for p in folder_files["frames"].parent.iterdir()], ["quest-frames.labrec"])
        return out

    def test_normal_start_without_order(self):
        out = self.client(None, refreshes=1500, drop_at=300, pause_at=1000)
        self.assertNotIn("LAB", out.log)
        self.assertFalse((out.files / "lab").exists())
        self.assertIn("Reconnecting to server", out.log)
        self.assertIn("android_main returned", out.log)
        self.assertEqual(out.ends[-1][0], 1500)

    def test_missing_time_conversion_is_not_zero(self):
        without = self.client(order_text(), refreshes=600, timespec=0)
        self.assertNotIn("ClockOffset", [e[0] for e in without.events])
        self.assertIn("LAB clock offset cannot be measured: the runtime lacks XR_KHR_convert_timespec_time", without.log)
        self.assertIn("LAB clock offset missing", without.log)

        # The extension is the only one added, and neither the sent nor the shown poses change with it.
        with_it = self.client(order_text(), refreshes=600)
        enabled = [re.search("Enabled OpenXR extensions: (.*)", out.log).group(1).replace(",", " ").split() for out in
                   (without, with_it)]
        self.assertEqual(enabled[0] + ["XR_KHR_convert_timespec_time"], enabled[1])
        self.assertEqual(without.packets[:590], with_it.packets[:590])
        self.assertEqual(without.ends[:590], with_it.ends[:590])

    def test_a_jump_of_the_clocks_can_be_seen(self):
        out = self.client(order_text(), refreshes=13000, offset_jump_at=8000)
        offsets = [e[2] - XR_MINUS_MONOTONIC for e in out.events if e[0] == "ClockOffset"]
        self.assertEqual(offsets, [0, 0, 0] + [5_000_000] * (len(offsets) - 3))
        self.assertTrue(lab_records.clock_offset_faults(out.records["events"]))  # the bench sees it too


if __name__ == "__main__":
    unittest.main()
