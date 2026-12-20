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

    # --- A decoder that stops working (DecoderHealth.h) -----------------------------------------------------------

    def codecs(self, out):
        """How many codecs were made, and the error returns of each deleted one."""
        made = len(re.findall(r"FAKE codec \d+ made", out.log))
        errors = {int(n): int(e) for n, e in re.findall(r"FAKE codec (\d+) deleted after (\d+) error returns", out.log)}
        return made, errors

    def race_codecs(self, out):
        """The H.264 codec of a codec change and the H.265 one of a rebuild that raced it, by number."""
        avc = [int(n) for n in re.findall(r"FAKE codec (\d+) made: \S*avc", out.log)]
        hevc = [int(n) for n in re.findall(r"FAKE codec (\d+) made: \S*hevc", out.log)]
        self.assertEqual((len(avc), len(hevc)), (1, 2), "one H.264 codec, and the first and the rebuild's H.265 ones")
        self.assertEqual(hevc[0], 1)
        return avc[0], hevc[1]

    def pictures_at_the_end(self, out):
        return sum(f["decoder_output_ns"] != 0 for f in out.records["frames"][-60:])

    def test_decoder_error_rebuilds(self):
        # From its 50th input buffer the first codec is in its error state: every call returns -10000 at once. In real
        # time, so that a second rebuild a second later would be seen.
        out = self.client(order_text(), refreshes=400, keyframe_every=10, codec_error_at=50, real_time=1)
        self.assertRegex(out.log, r"Decoder error: (dequeueInputBuffer|dequeueOutputBuffer|queueInputBuffer) "
                                  r"returned -10000")
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("Rebuilding the decoder: it reported an error", out.log)
        made, errors = self.codecs(out)
        self.assertEqual(made, 2)
        # The output thread pauses after an error instead of spinning on the dead codec until it is replaced.
        self.assertLess(errors[1], 200)
        self.assertIn("FAKE codec 2 first input: keyframe", out.log)
        rebuilt = out.log.index("Rebuilding the decoder: ")
        self.assertIn("Requested keyframe reasons=0x4 detail=1", out.log[rebuilt:])
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_decoder_without_output_rebuilds(self):
        # From its 50th input buffer the first codec takes everything and gives nothing.
        out = self.client(order_text(), refreshes=300, keyframe_every=10, codec_stuck_at=50, codec_stuck_takes=1000,
                          real_time=1)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("Rebuilding the decoder: no picture 500 ms after a whole keyframe", out.log)
        self.assertNotIn("Decoder error: ", out.log)
        self.assertEqual(self.codecs(out)[0], 2)
        # The new decoder has no reference pictures: the P frames before the next keyframe stay out.
        self.assertIn("FAKE codec 2 first input: keyframe", out.log)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_decoder_refusing_input_rebuilds(self):
        # From its 50th input buffer the first codec has no free buffer any more, and gives nothing.
        out = self.client(order_text(), refreshes=400, keyframe_every=10, codec_stuck_at=50, real_time=1)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("Rebuilding the decoder: it refused input for 1 s", out.log)
        # Only the first input buffer of a codec is waited for, not every one that a full or dead codec refuses.
        self.assertNotIn("waited for an input buffer again", out.log)
        self.assertEqual(self.codecs(out)[0], 2)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_healthy_decoder_is_kept(self):
        # 6 s in real time with a decoder that works: never a new one, and only the first input buffer is waited for.
        out = self.client(order_text(), refreshes=540, keyframe_every=10, real_time=1)
        self.assertNotIn("Rebuilding the decoder: ", out.log)
        self.assertNotIn("waited for an input buffer again", out.log)
        self.assertEqual(self.codecs(out)[0], 1)
        self.assertGreater(self.pictures_at_the_end(out), 55)
        # Now and then no free input buffer, as at the start of every run on the headset: no reason for a new decoder.
        out = self.client(order_text(), refreshes=400, keyframe_every=10, lose_every=23, real_time=1)
        self.assertIn("buffers refused over", out.log)
        self.assertNotIn("Rebuilding the decoder: ", out.log)
        self.assertNotIn("Decoder error: ", out.log)
        self.assertNotIn("waited for an input buffer again", out.log)
        self.assertEqual(self.codecs(out)[0], 1)

    def test_resume_after_not_drawing(self):
        # For 2 s the app does not draw (shouldRender false): the image reader fills up, the decoder gives no picture
        # and takes no input. When drawing starts again the decoder empties the reader and goes on: no new one.
        out = self.client(order_text(), refreshes=500, keyframe_every=10, no_render_at=150, no_render_for=180,
                          real_time=1)
        intervals = out.records["intervals"]
        self.assertEqual(sum(v["should_render"] == 0 for v in intervals), 180)
        refused = [float(ms) for ms in re.findall(r"buffers refused over ([0-9.]+) ms", out.log)]
        self.assertGreater(max(refused), 1500)  # the reader really was full
        self.assertNotIn("Rebuilding the decoder: ", out.log)
        self.assertEqual(self.codecs(out)[0], 1)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_new_decoder_takes_only_whole_keyframes(self):
        # The first keyframe comes without its VPS, as when a decoder is built in the middle of a keyframe. It stays
        # out, so the decoder, which would die on it, gets the next whole one.
        out = self.client(order_text(), refreshes=150, keyframe_every=10, strict_parameters=1, cut_first_keyframe=1)
        first = out.records["frames"][0]
        self.assertEqual((first["pieces"], first["fail_picture"]), (3, 4))  # AwaitingKeyframe
        self.assertNotIn("error state", out.log)
        self.assertNotIn("Rebuilding the decoder: ", out.log)
        self.assertIn("FAKE codec 1 first input: keyframe", out.log)
        self.assertEqual(self.codecs(out)[0], 1)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_rebuild_does_not_stop_drawing(self):
        # Starting a new codec takes 300 ms. It is built beside the old one, without the decoder's lock: the app draws
        # on meanwhile.
        out = self.client(order_text(), refreshes=300, keyframe_every=10, codec_error_at=50, codec_start_ms=300,
                          real_time=1)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("FAKE codec 2 starts slowly", out.log)
        ends = [v["end_ns"] for v in out.records["intervals"]]
        self.assertLess(max(b - a for a, b in zip(ends, ends[1:])), 150_000_000)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_new_decoder_when_the_old_one_holds_the_hardware(self):
        # No second codec starts while the dead one exists: it is taken out and stopped first, then the new one starts.
        # Stopping the dead one and starting a new one take 300 ms each, without the decoder's lock: the app draws on,
        # and the network thread makes no decoder of its own meanwhile.
        out = self.client(order_text(), refreshes=400, keyframe_every=10, codec_error_at=50, codec_limit=1,
                          codec_start_ms=300, codec_stop_ms=300, real_time=1)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("FAKE codec 2 cannot start while 1 others exist", out.log)
        self.assertIn("the old one is shut down first", out.log)
        self.assertIn("FAKE codec 1 stops slowly", out.log)
        self.assertEqual(self.codecs(out)[0], 3)
        self.assertIn("FAKE codec 3 first input: keyframe", out.log)
        ends = [v["end_ns"] for v in out.records["intervals"]]
        self.assertLess(max(b - a for a, b in zip(ends, ends[1:])), 150_000_000)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_new_decoder_does_not_start_twice(self):
        # Neither the new codec beside the dead one nor the one after the dead one is shut down starts. The client
        # gives up on this rebuild, and the next NAL unit makes a decoder as at the start.
        out = self.client(order_text(), refreshes=400, keyframe_every=10, codec_error_at=50, codec_start_fails=2)
        self.assertEqual(out.log.count("FAKE codec 2 does not start"), 1)
        self.assertEqual(out.log.count("FAKE codec 3 does not start"), 1)
        self.assertIn("The new decoder did not start either", out.log)
        self.assertEqual(self.codecs(out)[0], 4)
        self.assertIn("FAKE codec 4 first input: keyframe", out.log)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_codec_change_after_a_fallback(self):
        # The dead codec is shut down first and the new one comes. Afterwards the client still makes a new decoder when
        # the Mac changes to H.264.
        out = self.client(order_text(), refreshes=500, keyframe_every=10, codec_error_at=50, codec_limit=1,
                          h264_from=300)
        self.assertIn("the old one is shut down first", out.log)
        self.assertIn("Video codec changed from 0 to 1; recreating decoder", out.log)
        self.assertEqual(self.codecs(out)[0], 4)
        self.assertRegex(out.log, r"LAB decoder component: c2.qti.avc.decoder.low_latency")
        self.assertIn("FAKE codec 4 first input: keyframe", out.log)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_failed_rebuild_races_a_codec_change(self):
        # The new H.265 codec does not start beside the dead one; meanwhile the Mac has changed to H.264 and the network
        # thread has made an H.264 decoder. That one is not taken out for the fallback.
        out = self.client(order_text(), refreshes=300, keyframe_every=10, codec_error_at=50, codec_start_ms=300,
                          codec_start_fails=1, switch_codec_on_rebuild=1)
        # The worker and the network thread make their codecs at about the same time, in either order.
        avc, hevc = self.race_codecs(out)
        self.assertIn(f"FAKE codec {hevc} does not start", out.log)
        self.assertIn("Video codec changed from 0 to 1; recreating decoder", out.log)
        self.assertNotIn("the old one is shut down first", out.log)
        self.assertEqual(self.codecs(out)[0], 3)
        self.assertIn(f"FAKE codec {avc} first input: keyframe", out.log)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_rebuild_races_a_codec_change(self):
        # While the new H.265 decoder starts (300 ms), the Mac changes to H.264 and the network thread makes an H.264
        # decoder. The new H.265 one is then not used.
        out = self.client(order_text(), refreshes=300, keyframe_every=10, codec_error_at=50, codec_start_ms=300,
                          switch_codec_on_rebuild=1)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("Video codec changed from 0 to 1; recreating decoder", out.log)
        self.assertIn("the new one is not used", out.log)
        self.assertEqual(self.codecs(out)[0], 3)
        avc, hevc = self.race_codecs(out)
        self.assertIn(f"FAKE codec {avc} first input: keyframe", out.log)
        self.assertNotIn(f"FAKE codec {hevc} first input", out.log)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_rebuild_in_the_middle_of_a_keyframe(self):
        # The new decoder takes the place of the dead one after the VPS of a keyframe and before its SPS and slice. The
        # rest of that keyframe stays out of the new decoder, which would die on it; the next whole one goes in.
        out = self.client(order_text(), refreshes=300, keyframe_every=10, codec_error_at=50, codec_start_ms=300,
                          rebuild_mid_keyframe=1, strict_parameters=1)
        self.assertRegex(out.log, r"FAKE the Mac sends the rest of keyframe \d+ after the new decoder came")
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertNotIn("FAKE codec 2 got", out.log)
        self.assertIn("FAKE codec 2 first input: keyframe", out.log)
        self.assertEqual(self.codecs(out)[0], 2)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_h264_keyframe_needs_its_sps(self):
        # H.264 throughout; the first keyframe comes without its SPS and stays out of the new decoder.
        out = self.client(order_text(), refreshes=150, keyframe_every=10, h264_from=1, cut_first_keyframe=1,
                          strict_parameters=1)
        self.assertIn("LAB decoder component: c2.qti.avc.decoder.low_latency", out.log)
        self.assertEqual(out.records["frames"][0]["fail_picture"], 4)  # AwaitingKeyframe
        self.assertNotIn("error state", out.log)
        self.assertIn("FAKE codec 1 first input: keyframe", out.log)
        self.assertEqual(self.codecs(out)[0], 1)
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_stream_starting_with_p_frames(self):
        # As from the Mac after a reconnect that is not a new ClientConnect: the new connection starts in the middle
        # of a group of pictures. The P frames stay out of the new decoder, it asks for a keyframe, the Mac answers.
        out = self.client(order_text(), refreshes=600, keyframe_every=100000, drop_at=150, start_mid_gop=1,
                          answer_keyframes=1, strict_parameters=1)
        self.assertGreaterEqual([e[0] for e in out.events].count("Connected"), 2)
        self.assertNotIn("error state", out.log)
        self.assertEqual(self.codecs(out)[0], 2)
        self.assertIn("FAKE codec 2 first input: keyframe", out.log)
        after = [f for f in out.records["frames"] if f["frame_index"] > 150]
        self.assertEqual(after[0]["fail_picture"], 4)  # AwaitingKeyframe
        self.assertGreater(self.pictures_at_the_end(out), 50)

    def test_first_input_is_waited_for(self):
        # A new codec offers its first input buffer 4 ms after its start. The first keyframe still goes in.
        out = self.client(order_text(), refreshes=100, keyframe_every=10, first_input_after_us=4000)
        first = out.records["frames"][0]
        self.assertEqual((first["pieces"], first["fail_parameters"], first["fail_picture"]), (3, 0, 0))
        self.assertNotEqual(first["decoder_output_ns"], 0)
        self.assertNotIn("Rebuilding the decoder: ", out.log)

    def test_ordered_decoder_faults(self):
        # A whole keyframe is fine for a decoder that needs both parameter sets with the slice, and nothing is ordered.
        out = self.client(order_text(), refreshes=150, keyframe_every=10, strict_parameters=1)
        self.assertNotIn("LAB decoder fault", out.log)
        self.assertNotIn("error state", out.log)
        self.assertNotEqual(out.records["frames"][0]["decoder_output_ns"], 0)
        self.assertEqual(self.codecs(out)[0], 1)

        # The first input buffer is refused on order: that keyframe is lost, the next one shows a picture, no rebuild.
        out = self.client(order_text() + "decoder_fault=refuse_first_input\n", refreshes=150, keyframe_every=10)
        self.assertIn("LAB decoder fault ordered: refuse_first_input", out.log)
        self.assertEqual(out.log.count("LAB decoder fault: the first input buffer is refused"), 1)
        self.assertEqual(out.records["frames"][0]["fail_picture"], 1)  # NoInputBuffer
        self.assertNotIn("Rebuilding the decoder: ", out.log)
        self.assertEqual(self.codecs(out)[0], 1)
        self.assertGreater(self.pictures_at_the_end(out), 50)

        # The failed starts of 17 Dec: the first keyframe goes in without its VPS and the decoder dies. Now it is
        # replaced, and the picture comes.
        out = self.client(order_text() + "decoder_fault=first_keyframe_without_parameters\n", refreshes=150,
                          keyframe_every=10, strict_parameters=1)
        self.assertEqual(out.log.count("LAB decoder fault: the first keyframe goes in without its first parameter set"),
                         1)
        self.assertIn("FAKE codec 1 got a keyframe without its parameter sets", out.log)
        self.assertIn("Rebuilding the decoder: it reported an error", out.log)
        self.assertEqual(self.codecs(out)[0], 2)
        self.assertGreater(self.pictures_at_the_end(out), 50)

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
        # (in the order of the client's list: XR_EXT_performance_settings, enabled in every lab run, comes after it)
        self.assertEqual(enabled[1].count("XR_KHR_convert_timespec_time"), 1)
        self.assertNotIn("XR_KHR_convert_timespec_time", enabled[0])
        self.assertEqual(enabled[0], [name for name in enabled[1] if name != "XR_KHR_convert_timespec_time"])
        self.assertEqual(without.packets[:590], with_it.packets[:590])
        self.assertEqual(without.ends[:590], with_it.ends[:590])

    def test_a_jump_of_the_clocks_can_be_seen(self):
        out = self.client(order_text(), refreshes=13000, offset_jump_at=8000)
        offsets = [e[2] - XR_MINUS_MONOTONIC for e in out.events if e[0] == "ClockOffset"]
        self.assertEqual(offsets, [0, 0, 0] + [5_000_000] * (len(offsets) - 3))
        self.assertTrue(lab_records.clock_offset_faults(out.records["events"]))  # the bench sees it too


if __name__ == "__main__":
    unittest.main()
