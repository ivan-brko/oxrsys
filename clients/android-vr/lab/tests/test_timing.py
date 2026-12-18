# SPDX-License-Identifier: MPL-2.0
"""FrameTiming, the report for the Mac's phase lock (Protocol.h): one per picture that is shown for the first time, with
how long before the wake-up of its refresh it left the decoder and how many refreshes passed since the picture before.
In every build, the normal one too. FAKE_HEADSET: a build with records; FAKE_NORMAL: the normal build."""
import os
import unittest

import client

SEQUENCE, REFRESHES, PERIOD_NS, PRESENTATION_NS, BEFORE_WAKE_NS, SIZE, VERSION = range(7)


class Timing(client.ClientTest):
    def test_one_report_per_new_picture_matches_the_records(self):
        out = self.client(client.order_text(), refreshes=3000, hold_at=1500)
        timing = out.timing
        self.assertGreater(len(timing), 2500)
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        self.assertEqual({(t[SIZE], t[VERSION], t[PERIOD_NS]) for t in timing}, {(24, 1, client.PERIOD)})

        intervals = out.records["intervals"]
        frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        firsts = [i for i, v in enumerate(intervals) if v["acquire_ns"] != 0 and v["end_result"] == 0]
        # The last report may still be on its way when the fake Mac stops reading.
        self.assertIn(len(firsts) - len(timing), (0, 1))
        for report, i in zip(timing, firsts):
            shown = intervals[i]
            self.assertEqual(report[PRESENTATION_NS], shown["presentation_time_us"] * 1000)
            # The wake-up comes before the pick-up, a little.
            decoded = frames[shown["presentation_time_us"]]["decoder_output_ns"]
            wake_to_acquire = shown["acquire_ns"] - decoded - report[BEFORE_WAKE_NS]
            self.assertGreater(wake_to_acquire, 0)
            self.assertLess(wake_to_acquire, 50_000_000)
        # Refreshes: those since the picture before, this one included.
        for report, (before, i) in zip(timing[1:], zip(firsts, firsts[1:])):
            self.assertEqual(report[REFRESHES], i - before)
        # The fake Mac sends no picture in one refresh: one repeat.
        self.assertIn(2, [t[REFRESHES] for t in timing])
        self.assertEqual(sum(t[REFRESHES] for t in timing[1:]), firsts[len(timing) - 1] - firsts[0])

    def test_a_decoder_rebuild_keeps_the_reports_right(self):
        # The first codec goes into its error state and a new one is built (DecoderHealth.h). The pending metadata of
        # the old codec goes with it; the pictures of the new one are reported as before, each once, with its own
        # output time.
        out = self.client(client.order_text(), refreshes=900, keyframe_every=10, codec_error_at=200)
        self.assertEqual(out.log.count("Rebuilding the decoder: "), 1)
        self.assertIn("FAKE codec 2 first input: keyframe", out.log)
        timing = out.timing
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        intervals = out.records["intervals"]
        frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        firsts = [i for i, v in enumerate(intervals) if v["acquire_ns"] != 0 and v["end_result"] == 0]
        self.assertIn(len(firsts) - len(timing), (0, 1))
        rebuilt_at = min(f["first_receive_ns"] for f in out.records["frames"] if f["fail_picture"] != 0)
        after = 0
        for report, i in zip(timing, firsts):
            shown = intervals[i]
            self.assertEqual(report[PRESENTATION_NS], shown["presentation_time_us"] * 1000)
            decoded = frames[shown["presentation_time_us"]]["decoder_output_ns"]
            wake_to_acquire = shown["acquire_ns"] - decoded - report[BEFORE_WAKE_NS]
            self.assertGreater(wake_to_acquire, 0)
            self.assertLess(wake_to_acquire, 50_000_000)
            after += decoded > rebuilt_at
        self.assertGreater(after, 400)
        for report, (before, i) in zip(timing[1:], zip(firsts, firsts[1:])):
            self.assertEqual(report[REFRESHES], i - before)
        # The refreshes without a new picture while the decoder was dead count in the first report after it.
        self.assertGreater(max(t[REFRESHES] for t in timing), 2)

    def test_the_normal_build_reports_too(self):
        client.PROGRAM = os.environ["FAKE_NORMAL"]
        try:
            out = self.client(None, refreshes=600)
        finally:
            client.PROGRAM = os.environ["FAKE_HEADSET"]
        self.assertGreater(len(out.timing), 400)
        self.assertEqual([t[SEQUENCE] for t in out.timing], list(range(len(out.timing))))
        self.assertTrue(all(t[BEFORE_WAKE_NS] > -1_000_000_000 for t in out.timing))
        self.assertEqual({t[REFRESHES] for t in out.timing[1:]}, {1})

    def test_a_new_connection_counts_from_zero(self):
        out = self.client(client.order_text(), refreshes=1200, drop_at=600)
        starts = [n for n, t in enumerate(out.timing) if t[SEQUENCE] == 0]
        self.assertEqual(len(starts), 2)
        second = out.timing[starts[1]:]
        self.assertEqual([t[SEQUENCE] for t in second], list(range(len(second))))


if __name__ == "__main__":
    unittest.main()
