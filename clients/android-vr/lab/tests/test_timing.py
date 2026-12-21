# SPDX-License-Identifier: MPL-2.0
"""FrameTiming, the report for the Mac's phase lock (Protocol.h): one per picture that is shown for the first time, with
how long before the wake-up of its refresh it left the decoder and how many refreshes passed since the picture before.
Version 2 (32 bytes) adds how far ahead of its display time the runtime woke the app (wakeLeadNs).
In every build, the normal one too. FAKE_HEADSET: a build with records; FAKE_NORMAL: the normal build."""
import os
import unittest

import client

SEQUENCE, REFRESHES, PERIOD_NS, PRESENTATION_NS, BEFORE_WAKE_NS, SIZE, VERSION, WAKE_LEAD_NS = range(8)


class Timing(client.ClientTest):
    def test_one_report_per_new_picture_matches_the_records(self):
        out = self.client(client.order_text(), refreshes=3000, hold_at=1500)
        timing = out.timing
        self.assertGreater(len(timing), 2500)
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        self.assertEqual({(t[SIZE], t[VERSION], t[PERIOD_NS]) for t in timing}, {(32, 2, client.PERIOD)})
        # The fake's XrTime counts refreshes from 9000 s: no lead that makes sense, none sent, and one warning.
        self.assertEqual({t[WAKE_LEAD_NS] for t in timing}, {0})
        self.assertEqual(out.log.count("FrameTiming goes without it"), 1)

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

    def lead_run(self, lead_us, **options):
        out = self.client(client.order_text(), refreshes=600, xr_lead_us=lead_us, **options)
        self.assertGreater(len(out.timing), 400)
        self.assertEqual([t[SEQUENCE] for t in out.timing], list(range(len(out.timing))))
        self.assertEqual({(t[SIZE], t[VERSION], t[PERIOD_NS]) for t in out.timing}, {(32, 2, client.PERIOD)})
        return out

    def test_the_wake_lead(self):
        # XrTime on the client's clock, as on a Quest: xrWaitFrame returns 30 ms before the predicted display time.
        out = self.lead_run(30_000)
        intervals = out.records["intervals"]
        firsts = [i for i, v in enumerate(intervals) if v["acquire_ns"] != 0 and v["end_result"] == 0]
        self.assertIn(len(firsts) - len(out.timing), (0, 1))
        for report, i in zip(out.timing, firsts):
            shown = intervals[i]
            self.assertEqual(report[PRESENTATION_NS], shown["presentation_time_us"] * 1000)
            # Predicted display time minus the return of the fake's xrWaitFrame of the refresh that showed the
            # picture; the client wakes a little after that return.
            fake_lead = shown["display_ns"] - out.waits[shown["display_ns"]]
            self.assertLessEqual(report[WAKE_LEAD_NS], fake_lead)
            self.assertLess(fake_lead - report[WAKE_LEAD_NS], 2_000_000)
            self.assertGreater(report[WAKE_LEAD_NS], 28_000_000)
        # The fake's XrTime is CLOCK_MONOTONIC + 0.78 s: the lab build measured that and did not assume one epoch.
        self.assertIn("XrTime minus steady_clock", out.log)
        self.assertNotIn("FrameTiming goes without it", out.log)

    def test_no_wake_lead_out_of_its_range(self):
        # Under 1 ms or over 200 ms is no lead of a runtime on the same clock: 0, not known.
        for lead_us in (500, 250_000):
            out = self.lead_run(lead_us)
            self.assertEqual({t[WAKE_LEAD_NS] for t in out.timing}, {0}, lead_us)

    def test_a_mac_of_version_1_reads_the_first_24_bytes(self):
        # A Mac that knows only version 1 copies the first 24 bytes of the 32: all it knows is where it was.
        out = self.lead_run(30_000, mac_reads_v1=1)
        self.assertEqual({t[WAKE_LEAD_NS] for t in out.timing}, {0})
        intervals = out.records["intervals"]
        firsts = [i for i, v in enumerate(intervals) if v["acquire_ns"] != 0 and v["end_result"] == 0]
        frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        for report, i in zip(out.timing, firsts):
            shown = intervals[i]
            self.assertEqual(report[PRESENTATION_NS], shown["presentation_time_us"] * 1000)
            decoded = frames[shown["presentation_time_us"]]["decoder_output_ns"]
            self.assertGreater(shown["acquire_ns"] - decoded - report[BEFORE_WAKE_NS], 0)
        for report, (before, i) in zip(out.timing[1:], zip(firsts, firsts[1:])):
            self.assertEqual(report[REFRESHES], i - before)

    def test_no_report_while_the_display_switches(self):
        # The display starts at 72 Hz, as a Quest's does, and has the 90 Hz asked for three refreshes later. Pictures
        # shown before carry no report: every report has the period of the rate the stream runs at.
        out = self.client(client.order_text(), refreshes=900, rates=1)
        self.assertIn("asks for 90 Hz, the display has 72 Hz", out.log)
        intervals = out.records["intervals"]
        shown_at_72 = [v for v in intervals
                       if v["acquire_ns"] != 0 and v["end_result"] == 0 and v["display_period_ns"] == 13_888_889]
        self.assertGreater(len(shown_at_72), 0, "no picture was shown before the switch: the test shows nothing")
        timing = out.timing
        self.assertGreater(len(timing), 600)
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        self.assertEqual({t[PERIOD_NS] for t in timing}, {client.PERIOD})
        reported = {t[PRESENTATION_NS] for t in timing}
        self.assertFalse(reported & {v["presentation_time_us"] * 1000 for v in shown_at_72})
        # Refreshes count from the picture before, reported or not: the first report too.
        firsts = [i for i, v in enumerate(intervals) if v["acquire_ns"] != 0 and v["end_result"] == 0]
        place = {intervals[i]["presentation_time_us"] * 1000: n for n, i in enumerate(firsts)}
        self.assertGreater(place[timing[0][PRESENTATION_NS]], 0)
        for report in timing:
            n = place[report[PRESENTATION_NS]]
            self.assertEqual(report[REFRESHES], firsts[n] - firsts[n - 1], n)

    def test_reports_when_the_display_never_has_the_rate(self):
        # The display ignores the request and stays at 72 Hz: after the wait for the switch (2 s in lab builds) the
        # reports come, with the period that the display really has.
        out = self.client(client.order_text(), refreshes=600, rates=1, rate_after_ms=600_000, real_time=1)
        self.assertIn("asks for 90 Hz, the display has 72 Hz", out.log)
        self.assertIn("not reached", out.log)
        timing = out.timing
        self.assertGreater(len(timing), 200)
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        self.assertEqual({t[PERIOD_NS] for t in timing}, {13_888_889})

    def test_the_normal_build_reports_too(self):
        client.PROGRAM = os.environ["FAKE_NORMAL"]
        try:
            # XrTime 0.78 s ahead of CLOCK_MONOTONIC: the normal build assumes one epoch and so finds no lead that
            # makes sense; it sends none and warns once.
            out = self.client(None, refreshes=600, xr_lead_us=30_000)
        finally:
            client.PROGRAM = os.environ["FAKE_HEADSET"]
        self.assertEqual(out.log.count("FrameTiming goes without it"), 1)
        self.assertGreater(len(out.timing), 400)
        self.assertEqual([t[SEQUENCE] for t in out.timing], list(range(len(out.timing))))
        self.assertEqual({(t[SIZE], t[VERSION]) for t in out.timing}, {(32, 2)})
        self.assertEqual({t[WAKE_LEAD_NS] for t in out.timing}, {0})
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
