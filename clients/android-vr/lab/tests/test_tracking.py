# SPDX-License-Identifier: MPL-2.0
"""Three tracking samples per refresh (OXRSYS_TRACKING_SAMPLES_PER_REFRESH=3, as in the packages): the frame loop's sample
goes out at once from the tracking thread, and two more follow, a third and two thirds of a refresh later. Each is
predicted as far ahead as the frame loop's, so its id (timestampNs) is its sample time plus the same lead, and the ids
keep growing. The records hold every sample, and the path drives the poses of all of them.
FAKE_HEADSET: such a build with the path (OXRSYS_LAB_MOTION); FAKE_RECORDS: one with records only. The fake runs in real
time here, one refresh per period, because the thread's samples are timed by the clock."""
import os
import statistics
import unittest

import client
from client import PERIOD
import test_motion
from test_motion import PATH_START, motion_order
from test_records import floats

HAND_JOINTS = 7  # column of packets.csv: sum of all hand joint values


class Tracking(client.ClientTest):
    # Motion's checks, without its tests.
    near = test_motion.Motion.near
    check_refresh = test_motion.Motion.check_refresh
    check_packet = test_motion.Motion.check_packet

    def run_records(self, **options):
        client.PROGRAM = os.environ["FAKE_RECORDS"]
        try:
            return self.client(client.order_text(), real_time=1, **options)
        finally:
            client.PROGRAM = os.environ["FAKE_HEADSET"]

    def series(self, samples):
        """The samples by refresh: the frame loop's sample (its id is a display time) and the ones after it."""
        displays = {client.DISPLAY_0 + n * PERIOD for n in range(1, 100000)}
        refreshes = []
        for s in samples:
            if s["id"] in displays:
                refreshes.append([s])
            elif refreshes:
                refreshes[-1].append(s)
        return refreshes

    def test_three_samples_per_refresh(self):
        out = self.run_records(refreshes=900, hands=1)
        samples = out.records["samples"]
        ids = [s["id"] for s in samples]
        self.assertEqual(ids, sorted(set(ids)), "unique and growing")
        # Every packet is a sample, with what it holds; the last ones may still be on the way.
        self.assertEqual(ids[:len(out.packets)], [p[0] for p in out.packets])
        # Samples the fake Mac did not read any more are from the last refreshes only (sent while the run ended).
        self.assertGreater(len(out.packets), 0.95 * len(samples))
        for s in samples[len(out.packets):]:
            self.assertLess(s["id"], out.packets[-1][0] + 3 * PERIOD)
        for s, p in zip(samples, out.packets):
            self.assertEqual(s["head"], floats(p[9:16]))
            self.assertLessEqual(s["sample_ns"], s["sent_ns"])
            self.assertNotEqual(s["sent_ns"], 0)
            self.assertEqual(s["view_state_flags"], 15)
            self.assertGreater(p[HAND_JOINTS], 0, "hand joints in every sample")
        refreshes = self.series(samples)
        self.assertGreater(len(refreshes), 850)
        counts = [len(r) for r in refreshes[5:-5]]
        # Three per refresh; a late wake-up of the fake or of the thread (a busy Mac) may cost one now and then.
        self.assertGreater(counts.count(3), 0.8 * len(counts))
        self.assertLessEqual(max(counts), 3)
        offsets = {1: [], 2: []}
        for r in refreshes[5:-5]:
            first = r[0]
            lead = first["id"] - first["sample_ns"]
            for k, s in enumerate(r[1:], 1):
                # Predicted as far as the frame loop's sample, and before the next refresh's display time.
                self.assertEqual(s["id"], s["sample_ns"] + lead)
                self.assertLess(s["id"], first["id"] + PERIOD)
                offsets[k].append(s["sample_ns"] - first["sample_ns"])
        # A third and two thirds of a refresh after the frame loop's, never earlier. Later by how late the thread wakes:
        # on a busy Mac, and under nice (as lab/test.sh runs), macOS lets timers of such processes slip by milliseconds.
        for k, want in ((1, PERIOD / 3), (2, 2 * PERIOD / 3)):
            self.assertGreater(min(offsets[k]), want - 100_000, k)
            self.assertLess(statistics.median(offsets[k]), want + PERIOD / 3, k)
        self.assertLess(statistics.median(offsets[1]), statistics.median(offsets[2]))
        # The time stamps sit on the right side of the calls, for the new samples too.
        # Every sample was located for its own predicted time (the fake logs the time asked for).
        for s in samples:
            located = out.calls.get(("locate", s["id"]))
            self.assertIsNotNone(located, s["id"])
            self.assertLessEqual(s["sample_ns"], located[0])
            sent = out.calls.get(("send", s["id"]))
            if sent is not None:
                self.assertLessEqual(s["sent_ns"], sent[0])
        # The frame loop's own calls are as before: views once, head, both hands.
        self.assertEqual({tuple(e[3:6]) for e in out.ends[5:]}, {(1, 5, 2)})
        # No sample after the end of the run.
        exit_ns = [e[1] for e in out.events if e[0] == "Exit"][0]
        self.assertLessEqual(max(s["sent_ns"] for s in samples), exit_ns)

    def test_path_drives_every_sample(self):
        # The fake Mac draws half a refresh after the frame loop's sample, so that the newest sample it has is mostly
        # an extra one. At the start of the refresh it nearly always had the frame loop's own: whether an extra one
        # came first was a race (1-4 pictures of 435), which the client's extra lab work (lab/all-quest) made rarer.
        out = self.client(motion_order(), refreshes=PATH_START + 450, real_time=1, hands=1, mac_late_us=PERIOD // 2000)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        start = client.DISPLAY_0 + PATH_START * PERIOD
        self.assertEqual({e[0]: e[1] for e in out.events}["PathStart"], start)
        displays = {client.DISPLAY_0 + n * PERIOD for n in range(1, 100000)}
        between = [p for p in out.packets if p[0] not in displays and p[0] > start + PERIOD]
        self.assertGreater(len(between), 600)
        for packet in between:
            self.check_packet(packet, start)
        for packet in [p for p in out.packets if p[0] in displays and p[0] > start][::5]:
            self.check_packet(packet, start)
        # Each picture was drawn with the path at its sample, whichever of the three that was.
        out.frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        between_ids = {p[0] for p in between}
        drawn_between = 0
        for n in range(PATH_START + 5, PATH_START + 440, 3):
            interval = out.records["intervals"][n - 1]
            frame = out.frames.get(interval["presentation_time_us"])
            drawn_between += frame is not None and frame["sample_id"] in between_ids
            self.check_refresh(out, n, start, 0.05, 0.001)
        self.assertGreater(drawn_between, 0)


if __name__ == "__main__":
    unittest.main()
