# SPDX-License-Identifier: MPL-2.0
"""Lab packages for 120 Hz (LAB_DISPLAY_RATE_HZ=120 lab/build.sh): they ask for 120 Hz when the session is created, and
everything that the client measures in refreshes follows the display period of 8.333 ms: the FrameTiming reports for
the Mac's phase lock, the period in the records, and the extra tracking samples a third and two thirds of a refresh
after the frame loop's. The Mac's announce still decides the rate once connected, in both directions.
FAKE_PLAIN120, FAKE_MOTION120: lab builds at 120 Hz with 3 tracking samples per refresh (as the packages);
FAKE_PLAIN90: the lab build at 90 Hz with records."""
import math
import os
import re
import statistics
import unittest

import client
from test_motion import motion_order
from test_perf import gpu, options
from test_timing import BEFORE_WAKE_NS, PERIOD_NS, REFRESHES, SEQUENCE, SIZE, VERSION

PERIOD = 8_333_333  # round(1e9 / 120), as OpenXR gives it


class Rate120(client.ClientTest):
    def run_program(self, program, order, prepare=None, **options):
        client.PROGRAM = os.environ[program]
        try:
            return self.client(order, prepare, **options)
        finally:
            client.PROGRAM = os.environ["FAKE_HEADSET"]

    def steps(self, program, order, **options):
        out = self.run_program(program, order, **{"refreshes": 600, "rates": 1, "drop_at": 300, **options})
        return re.findall(r"asks for .*|ClientConnect.*refresh=\d+Hz|Display refresh \d+Hz (?:reached|not reached).*",
                          out.log)

    def test_120_hz_builds_ask_for_120_hz_at_the_start(self):
        for program, order in (("FAKE_PLAIN120", client.order_text()), ("FAKE_MOTION120", motion_order())):
            lab = self.steps(program, order, hz=120)
            print("\n".join(lab))
            asks = [line for line in lab if line.startswith("asks")]
            self.assertEqual(asks, ["asks for 120 Hz, the display has 72 Hz"], program)
            self.assertLess(lab.index(asks[0]), min(i for i, line in enumerate(lab) if line.startswith("ClientConnect")))
            self.assertEqual([line[-5:] for line in lab if line.startswith("ClientConnect")], ["120Hz", "120Hz"], program)
            self.assertTrue(any(line.startswith("Display refresh 120Hz reached") for line in lab), program)

    def test_the_mac_decides_the_rate(self):
        # A 120 Hz package with a Mac set to 90 Hz streams at 90 Hz, and a 90 Hz package with a Mac set to 120 Hz at
        # 120 Hz: the package's rate only spares the switch at the first connection.
        # Whether the display had reached the first rate when the announce came is a race of the fake.
        lab = self.steps("FAKE_PLAIN120", client.order_text(), hz=90)
        self.assertEqual([line.split(",")[0] for line in lab if line.startswith("asks")],
                         ["asks for 120 Hz", "asks for 90 Hz"])
        self.assertEqual([line[-4:] for line in lab if line.startswith("ClientConnect")], ["90Hz", "90Hz"])
        lab = self.steps("FAKE_PLAIN90", client.order_text(), hz=120)
        self.assertEqual([line.split(",")[0] for line in lab if line.startswith("asks")],
                         ["asks for 90 Hz", "asks for 120 Hz"])
        self.assertEqual([line[-5:] for line in lab if line.startswith("ClientConnect")], ["120Hz", "120Hz"])

    def test_frame_timing_and_records_at_120_hz(self):
        # The display starts at 72 Hz, as a Quest's does, and has 120 Hz three refreshes after the request.
        out = self.run_program("FAKE_PLAIN120", client.order_text(), refreshes=3000, hold_at=1500, rates=1, hz=120)
        timing = out.timing
        self.assertGreater(len(timing), 2500)
        self.assertEqual([t[SEQUENCE] for t in timing], list(range(len(timing))))
        # The reports carry the 120 Hz period, none the 90 Hz one, and none the 72 Hz one of the 3 refreshes before the
        # display switched: no report is sent before the display has the rate asked for.
        self.assertEqual({(t[SIZE], t[VERSION]) for t in timing}, {(32, 2)})
        self.assertEqual({t[PERIOD_NS] for t in timing}, {PERIOD})
        self.assertIn(2, [t[REFRESHES] for t in timing])
        self.assertTrue(all(-PERIOD < t[BEFORE_WAKE_NS] < 1_000_000_000 for t in timing))
        intervals = out.records["intervals"]
        self.assertGreater(len(intervals), 2500)
        self.assertEqual({v["display_period_ns"] for v in intervals[5:]}, {PERIOD})
        displays = [v["display_ns"] for v in intervals[5:]]
        self.assertEqual({b - a for a, b in zip(displays, displays[1:])}, {PERIOD})
        self.assertIn("refresh=120Hz", out.log)

    def test_three_samples_per_refresh_at_120_hz(self):
        out = self.run_program("FAKE_PLAIN120", client.order_text(), refreshes=1200, real_time=1, rates=1, hz=120)
        samples = out.records["samples"]
        ids = [s["id"] for s in samples]
        self.assertEqual(ids, sorted(set(ids)), "unique and growing")
        # The frame loop's samples have a display time as their id.
        displays = {v["display_ns"] for v in out.records["intervals"]}
        refreshes = []
        for s in samples:
            if s["id"] in displays:
                refreshes.append([s])
            elif refreshes:
                refreshes[-1].append(s)
        self.assertGreater(len(refreshes), 1100)
        counts = [len(r) for r in refreshes[5:-5]]
        self.assertGreater(counts.count(3), 0.8 * len(counts))
        self.assertLessEqual(max(counts), 3)
        offsets = {1: [], 2: []}
        for r in refreshes[5:-5]:
            lead = r[0]["id"] - r[0]["sample_ns"]
            for k, s in enumerate(r[1:], 1):
                self.assertEqual(s["id"], s["sample_ns"] + lead)
                self.assertLess(s["id"], r[0]["id"] + PERIOD)
                offsets[k].append(s["sample_ns"] - r[0]["sample_ns"])
        # A third and two thirds of the 120 Hz refresh: 2.78 and 5.56 ms, not 90 Hz's 3.70 and 7.41 ms. macOS wakes
        # timed waits late, often over 1 ms on a busy Mac and by different amounts for the two waits, so the medians
        # say little; the earliest of over a thousand wake-ups is the due time: none before it, and one close to it.
        for k, want in ((1, PERIOD / 3), (2, 2 * PERIOD / 3)):
            self.assertGreater(min(offsets[k]), want - 100_000, k)
            self.assertLess(min(offsets[k]), want + 450_000, k)
            self.assertLess(statistics.median(offsets[k]), want + PERIOD / 3, k)

    def test_lab_options_at_120_hz(self):
        """lab-perf.txt (test_perf.py) works the same: the stats come every 10 s of display time, 1200 refreshes."""
        out = self.run_program("FAKE_PLAIN120", client.order_text(), options("p1 p2 p3"), refreshes=2600, hz=120)
        self.assertIn("LAB perf options: cpu=high gpu=high fence cache thread", out.log)
        self.assertEqual(re.findall(r"^FAKE performance level (cpu|gpu) (\d+)$", out.log, re.M),
                         [("cpu", "50"), ("gpu", "50")])
        g = gpu(out)
        self.assertEqual((g["unsafe_releases"], g["wrong_binding"], g["glFinish"], g["images_made"]), (0, 0, 0, 3))
        self.assertEqual({v["display_period_ns"] for v in out.records["intervals"]}, {PERIOD})
        refreshes = [int(n) for n in re.findall(r"LAB perf stats: wake_end_us=\S+ n=(\d+)", out.log)]
        self.assertEqual(len(refreshes), 2)
        for n in refreshes:
            self.assertIn(n, (1200, 1201, 1202))


    def test_move_guard_at_120_hz(self):
        """The jump of 19 Dec was seen at 120 Hz: 3.55 and 4.14 cm in two refreshes of 8.3 ms. A pickup still stops
        300 ms after it went over the limit, 36 refreshes here."""
        at = 1 + math.ceil(10e9 / PERIOD) + 300  # PathStart + 300
        out = self.run_program("FAKE_MOTION120", motion_order(), refreshes=at + 900, hz=120, jump_at=at)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(len(out.ends), at + 900)
        self.assertEqual(len(re.findall(r"LAB pose correction 1: 7.7 cm", out.log)), 1)
        for options, within_ms in (({}, 450), ({"pickup_ms": 1000}, 800)):
            out = self.run_program("FAKE_MOTION120", motion_order(), refreshes=at + 900, hz=120, pickup_at=at, **options)
            self.assertEqual(client.EXIT[out.events[-1][2]], "HeadsetMoved")
            stop = out.ends[-1][0]
            self.assertGreaterEqual(stop - at, math.ceil(300e6 / PERIOD))
            self.assertLessEqual((stop - at) * PERIOD, within_ms * 1e6, (options, stop - at))


if __name__ == "__main__":
    unittest.main()
