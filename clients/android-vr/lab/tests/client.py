# SPDX-License-Identifier: MPL-2.0
"""Starts fake_headset for the tests and reads what it left behind."""
import csv
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parent / "contract"))
import lab_records  # noqa: E402

PROGRAM = os.environ["FAKE_HEADSET"]
DISPLAY_0, PERIOD = 9_000_000_000_000, 11_111_111
XR_MINUS_MONOTONIC = 777_777_777
EVENT = {1: "MeasureStart", 2: "ClockOffset", 3: "Exit", 4: "Connected", 5: "LocalOrigin", 6: "PathStart", 7: "RearmStart",
         8: "RearmEnd"}
EXIT = {1: "EndTime", 2: "HeadsetMoved", 3: "TrackingLost", 4: "Other", 5: "StreamLost", 6: "SessionStopped", 7: "TrackingJump"}
FILES = ("samples", "frames", "intervals", "events")


def order_text(path="none", sha="none", run_id="run", created=0, warmup=0, end=1200):
    now = int(time.time())
    return (f"format=1\nrun_id={run_id}\npath={path}\npath_sha256={sha}\ncreated_s={now + created}\n"
            f"warmup_s={warmup}\nend_s={now + end}\n")


class ClientTest(unittest.TestCase):
    def client(self, order, prepare=None, **options):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        files = folder / "files"
        files.mkdir()
        if order is not None:
            (files / "lab-order.txt").write_text(order)
        if prepare:
            prepare(files)
        done = subprocess.run([PROGRAM, str(folder)] + [f"{k}={v}" for k, v in options.items()], timeout=240,
                              capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        out = SimpleNamespace(log=(folder / "log.txt").read_text(), files=files, records=None)
        out.order_left = (files / "lab-order.txt").exists()
        if (files / "lab/run/quest-events.labrec").exists():
            out.records = {}
            for name in FILES:
                out.header, out.records[name] = lab_records.read(files / f"lab/run/quest-{name}.labrec")
                self.assertEqual([r["seq"] for r in out.records[name]], list(range(len(out.records[name]))), name)
            out.events = [(EVENT[e["type"]], e["time_ns"], e["value"]) for e in out.records["events"]]
        out.packets = [[float(v) if i else int(v) for i, v in enumerate(line)]
                       for line in csv.reader((folder / "packets.csv").read_text().splitlines())]
        out.ends = [[float(v) if i > 5 else int(v) for i, v in enumerate(line)]
                    for line in csv.reader((folder / "ends.csv").read_text().splitlines())]
        timing = folder / "timing.csv"
        out.timing = [[int(v) for v in line] for line in csv.reader(timing.read_text().splitlines())] if timing.exists() else []
        waits = folder / "waits.csv"
        out.waits = dict(map(int, line) for line in csv.reader(waits.read_text().splitlines())) if waits.exists() else {}
        out.calls = {}
        for name, key, start, end in csv.reader((folder / "calls.csv").read_text().splitlines()):
            out.calls[name, int(key)] = (int(start), int(end))
        return out

    def exit_reason(self, out):
        self.assertEqual([e[0] for e in out.events].count("Exit"), 1)
        self.assertEqual(out.events[-1][0], "Exit")
        # Clock comparisons at the start, just before the end, when measuring starts and every 60 s.
        offsets = [e for e in out.events if e[0] == "ClockOffset"]
        self.assertEqual({e[2] for e in offsets}, {XR_MINUS_MONOTONIC})
        self.assertEqual(sorted(offsets, key=lambda e: e[1]), offsets)
        self.assertEqual((out.events[0][0], out.events[-2][0]), ("ClockOffset", "ClockOffset"))
        if out.records["intervals"]:
            self.assertGreater(out.events[-2][1], out.records["intervals"][-1]["end_ns"])
        self.assertEqual(lab_records.clock_offset_change_ns(out.records["events"]), 0)
        self.assertEqual(lab_records.clock_offset_faults(out.records["events"]), [])
        # The activity is closed and everything shut down before the process ends.
        order = [out.log.index(text) for text in ("FAKE ANativeActivity_finish", "XrApp shut down", "LAB run ended")]
        self.assertEqual(order, sorted(order))
        self.assertNotIn("android_main returned", out.log)
        return EXIT[out.events[-1][2]]
