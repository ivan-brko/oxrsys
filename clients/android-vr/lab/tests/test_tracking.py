# SPDX-License-Identifier: MPL-2.0
"""Three tracking samples per refresh (OXRSYS_TRACKING_SAMPLES_PER_REFRESH=3, as in the packages): the frame loop's sample
goes out at once from the tracking thread, and two more follow, a third and two thirds of a refresh later. Each is
predicted as far ahead as the frame loop's, so its id (timestampNs) is its sample time plus the same lead, and the ids
keep growing. The records hold every sample, and the path drives the poses of all of them. With the lab word
"samplephase", and without an order, the Mac's SamplePhase reports move one extra sample to where the Mac wants it, and
a backup 1 ms before it.
FAKE_HEADSET: such a build with the path (OXRSYS_LAB_MOTION); FAKE_RECORDS: one with records only. The fake runs in real
time here, one refresh per period, because the thread's samples are timed by the clock."""
import os
import re
import statistics
import unittest

import client
from client import PERIOD
import test_motion
from test_motion import PATH_START, motion_order
from test_records import floats

HAND_JOINTS = 7  # column of packets.csv: sum of all hand joint values
SAMPLE_PHASE_BIT = 0x40000000  # CLIENT_CAPABILITY_LAB_SAMPLE_PHASE


def perf(text):
    return lambda files: (files / "lab-perf.txt").write_text(text)


def capabilities(out):
    found = re.findall(r"FAKE client capabilities 0x([0-9a-f]+)", out.log)
    return [int(c, 16) for c in found]


class Tracking(client.ClientTest):
    # Motion's checks, without its tests.
    near = test_motion.Motion.near
    check_refresh = test_motion.Motion.check_refresh
    check_packet = test_motion.Motion.check_packet

    def run_records(self, order=True, **options):
        client.PROGRAM = os.environ["FAKE_RECORDS"]
        try:
            return self.client(client.order_text() if order is True else order, real_time=1, **options)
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

    def sent_offsets(self, out, settle=150, field="sent_ns"):
        """Times of the extra samples after the frame loop's (sent_ns: what sample phase aims at; sample_ns: when they
        were taken, as the even spacing is planned), by their place in the refresh, once settled."""
        offsets = {1: [], 2: []}
        for r in self.series(out.records["samples"])[settle:-5]:
            if len(r) == 3:
                for k, s in enumerate(r[1:], 1):
                    offsets[k].append(s[field] - r[0][field])
        return offsets

    def check_phased(self, out, refreshes):
        """The backup sample, by the client's plan and not by when this Mac woke the thread: macOS ends a wait of some ms
        late by about half of it, so that the backup often goes out together with the timed one. On a headset it does not
        (0.98 ms before it in eight runs). refreshes: when the frame loop's sample was taken and when the backup and the
        timed one were sent, in ns, of every settled refresh with all three."""
        # The client's last line with a phase: the offsets that it was sending at (10 s after the first line).
        lines = re.findall(r"LAB samplephase phase_us=(\d+) send_cost_us=(\d+) offsets_us=(\d+),(\d+) .*"
                           r" phased_refreshes=[1-9]", out.log)
        self.assertTrue(lines, out.log[-2000:])
        phase, cost, backup, timed = map(int, lines[-1])
        self.assertLessEqual(abs(phase - 6000), 700, lines[-1])
        self.assertLessEqual(abs(timed + cost - phase), 50, lines[-1])
        self.assertLessEqual(abs(timed - backup - 1000), 10, lines[-1])
        self.assertGreaterEqual(len(refreshes), 800)
        for taken, backup_sent, timed_sent in refreshes:
            # The plan moves by some 30 us from refresh to refresh, with the send cost.
            self.assertGreater(backup_sent - taken, backup * 1000 - 100_000)
            self.assertLess(backup_sent, timed_sent)

    def test_sample_phase_places_a_sample_where_the_mac_wants_it(self):
        # The fake Mac's reports say: a sample 6 ms after the frame loop's sample would arrive the margin before its
        # read. The client sends one there (it plans earlier by what an extra sample takes to go out), and the other
        # extra 1 ms before it as a backup.
        out = self.run_records(refreshes=1000, mac_sample_phase_us=6000, prepare=perf("samplephase"))
        self.assertIn("LAB perf options: samplephase", out.log)
        self.assertNotIn("LAB everyday", out.log)
        self.assertTrue(capabilities(out) and all(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
        phased = [int(m) for m in re.findall(r"LAB samplephase .* phased_refreshes=(\d+)", out.log)]
        self.assertGreater(max(phased, default=0), 0, out.log[-2000:])  # the line every 10 s, after the first
        offsets = self.sent_offsets(out)
        self.assertGreater(len(offsets[2]), 300)
        self.assertLess(abs(statistics.median(offsets[2]) - 6_000_000), 700_000, statistics.median(offsets[2]))
        self.check_phased(out, [(r[0]["sample_ns"], r[1]["sent_ns"], r[2]["sent_ns"])
                                for r in self.series(out.records["samples"])[150:-5] if len(r) == 3])
        # Still unique, growing ids, each predicted as far as the frame loop's sample.
        ids = [s["id"] for s in out.records["samples"]]
        self.assertEqual(ids, sorted(set(ids)))

    def packet_offsets(self, out, settle):
        """As sent_offsets, from the packets and the fake's times of sending: without an order there are no records."""
        offsets = {1: [], 2: []}
        sent = [{"id": p[0], "sent_ns": out.calls["send", p[0]][0]} for p in out.packets if ("send", p[0]) in out.calls]
        for r in self.series(sent)[settle:-5]:
            if len(r) == 3:
                for k, s in enumerate(r[1:], 1):
                    offsets[k].append(s["sent_ns"] - r[0]["sent_ns"])
        return offsets

    def test_without_an_order_one_sample_is_timed(self):
        # Everyday use of a lab build: as with the word in a bench run, and the file does not count.
        out = self.run_records(order=None, refreshes=1000, mac_sample_phase_us=6000, prepare=perf("p1 p2 surface"))
        self.assertEqual(out.log.count("LAB everyday: samplephase on (no accepted order)"), 1)
        self.assertNotIn("LAB perf", out.log)
        self.assertNotIn("LAB surface", out.log)
        self.assertNotIn("FAKE performance level", out.log)
        self.assertFalse((out.files / "lab").exists())
        self.assertTrue(capabilities(out) and all(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
        phased = [int(m) for m in re.findall(r"LAB samplephase .* phased_refreshes=(\d+)", out.log)]
        self.assertGreater(max(phased, default=0), 0, out.log[-2000:])
        offsets = self.packet_offsets(out, settle=150)
        self.assertGreater(len(offsets[2]), 300)
        self.assertLess(abs(statistics.median(offsets[2]) - 6_000_000), 700_000, statistics.median(offsets[2]))
        sent = [{"id": p[0]} for p in out.packets if ("send", p[0]) in out.calls]
        # The frame loop's sample was taken just before the fake's xrLocateViews began.
        self.check_phased(out, [(out.calls["locate", r[0]["id"]][0], out.calls["send", r[1]["id"]][0],
                                 out.calls["send", r[2]["id"]][0]) for r in self.series(sent)[150:-5] if len(r) == 3])
        ids = [p[0] for p in out.packets]
        self.assertEqual(ids, sorted(set(ids)))

    def test_after_a_refused_order_the_samples_are_as_without_one(self):
        # This Mac has no sample_phase: the client asks, nothing comes, and the samples stay evenly spaced.
        out = self.run_records(order=client.order_text(created=-121), refreshes=500, prepare=perf("p1"))
        self.assertIn("LAB order refused: ", out.log)
        self.assertEqual(out.log.count("LAB everyday: samplephase on (no accepted order)"), 1)
        self.assertNotIn("LAB perf", out.log)
        self.assertTrue(capabilities(out) and all(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
        self.assertRegex(out.log, r"LAB samplephase .* reports_used=0 .* phased_refreshes=0 ")
        offsets = self.packet_offsets(out, settle=20)
        for k in (1, 2):
            self.assertGreater(len(offsets[k]), 100)
            self.assertLess(abs(statistics.median(offsets[k]) - k * PERIOD / 3), PERIOD / 3, k)

    def test_sample_phase_with_a_display_period_that_jitters(self):
        # On a Quest, xrWaitFrame's predictedDisplayPeriod differs by a few hundred ns from refresh to refresh (a 120 Hz
        # run: 589 different values, never more than 4 equal in a row). That is one rate: the reports still place the
        # phased sample, as with a constant period.
        out = self.run_records(refreshes=1000, mac_sample_phase_us=6000, period_jitter_ns=500,
                               prepare=perf("samplephase"))
        self.assertTrue(capabilities(out) and all(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
        lines = re.findall(r"LAB samplephase phase_us=(\S+) .* phased_refreshes=(\d+)", out.log)
        self.assertGreater(max([int(p) for _, p in lines], default=0), 0, out.log[-2000:])
        known = [int(phase) for phase, _ in lines if phase != "unknown"]
        self.assertTrue(known, lines)
        self.assertLess(abs(statistics.median(known) - 6000), 700, known)
        offsets = self.sent_offsets(out)
        self.assertGreater(len(offsets[2]), 300)
        self.assertLess(abs(statistics.median(offsets[2]) - 6_000_000), 700_000, statistics.median(offsets[2]))
        ids = [s["id"] for s in out.records["samples"]]
        self.assertEqual(ids, sorted(set(ids)))
        # The first line comes before any report: the phase is not known, and the line says so (not 0).
        self.assertEqual(lines[0][0], "unknown", lines[0])

    def test_sample_phase_without_reports_keeps_the_even_spacing(self):
        # An old Mac, or sample_phase off: the client asks, nothing comes, the samples stay a third of a refresh apart.
        out = self.run_records(refreshes=500, prepare=perf("samplephase"))
        self.assertTrue(capabilities(out) and all(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
        self.assertRegex(out.log, r"LAB samplephase .* reports_used=0 .* phased_refreshes=0 ")
        offsets = self.sent_offsets(out, settle=20, field="sample_ns")
        for k in (1, 2):
            self.assertGreater(min(offsets[k]), k * PERIOD / 3 - 100_000, k)
            self.assertLess(statistics.median(offsets[k]), k * PERIOD / 3 + PERIOD / 3, k)

    def test_sample_phase_reports_to_a_client_without_the_word_change_nothing(self):
        # In a bench run a client without the lab word does not ask, and drops the reports of a Mac that sends them
        # anyway: without the file, and with one that has other words.
        for prepare in (None, perf("cache")):
            with self.subTest(file=prepare is not None):
                out = self.run_records(refreshes=500, mac_sample_phase_us=6000, prepare=prepare)
                self.assertTrue(capabilities(out))
                self.assertFalse(any(c & SAMPLE_PHASE_BIT for c in capabilities(out)))
                self.assertNotIn("LAB samplephase", out.log)
                self.assertNotIn("LAB everyday", out.log)
                offsets = self.sent_offsets(out, settle=20, field="sample_ns")
                for k in (1, 2):
                    self.assertGreater(min(offsets[k]), k * PERIOD / 3 - 100_000, k)
                    self.assertLess(statistics.median(offsets[k]), k * PERIOD / 3 + PERIOD / 3, k)


if __name__ == "__main__":
    unittest.main()
