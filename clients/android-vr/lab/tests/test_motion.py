# SPDX-License-Identifier: MPL-2.0
"""The replayed path at both ends and its safety stops, checked with the separate code of path_reference.py."""
import math
import re
import unittest

import path_reference as ref
from client import DISPLAY_0, PERIOD, ClientTest, lab_records, order_text

SHA = "3bd6fa6e570edeace162a5bdc76299500659ca95bacf5daa8614efdc899aa29c"
AIM = ref.about("x", -45)
LEVEL = [0.0, 0.0, 0.0, 1.0]
PATH_START = 1 + math.ceil(10e9 / PERIOD)  # the refresh after 10 s of steady tracking
FIRST_EYE, DRAWN = 6, 13                   # columns of ends.csv: real eye, submitted eye, then the other eye


def motion_order(**changes):
    return order_text("standard-v1", SHA, **changes)


class Motion(ClientTest):
    def near(self, got, want, degrees, metres, text=""):
        turned, moved = ref.difference(got, want)
        for axis, value in zip("xyz", turned):
            self.assertLess(abs(value), degrees, f"{text}: {value} degrees about {axis}")
        for axis, value in zip("xyz", moved):
            self.assertLess(abs(value), metres, f"{text}: {value} m along {axis}")

    def check_refresh(self, out, n, start, degrees, metres):
        """Both ends of refresh n (from 1). Returns head pose of the path and the correction."""
        end, interval = out.ends[n - 1], out.records["intervals"][n - 1]
        self.assertEqual((end[0], end[1], interval["display_ns"]), (n, DISPLAY_0 + n * PERIOD, DISPLAY_0 + n * PERIOD))
        head = ref.path(0, (interval["display_ns"] - start) / 1e9)
        eyes = [ref.pose(end[FIRST_EYE:]), ref.pose(end[FIRST_EYE + 14:])]
        real = eyes[0][0], [(a + b) / 2 for a, b in zip(eyes[0][1], eyes[1][1])]
        drawn = ref.pose(interval["drawn_head"])
        self.near(ref.pose(interval["real_head"]), real, degrees, metres, "R")
        self.near(ref.pose(interval["path_head"]), head, degrees, metres, "H")
        # P is the path in the refresh for which the sample was taken.
        frame = out.frames.get(interval["presentation_time_us"])
        if frame is not None and interval["pose_source"] == 1:
            self.near(drawn, ref.path(0, (frame["sample_id"] - start) / 1e9), degrees, metres, "P")
        self.near(ref.pose(interval["submitted_head"]), ref.submitted(real, head, drawn), degrees, metres, "S")
        for eye, side in ((0, -0.5), (1, 0.5)):
            ipd = math.dist(eyes[0][1], eyes[1][1])
            offset = [side * ipd, 0, 0]
            drawn_eye = drawn[0], [a + b for a, b in zip(drawn[1], ref.turn(drawn[0], offset))]
            got = ref.pose(end[DRAWN + 14 * eye:])
            self.near(got, ref.submitted(real, head, drawn_eye), degrees, metres, f"S of eye {eye}")
            # What the compositor does with it: the correction that a head on the path would need.
            want = ref.submitted((ref.about("x", 0), [0, 0, 0]), head, drawn_eye)
            self.near(ref.seen_by_compositor(real, got), want, degrees, metres, f"correction of eye {eye}")
        return head, ref.difference(drawn, head)

    def check_packet(self, packet, start):
        t = (packet[0] - start) / 1e9
        flags, buttons = int(packet[1]), packet[2]
        self.assertEqual(flags & 0x3, 0, "hand flags")
        self.assertEqual(flags & 0x7FBC, 0x7FBC, "controllers and speeds valid")
        self.assertEqual([buttons] + packet[3:8], [0] * 6)
        self.assertAlmostEqual(packet[8], 0.064, places=5)
        moving = t > 0.001
        for body, at in ((0, 9), (1, 22), (2, 35)):
            self.near(ref.pose(packet[at:]), ref.path(body, t), 1e-3, 2e-6, f"pose {body}")
            linear, angular = ref.speeds(body, t) if moving else ([0] * 3, [0] * 3)
            for got, want in zip(packet[at + 7:at + 13], linear + angular):
                self.assertAlmostEqual(got, want, delta=2e-3, msg=f"speed {body} at {t}")
        # The aim poses sit on the grip poses, 45 degrees down, and move with them.
        for body, aim, speed in ((1, 61, 29), (2, 48, 42)):
            grip = ref.path(body, t)
            self.near(ref.pose(packet[aim:]), (ref.product(grip[0], AIM), grip[1]), 1e-3, 2e-6, f"aim {body}")
            self.assertEqual(packet[aim + 7:aim + 13], packet[speed:speed + 6])

    def test_whole_path(self):
        # Real hands and controllers are there with every button pressed, and a few pictures come late.
        out = self.client(motion_order(), refreshes=PATH_START + 10900, hands=1, hold_at=PATH_START + 4700)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual((out.header["path"], out.header["path_sha256"]), ("standard-v1", SHA))
        events = {e[0]: e[1] for e in out.events}
        start = DISPLAY_0 + PATH_START * PERIOD
        self.assertEqual(events["PathStart"], start)
        self.assertEqual(events["MeasureStart"], start + math.ceil(120e9 / PERIOD) * PERIOD)
        out.frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        biggest = 0
        for n in list(range(1, 4)) + list(range(PATH_START - 3, PATH_START + 10900, 7)):
            _, (turned, _) = self.check_refresh(out, n, start, 0.05, 0.001)
            biggest = max(biggest, abs(turned[1]))
        # One refresh in fast_turn is 2.2 degrees, and one picture there was shown twice.
        for n in range(PATH_START + 4680, PATH_START + 4720):
            _, (turned, _) = self.check_refresh(out, n, start, 0.05, 0.001)
            biggest = max(biggest, abs(turned[1]))
        self.assertGreater(biggest, 2.0)
        for packet in out.packets[:3] + out.packets[PATH_START - 2::7]:
            self.check_packet(packet, start)
        # All original calls stay: views once, head, two grips and two aims, both hands.
        self.assertEqual({tuple(e[3:6]) for e in out.ends}, {(1, 5, 2)})

    def test_standing_path(self):
        # Before PathStart H = P, so the submitted pose is the real one although the two heads are far apart.
        out = self.client(motion_order(), refreshes=600)
        for end in out.ends[3:]:
            for eye in (0, 14):
                self.near(ref.pose(end[DRAWN + eye:]), ref.pose(end[FIRST_EYE + eye:]), 1e-3, 1e-6)
        self.near(ref.pose(out.packets[0][9:]), (ref.about("x", 0), [0, 1.6, 0]), 1e-6, 1e-6)
        self.assertNotIn("PathStart", [e[0] for e in out.events])

    def test_safety_stops(self):
        # A person: the change must last 300 ms (LASTING refreshes) and then stops the run. A step of 6 cm without a turn,
        # still before and after, is a correction of the tracking (test_tracking_jump_of_a_headset_that_lies_still); with
        # 3 degrees it is no correction. The person's real pick-up: test_picked_up_stops_quickly.
        at = PATH_START + 300
        for options, reason in (({"move_at": at, "turn_at": at, "turn_by": 3}, "HeadsetMoved"),
                                ({"turn_at": at}, "HeadsetMoved"),
                                ({"untracked_at": at - 46, "untracked_for": 100}, "TrackingLost"),
                                ({"drop_at": at}, "StreamLost"), ({"stop_at": at}, "SessionStopped"),
                                ({"pause_at": at}, "SessionStopped"), ({"boot_jump_at": at}, "EndTime")):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 3000, **options)
                self.assertEqual(self.exit_reason(out), reason)
                last = out.ends[-1]
                stop = at + (self.LASTING if reason == "HeadsetMoved" else 0)
                self.assertLessEqual(last[0], at + 300 if reason == "StreamLost" else stop + 1)
                if reason in ("HeadsetMoved", "TrackingLost", "EndTime"):
                    self.assertEqual((last[0], last[2]), (stop, 0), "nothing is shown in the refresh of the stop")
                    self.assertEqual(out.records["intervals"][-1]["presentation_time_us"], 0)
                self.assertEqual(out.log.count("FAKE connect loopback port 9944"), 1)
                self.assertNotIn("Reconnecting", out.log)
                self.assertEqual([e[0] for e in out.events].count("Connected"), 1)

    def test_short_loss_of_tracking_does_not_end_the_run(self):
        # 46 refreshes last 0.5 s. Two losses do not add up, and one failed call counts like a loss.
        at = PATH_START + 100
        for options in ({"untracked_for": 46}, {"untracked_for": 1, "locate_fails_at": at + 200},
                        {"untracked_for": 40, "invalid_at": at + 60}):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 600, untracked_at=at, **options)
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                flags = [s["view_state_flags"] for s in out.records["samples"]]
                self.assertEqual(flags.count(7), options["untracked_for"])
                self.assertEqual(len(flags) - flags.count(15) - flags.count(7), len(options) - 1)
                out.frames = {}
                for n in range(at - 1, at + 47):  # the picture stays right meanwhile
                    self.check_refresh(out, n, DISPLAY_0 + PATH_START * PERIOD, 0.05, 0.001)

    def test_movement_during_a_loss_of_tracking(self):
        at = PATH_START + 100
        out = self.client(motion_order(), refreshes=at + 600, untracked_at=at, untracked_for=20, move_at=at + 5)
        self.assertEqual(self.exit_reason(out), "HeadsetMoved")
        self.assertEqual(out.ends[-1][0], at + 20 + self.LASTING)  # 300 ms after it is tracked again

    def test_allowed_movement(self):
        out = self.client(motion_order(), refreshes=PATH_START + 600, shift_at=PATH_START + 300)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(len(out.ends), PATH_START + 600)

    def test_before_the_start_lost_tracking_only_delays(self):
        for options in ({"untracked_at": 499}, {"locate_fails_at": 499}, {"no_render_at": 499},
                        {"move_at": 500}, {"turn_at": 500}, {"drop_at": 200, "move_at": 500}, {"shift_at": 2}):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=PATH_START + 600, **options)
                if "shift_at" in options:  # less than 5 cm and 10 degrees is nothing
                    self.assertIn("PathStart", [e[0] for e in out.events])
                    continue
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertEqual([e[1] for e in out.events if e[0] == "PathStart"],
                                 [DISPLAY_0 + (PATH_START + 499) * PERIOD])
                if "drop_at" in options:
                    continue
                # Without a valid pose the last one counts, never the path's own pose taken for a real one.
                out.frames = {}
                for n in (498, 502, 505):
                    self.check_refresh(out, n, DISPLAY_0 + (PATH_START + 499) * PERIOD, 1e-3, 2e-6)

    def test_lifted_before_the_start(self):
        # It was steady for 10 s, but the connection was lost meanwhile, so the path does not move yet.
        at = PATH_START + 100
        for options in ({"move_at": at, "turn_at": at, "turn_by": 3}, {"turn_at": at}, {"move_at": at, "untracked_at": at},
                        {"move_at": PATH_START + 1}):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=PATH_START + 600, drop_at=500, **options)
                self.assertEqual(self.exit_reason(out), "HeadsetMoved")
                last = options.get("move_at", at) + ("untracked_at" in options) + self.LASTING
                self.assertEqual((out.ends[-1][0], out.ends[-1][2]), (last, 0))
                self.assertNotIn("PathStart", [e[0] for e in out.events])

    def test_lifted_before_the_stop_is_armed(self):
        first, third = "change since the first tracked pose", "third movement before the stop was armed"
        lost = {"untracked_at": 400, "untracked_for": 10}
        for options, rules, last in (
                ({"lift_at": 180}, (first, third), range(181, 360)),
                ({"lift_at": 810}, (first, third), range(811, PATH_START)),
                # Put on while tracking is lost: this is no movement of a tracked headset.
                ({"lift_at": 180, "untracked_at": 170, "untracked_for": 300}, (first,), [470]),
                ({"lift_at": 180, "untracked_at": 170, "untracked_for": 300, "drop_at": 200}, (first,), [470]),
                ({"move_at": 405, "move_by": 210, **lost}, (first,), [410]),
                ({"turn_at": 405, "turn_by": 31, **lost}, (first,), [410]),
                # 18 cm in all
                ({"move_at": 200, "move2_at": 400, "move3_at": 600}, (third,), [600]),
                ({"move_at": 200, "move2_at": 600, "move3_at": 900, "drop_at": 300}, (third,), [900])):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=PATH_START + 1200, **options)
                self.assertEqual(self.exit_reason(out), "HeadsetMoved")
                self.assertIn(out.ends[-1][0], last)
                self.assertEqual(out.ends[-1][2], 0)  # shows nothing
                self.assertNotIn("PathStart", [e[0] for e in out.events])
                found = re.findall(r"LAB headset moved, (.*): ([\d.]+) cm, ([\d.]+) degrees", out.log)
                self.assertEqual(len(found), 1)
                rule, way, turn = found[0][0], float(found[0][1]), float(found[0][2])
                self.assertIn(rule, rules)
                if "lift_at" not in options:
                    self.assertAlmostEqual(way, options.get("move_by", 60) / 10 if "move_at" in options else 0, delta=0.3)
                    self.assertAlmostEqual(turn, options.get("turn_by", 0), delta=0.5)

    def test_small_corrections_before_the_stop_is_armed(self):
        lost = {"untracked_at": 400, "untracked_for": 10}
        for options, start in (
                ({"move_at": 45}, 45), ({"turn_at": 270}, 270),
                ({"move_at": 200, "move2_at": 700}, 700), ({"move_at": 200, "turn_at": 700}, 700),
                # Lost tracking is no movement, and before the first tracked pose nothing counts.
                ({"move_at": 100, "move2_at": 300, **lost}, 410),
                ({"move_at": 405, "move_by": 190, **lost}, 410), ({"turn_at": 405, "turn_by": 29, **lost}, 410),
                ({"move_at": 20, "move_by": 500, "untracked_at": 1, "untracked_for": 49}, 50)):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=PATH_START + 900, **options)
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertEqual(self.path_start(out), start + PATH_START - 1)
                self.assertEqual(out.log.count("LAB movement stop armed"), 1)

    def test_slow_creep_across_a_reconnect(self):
        # Armed at 10 s, then the path starts later, 3 cm further on. 5 cm count from the pose at arming.
        out = self.client(motion_order(), refreshes=3900, drop_at=800, creep=35)
        self.assertLess(self.path_start(out), 1900)
        self.assertEqual(self.exit_reason(out), "HeadsetMoved")
        self.assertAlmostEqual(out.ends[-1][0], PATH_START + 1429, delta=120)
        self.assertIn("LAB headset moved, change since the stop was armed: 5.0 cm", out.log)

    def path_start(self, out):
        starts = [e[1] for e in out.events if e[0] == "PathStart"]
        self.assertEqual(len(starts), 1)
        return (starts[0] - DISPLAY_0) // PERIOD

    def test_two_drops_before_the_start_and_then_a_good_run(self):
        # As in the recorded session of 1.3.0: two connections end after 5 s, the third one stays. Develop must survive it too.
        out = self.client(motion_order(), refreshes=13500, drop_at=450, drop2_at=900, boot_follows=1)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(out.log.count("Reconnecting to server..."), 2)
        connected = [e for e in out.events if e[0] == "Connected"]
        self.assertEqual(len(connected), 3)
        self.assertEqual(lab_records.reconnects(out.records["events"]), (2, 0))  # normal, as the contract counts them
        self.assertEqual(connected[0][2], 0)
        for before, after in zip(connected, connected[1:]):  # the value is the time of the drop
            self.assertTrue(before[1] < after[2] <= after[1])
        n = self.path_start(out)
        self.assertGreaterEqual(n, 900 + PATH_START - 1)
        self.assertLess(n, 900 + PATH_START + 100)
        self.assertIn("MeasureStart", [e[0] for e in out.events])
        out.frames = {f["presentation_time_us"]: f for f in out.records["frames"]}
        for i in list(range(1300, 1310)) + list(range(n, 13500, 37)):
            self.check_refresh(out, i, DISPLAY_0 + n * PERIOD, 0.05, 0.001)

    def test_start_needs_a_picture_of_the_present_connection(self):
        out = self.client(motion_order(), refreshes=2500, drop_at=300, silent_at=300, silent_until=1800)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertIn(self.path_start(out), range(1800, 1810))

    def test_path_that_does_not_start_in_90_s(self):
        limit = math.ceil(90e9 / PERIOD)
        for options in ({"silent_at": 1}, {"untracked_at": 1, "untracked_for": 99999}, {"session": 0, "boot_jump_pass": 50, "boot_jump_s": 91}):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=12000, boot_follows=1, **options)
                self.assertEqual(self.exit_reason(out), "Other")
                self.assertIn("LAB path has not started 90 s after the order", out.log)
                if out.ends:  # the clock of the fake also counts the real time, some seconds here
                    self.assertTrue(limit * 0.6 < out.ends[-1][0] <= limit, out.ends[-1][0])

    def test_real_controllers_do_not_press_the_buttons_of_the_local_shell(self):
        # Without a picture the client shows its own panel. A press on "Reset" starts the network again.
        options = {"refreshes": 300, "hands": 1, "silent_at": 1}
        out = self.client(order_text(), point_at=1, **options)
        self.assertEqual(out.log.count("Resetting connection: local shell reset"), 1, "the press works as such")
        for panel in (1, 2):
            out = self.client(motion_order(), point_at=panel, **options)
            self.assertNotIn("local shell reset", out.log)
            self.assertEqual(len(out.ends), 300)

    def test_no_picture_while_the_path_moves(self):
        at = PATH_START + 300
        out = self.client(motion_order(), refreshes=at + 3000, boot_follows=1, silent_at=at)
        self.assertEqual(self.exit_reason(out), "StreamLost")
        self.assertIn("LAB no new picture for 10 s", out.log)
        self.assertNotIn("Connection lost", out.log)
        ten_seconds = math.ceil(10e9 / PERIOD)
        self.assertTrue(at + ten_seconds * 0.7 < out.ends[-1][0] <= at + ten_seconds, out.ends[-1][0] - at)

    def test_client_notices_a_silent_stream_itself(self):
        # The client gives a connection up after 2 s without a video packet. With the path on that ends the run too.
        at = PATH_START + 300
        out = self.client(motion_order(), refreshes=at + 30000, silent_at=at)
        self.assertEqual(self.exit_reason(out), "StreamLost")
        self.assertIn("Connection lost: no video packets for 2 seconds", out.log)

    def test_end_time_without_session(self):
        for resume in (0, 1):
            out = self.client(motion_order(), session=0, resume=resume, boot_jump_pass=50)
            self.assertEqual((self.exit_reason(out), out.ends), ("EndTime", []))

    def test_silent_stream_ends_at_the_end_time(self):
        out = self.client(motion_order(), refreshes=2000, silent_at=PATH_START + 50,
                          boot_jump_at=PATH_START + 100)
        self.assertEqual(self.exit_reason(out), "EndTime")

    def test_no_path_without_a_good_order(self):
        cases = ((None, {}), (motion_order(created=-121), {}), (motion_order(end=0), {}),
                 (order_text("standard-v1", "0" * 64), {}), (order_text("standard-v2", SHA), {}), (order_text(), {}))
        for order, options in cases:
            with self.subTest(order):
                out = self.client(order, refreshes=1500, move_at=1200, **options)
                self.assertEqual(len(out.ends), 1500)  # no safety stop either
                self.assertFalse(out.order_left)
                self.assertNotIn("LAB path starts", out.log)
                for packet, end in zip(out.packets[5:], out.ends[5:]):
                    middle = [(a + b) / 2 for a, b in zip(end[FIRST_EYE:], end[FIRST_EYE + 14:])]
                    self.near(ref.pose(packet[9:]), ref.pose(middle[:3] + end[FIRST_EYE + 3:]), 1e-3, 1e-6)
                if out.records:
                    self.assertEqual({v["path_head"] for v in out.records["intervals"]}, {(0.0,) * 7})

    def test_order_that_cannot_be_deleted(self):
        folders = []

        def lock(files):
            files.chmod(0o500)
            folders.append(files)
            self.addCleanup(files.chmod, 0o700)
        out = self.client(motion_order(), lock, refreshes=1500)
        folders[0].chmod(0o700)
        self.assertTrue(out.order_left)
        self.assertIn("LAB order refused: cannot be deleted", out.log)
        self.assertNotIn("LAB path starts", out.log)

    # --- After the stop was armed: only a lasting change is a person (lab/move-guard) ----------------------------------
    LASTING = math.ceil(300e6 / PERIOD)  # 300 ms over the limit, in refreshes

    def stop_refresh(self, out, reason):
        self.assertEqual(self.exit_reason(out), reason)
        self.assertEqual(out.ends[-1][2], 0, "nothing is shown in the refresh of the stop")
        return out.ends[-1][0]

    def test_tracking_jump_of_a_headset_that_lies_still(self):
        # 19 Dec, 21:45:46: 7.7 cm within two refreshes, 0.15 degrees, all flags 15. Before, the run ended as moved.
        at = PATH_START + 300
        for options, rule in (({"jump_at": at}, "7.7 cm"), ({"jump_at": at, "jump_frames": 1, "jump_by": 60}, "6.0 cm"),
                              # three of 6 cm: 18 cm in all
                              ({"jump_at": at, "jump_by": 60, "jump_count": 3, "jump_every": 200}, "18.0 cm in all"),
                              # armed, but the path waits for a picture of the next connection
                              ({"jump_at": PATH_START + 100, "drop_at": 500}, "7.7 cm")):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 1200, **options)
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertEqual(len(out.ends), at + 1200)
                self.assertIn(rule, "\n".join(re.findall(r"LAB pose correction .*", out.log)))
                self.assertEqual(out.log.count("LAB pose correction"), options.get("jump_count", 1))
                self.assertNotIn("LAB headset moved", out.log)
                self.assertEqual(len([e for e in out.events if e[0] == "PathStart"]), 1)
                if "drop_at" not in options:  # the picture stays right
                    out.frames = {}
                    for n in range(at - 2, at + 6):
                        self.check_refresh(out, n, DISPLAY_0 + PATH_START * PERIOD, 0.05, 0.001)

    def test_too_many_tracking_jumps(self):
        # Then the tracking is not trusted, but this is no person: TrackingJump, never HeadsetMoved.
        at = PATH_START + 300
        for options, last in (({"jump_count": 4, "jump_by": 50}, at + 3 * 200 + 3),           # the fourth, 20 cm in all
                              ({"jump_count": 2, "jump_by": 110}, at + 200 + 3)):              # 22 cm in all
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 1500, jump_at=at, jump_every=200, **options)
                self.assertEqual(self.stop_refresh(out, "TrackingJump"), last)
                self.assertEqual(len(re.findall(r"LAB tracking jumps: \d+ corrections", out.log)), 1)
                self.assertNotIn("LAB headset moved", out.log)

    def test_jump_across_a_loss_of_tracking_counts_as_movement(self):
        # Without a neighbour in full tracking a step cannot be told from a person: it must last, then it stops.
        at = PATH_START + 300
        out = self.client(motion_order(), refreshes=at + 600, untracked_at=at, untracked_for=5, jump_at=at + 2)
        self.assertEqual(self.stop_refresh(out, "HeadsetMoved"), at + 5 + self.LASTING)

    def test_picked_up_stops_quickly(self):
        # 10 cm up and 30 degrees within 300 ms, then held: over the limit about 120 ms in, stopped 300 ms later.
        at = PATH_START + 300
        for options, within_ms in (({}, 450), ({"pickup_ms": 100}, 400), ({"pickup_ms": 1000}, 800),
                                   ({"pickup_deg": 0}, 500), ({"pickup_mm": 0}, 450),
                                   ({"drop_at": 500, "pickup_at": PATH_START + 100}, 450)):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 1200, **{"pickup_at": at, **options})
                start = options.get("pickup_at", at)
                stop = self.stop_refresh(out, "HeadsetMoved")
                self.assertGreaterEqual(stop - start, self.LASTING)
                self.assertLessEqual((stop - start) * PERIOD, within_ms * 1e6, stop - start)
                found = re.findall(r"LAB headset moved, change since the stop was armed: .* over the limit for (\d+) ms",
                                   out.log)
                self.assertEqual(len(found), 1)
                self.assertIn(int(found[0]), range(300, 312))

    def test_slow_lasting_drift_stops(self):
        # 100 um per refresh from PathStart + 100: 5 cm after 500 refreshes, give or take the 3 mm of the stand.
        start = PATH_START + 100
        for creep in (100, 20):
            with self.subTest(creep=creep):
                out = self.client(motion_order(), refreshes=start + 4000, creep=creep, creep_at=start)
                stop = self.stop_refresh(out, "HeadsetMoved")
                crossing = 0.05 / (creep * 1e-6)
                self.assertGreaterEqual(stop - start, crossing - 0.003 / (creep * 1e-6) + self.LASTING)
                self.assertLessEqual(stop - start, crossing + 0.003 / (creep * 1e-6) + self.LASTING + 1)
                self.assertNotIn("LAB pose correction", out.log)

    def test_recentre_rebases(self):
        # The runtime moves the stage origin by 14 cm and 20 degrees and says so beforehand. The head is located in
        # STAGE, so it seems to move by as much, from the refresh after recenter_at on.
        at = PATH_START + 300
        for options in ({}, {"recenter_pose": 0}, {"drop_at": 500, "recenter_at": PATH_START + 100}):
            with self.subTest(options):
                out = self.client(motion_order(), refreshes=at + 1200, **{"recenter_at": at, **options})
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertEqual(len(out.ends), at + 1200)
                self.assertEqual(out.log.count("LAB reference space changed"), 1)
                self.assertNotIn("LAB headset moved", out.log)
                self.assertNotIn("LAB pose correction", out.log)
        # The same change without the event is a moved headset.
        out = self.client(motion_order(), refreshes=at + 1200, recenter_at=at, recenter_event=0)
        self.assertEqual(self.stop_refresh(out, "HeadsetMoved"), at + 1 + self.LASTING)
        self.assertNotIn("LAB reference space changed", out.log)

    def test_recentre_before_the_stop_is_armed(self):
        # Carried over, it neither starts the 10 s again nor counts as a movement.
        out = self.client(motion_order(), refreshes=PATH_START + 600, recenter_at=400)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(self.path_start(out), PATH_START)
        self.assertNotIn("LAB movement 1 before", out.log)
        out = self.client(motion_order(), refreshes=PATH_START + 600, recenter_at=400, recenter_event=0)
        self.assertEqual(self.path_start(out), 400 + PATH_START)
        self.assertIn("LAB movement 1 before", out.log)

    def test_recentre_then_picked_up(self):
        # Re-based poses still see a person who lifts the headset afterwards, with and without the event's pose.
        at = PATH_START + 300
        for pose in (1, 0):
            with self.subTest(pose=pose):
                out = self.client(motion_order(), refreshes=at + 1200, recenter_at=at, recenter_pose=pose,
                                  pickup_at=at + 100)
                stop = self.stop_refresh(out, "HeadsetMoved")
                self.assertLessEqual((stop - at - 100) * PERIOD, 450e6)

    # --- Lab word allow3dof: a Quest after a sleep tracks only the orientation (view state flags 5) ------------------
    def three_dof(self, refreshes, word=True, **options):
        prepare = (lambda files: (files / "lab-perf.txt").write_text("allow3dof")) if word else None
        return self.client(motion_order(), prepare, refreshes=refreshes, three_dof_at=1, **options)

    def test_path_in_3dof(self):
        # The position the runtime gives wanders off by 15 cm; it does not count, nor does it start the 10 s again.
        out = self.three_dof(PATH_START + 1500)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(len(out.ends), PATH_START + 1500)
        self.assertEqual(self.path_start(out), PATH_START)
        self.assertIn("LAB perf options: allow3dof", out.log)
        self.assertEqual(re.findall(r"LAB tracking \w+: view_state_flags \d+", out.log),
                         ["LAB tracking 3DOF: view_state_flags 5"])
        self.assertNotIn("LAB headset moved", out.log)
        self.assertEqual({s["view_state_flags"] for s in out.records["samples"][5:]}, {5})
        # The drift of the IMU from the armed pose, every 10 s from arming: 1500 refreshes are 16.7 s.
        drift = re.findall(r"LAB 3DOF drift: yaw (-?[\d.]+) pitch (-?[\d.]+) roll (-?[\d.]+) deg, ([\d.]+) deg in all "
                           r"since the stop was armed", out.log)
        self.assertEqual(len(drift), 2)
        self.assertLess(float(drift[-1][3]), 1.0)  # the stand's 0.2 degrees of noise
        # After arming too: a position that is not tracked moves 10 cm without a turn, and nothing stops.
        out = self.three_dof(PATH_START + 900, pickup_at=PATH_START + 300, pickup_deg=0)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertNotIn("LAB headset moved", out.log)

    def test_3dof_without_the_word(self):
        # As before: no steady tracking, no path, and nothing logged about 3DOF.
        out = self.three_dof(PATH_START + 600, word=False)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertNotIn("PathStart", [e[0] for e in out.events])
        self.assertNotIn("LAB tracking 3DOF", out.log)

    def test_turned_in_3dof_stops(self):
        # 30 degrees within 300 ms, no position: the rotation alone stops the run, as quickly as with 6DOF.
        at = PATH_START + 300
        for options, within_ms in (({"pickup_mm": 0}, 450), ({"pickup_mm": 0, "pickup_deg": 6}, None),
                                   ({"pickup_mm": 0, "drop_at": 500, "pickup_at": PATH_START + 100}, 450)):
            with self.subTest(options):
                out = self.three_dof(at + 1200, **{"pickup_at": at, **options})
                start = options.get("pickup_at", at)
                if within_ms is None:  # under 10 degrees, also with the wobble of the hands: allowed
                    self.assertEqual(self.exit_reason(out), "SessionStopped")
                    continue
                stop = self.stop_refresh(out, "HeadsetMoved")
                self.assertGreaterEqual(stop - start, self.LASTING)
                self.assertLessEqual((stop - start) * PERIOD, within_ms * 1e6)
        # Before the stop is armed the 30 degrees of the first tracked pose count too.
        out = self.three_dof(PATH_START + 600, pickup_at=300, pickup_mm=0, pickup_deg=40)
        self.stop_refresh(out, "HeadsetMoved")
        self.assertRegex(out.log, r"LAB headset moved, (change since the first tracked pose|third movement before the "
                                  r"stop was armed): 0.0 cm")
        self.assertNotIn("PathStart", [e[0] for e in out.events])

    # 6DOF after arming in 3DOF (order.md, "6DOF after arming in 3DOF"). On 20 Dec a Quest 3 held the last position in
    # 3DOF to 0.1 mm for 278 s, and the first 6DOF position came within 0.4 and 1.6 cm of it: three_dof_hold=1.
    REARMED = math.ceil(10e9 / PERIOD)  # refreshes from the first 6DOF refresh to the one that arms the stop again

    def rearm_events(self, out):
        return [(name, (time - DISPLAY_0) // PERIOD, value) for name, time, value in out.events
                if name in ("RearmStart", "RearmEnd")]

    def test_lifted_in_3dof_ends_the_run_when_6dof_comes_back(self):
        # Review of 19 Dec: armed with turns only, the headset may be in someone's hands when 6DOF comes back. If a lift
        # of 30 cm with a turn under 10 degrees during 3DOF comes back as a step of the position from the armed pose (not
        # known for a Quest: the extra check), HeadsetMoved in the first 6DOF refresh, never a run that goes on. Without
        # a step, test_put_on_in_the_window_without_a_step. The same for a runtime whose 3DOF position wandered off
        # (three_dof_hold=0, 15 cm), and before PathStart (armed, waiting for a picture).
        at = PATH_START + 200
        lifts = ({"pickup_at": PATH_START + 100, "pickup_mm": 300, "pickup_deg": 6},
                 {"pickup_at": PATH_START + 100, "pickup_mm": 300, "pickup_deg": 9, "pickup_ms": 1000},
                 {"pickup_at": PATH_START + 100, "pickup_mm": 60, "pickup_deg": 0})
        for options in [dict(o, three_dof_hold=h) for o in lifts for h in (0, 1)] + [{}, {"drop_at": 500}]:
            with self.subTest(options):
                out = self.three_dof(at + 900, three_dof_for=at - 1, **options)
                self.assertEqual(self.stop_refresh(out, "HeadsetMoved"), at)
                found = re.findall(r"LAB tracking changed 3DOF->6DOF after arming: view_state_flags 15, ([\d.]+) cm and "
                                   r"[\d.]+ degrees from the armed pose, the run ends", out.log)
                self.assertEqual(len(found), 1)
                self.assertGreater(float(found[0]), 5.0)
                self.assertIn("LAB headset moved, position when 6DOF came back after arming in 3DOF", out.log)
                self.assertEqual(self.rearm_events(out), [])

    def test_3dof_then_6dof_after_arming_arms_again(self):
        # The headset lay still: the run goes on. The turn from the armed pose stays a stop; the position is armed again
        # after 10 s of steady 6DOF, and the window between is in the records. Also before PathStart, and with a lift of
        # 4 cm in 3DOF (under the 5 cm of a movement), held still.
        at = PATH_START + 200
        for options in ({}, {"drop_at": 500}, {"pickup_at": PATH_START + 100, "pickup_mm": 40, "pickup_deg": 0}):
            with self.subTest(options):
                out = self.three_dof(at + 1500, three_dof_for=at - 1, three_dof_hold=1, **options)
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertEqual(len(out.ends), at + 1500)
                self.assertNotIn("LAB headset moved", out.log)
                (_, start, distance), (_, end, movements) = self.rearm_events(out)
                self.assertEqual((start, end, movements), (at, at + self.REARMED, 0))
                self.assertLess(distance, 50000)
                self.assertRegex(out.log, r"LAB tracking changed 3DOF->6DOF after arming: view_state_flags 15, [\d.]+ cm "
                                          r"and [\d.]+ degrees from the armed pose, the movement stop is armed again "
                                          r"after 10 s of steady 6DOF")
                self.assertIn("LAB movement stop armed again after 10 s of steady 6DOF, 10.0 s after 6DOF came back: "
                              "0 movements", out.log)
                if "drop_at" in options:  # armed, waiting for a picture: PathStart after the 10 s of steady 6DOF
                    self.assertGreaterEqual(self.path_start(out), at + self.REARMED)
                else:
                    self.assertLess(self.path_start(out), at)
        # 20 Dec, 17:27: soon after 6DOF came back its position slid by 7.5 cm with under 1 degree. In the window it is
        # a movement that starts the 10 s again, not a stop.
        out = self.three_dof(at + 2000, three_dof_for=at - 1, three_dof_hold=1, settle_at=at + 300)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertNotIn("LAB headset moved", out.log)
        self.assertRegex(out.log, r"LAB movement 1 while the stop is armed again: 5\.\d cm")
        (_, start, _), (_, end, movements) = self.rearm_events(out)
        self.assertEqual((start, movements), (at, 1))
        self.assertGreater(end, at + 300 + self.REARMED)
        self.assertLess(end, at + 300 + 180 + self.REARMED)

    def test_moved_after_arming_again_stops(self):
        # Once armed again, the position counts as in any 6DOF run: a lift, a lift without a turn, a lasting step of
        # 6 cm with a turn of 3 degrees.
        at = PATH_START + 200
        after = at + self.REARMED + 100
        for options, within_ms in (({"pickup_at": after}, 450), ({"pickup_at": after, "pickup_deg": 0}, 500),
                                   ({"move_at": after, "turn_at": after, "turn_by": 3}, 350)):
            with self.subTest(options):
                out = self.three_dof(after + 600, three_dof_for=at - 1, three_dof_hold=1, **options)
                stop = self.stop_refresh(out, "HeadsetMoved")
                self.assertGreaterEqual(stop - after, self.LASTING)
                self.assertLessEqual((stop - after) * PERIOD, within_ms * 1e6)
                self.assertIn("LAB headset moved, change since the stop was armed", out.log)
                self.assertEqual([name for name, _, _ in self.rearm_events(out)], ["RearmStart", "RearmEnd"])

    def test_put_on_in_the_window_without_a_step(self):
        # The tracker goes on from the held pose (three_dof_hold=2): a lift of 30 cm in 3DOF shows no step, and the
        # window begins. Someone who then puts the headset on (50 cm, 70 degrees within 2 s), or lifts it 30 cm without
        # a turn, is stopped by the rules of the window alone, within 2 s: the turn from the armed pose, the third
        # movement (a fast lift is one movement every 5 cm), 20 cm from the first 6DOF pose.
        at = PATH_START + 200
        lift = {"pickup_at": PATH_START + 100, "pickup_mm": 300, "pickup_deg": 6}
        for options in ({"lift_at": at + 300}, {"lift_at": at + 300, **lift},
                        {"pickup_at": at + 300, "pickup_mm": 300, "pickup_deg": 0}):
            with self.subTest(options):
                out = self.three_dof(at + 1500, three_dof_for=at - 1, three_dof_hold=2, **options)
                stop = self.stop_refresh(out, "HeadsetMoved")
                self.assertLessEqual((stop - at - 300) * PERIOD, 2e9, stop - at - 300)
                self.assertEqual(self.rearm_events(out)[0][:2], ("RearmStart", at))
                self.assertEqual(len(self.rearm_events(out)), 1)
                self.assertRegex(out.log, r"view_state_flags 15, [0-4]\.\d cm and [\d.]+ degrees from the armed pose, "
                                          r"the movement stop is armed again")

    def test_recentre_while_arming_again(self):
        # The runtime moves the origin by 21 cm and 20 degrees in the window: carried over, or taken again without the
        # event's pose. It is no movement and nothing far from the first 6DOF pose; the 10 s start again.
        at = PATH_START + 200
        for pose in (1, 0):
            with self.subTest(pose=pose):
                out = self.three_dof(at + 1800, three_dof_for=at - 1, three_dof_hold=1, recenter_at=at + 300,
                                     recenter_mm=150, recenter_pose=pose)
                self.assertEqual(self.exit_reason(out), "SessionStopped")
                self.assertNotIn("while the stop is armed again", out.log)
                self.assertNotIn("LAB headset moved", out.log)
                (_, start, _), (_, end, movements) = self.rearm_events(out)
                self.assertEqual((start, movements), (at, 0))
                self.assertIn(end, range(at + 300 + self.REARMED, at + 303 + self.REARMED))

    def test_stops_while_arming_again(self):
        # In the window: a turn of 12 degrees from the armed pose (lasting 300 ms), the third movement, 25 cm from the
        # first 6DOF pose, 0.5 s without the position after PathStart, and 45 s without 10 s of steady 6DOF.
        at = PATH_START + 200
        limit = math.ceil(45e9 / PERIOD)
        for options, reason, stop, text in (
                ({"turn_at": at + 300}, "HeadsetMoved", at + 300 + self.LASTING, "change since the stop was armed"),
                ({"move_at": at + 100, "move2_at": at + 200, "move3_at": at + 300}, "HeadsetMoved", at + 300,
                 "third movement while the stop is armed again"),
                ({"move_at": at + 100, "move_by": 250}, "HeadsetMoved", at + 100,
                 "change since the first 6DOF pose after arming in 3DOF"),
                ({"untracked_at": at + 100, "untracked_for": 100}, "TrackingLost", at + 146, None),
                ({"flap_at": at + 50, "flap_for": limit + 100}, "TrackingLost", at + limit,
                 "LAB movement stop not armed again within 45 s of 6DOF after arming in 3DOF")):
            with self.subTest(options):
                out = self.three_dof(stop + 300, three_dof_for=at - 1, three_dof_hold=1, **options)
                self.assertEqual(self.stop_refresh(out, reason), stop)
                if text:
                    self.assertIn(text, out.log)
                self.assertEqual(self.rearm_events(out), [("RearmStart", at, self.rearm_events(out)[0][2])])

    def test_3dof_then_6dof_before_arming(self):
        # 6DOF before the stop is armed: the 10 s of steady tracking start again there, with the position, and from
        # then on it is a 6DOF run: a lift without a turn stops it, a loss of the position (flags 7) is lost tracking.
        back = 400
        out = self.three_dof(PATH_START + 1500, three_dof_for=back - 1)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertEqual(self.path_start(out), back + PATH_START - 1)
        self.assertIn("LAB tracking changed 3DOF->6DOF before arming: view_state_flags 15, the 10 s start again", out.log)
        self.assertEqual(re.findall(r"LAB tracking \w+: view_state_flags \d+, changes \d+", out.log),
                         ["LAB tracking 3DOF: view_state_flags 5, changes 1",
                          "LAB tracking 6DOF: view_state_flags 15, changes 1"])
        at = back + PATH_START + 200
        out = self.three_dof(at + 900, three_dof_for=back - 1, pickup_at=at, pickup_deg=0)
        stop = self.stop_refresh(out, "HeadsetMoved")
        self.assertLessEqual((stop - at) * PERIOD, 500e6)
        out = self.three_dof(at + 900, three_dof_for=back - 1, untracked_at=at, untracked_for=100)
        self.assertEqual(self.stop_refresh(out, "TrackingLost"), at + 46)

    def test_6dof_run_with_the_word_is_as_before(self):
        # A run that had its position from the start: flags 7 are lost tracking after 0.5 s, as without the word.
        at = PATH_START + 300
        prepare = lambda files: (files / "lab-perf.txt").write_text("allow3dof")
        out = self.client(motion_order(), prepare, refreshes=at + 600, untracked_at=at, untracked_for=100)
        self.assertEqual(self.stop_refresh(out, "TrackingLost"), at + 46)
        out = self.client(motion_order(), prepare, refreshes=at + 600, untracked_at=at, untracked_for=40)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        self.assertNotIn("LAB tracking changed", out.log)
        self.assertNotIn("LAB 3DOF drift", out.log)
        self.assertEqual([e for e in out.events if e[0] in ("RearmStart", "RearmEnd")], [])
        # A slide of 7.5 cm without a turn in steady 6DOF is still a moved headset, as on 20 Dec at 17:27.
        out = self.client(motion_order(), prepare, refreshes=at + 600, settle_at=at)
        self.assertLessEqual(self.stop_refresh(out, "HeadsetMoved"), at + 180 + self.LASTING)
        self.assertNotIn("armed again", out.log)
        # Flags that change every refresh: at most one line a second, with the number of changes.
        out = self.client(motion_order(), prepare, refreshes=at + 600, flap_at=at, flap_for=300)
        self.assertEqual(self.exit_reason(out), "SessionStopped")
        lines = re.findall(r"LAB tracking (\d)DOF: view_state_flags (\d+), changes (\d+)", out.log)
        self.assertLessEqual(len(lines), 2 + 300 * PERIOD / 1e9)
        # Those of the last second may stay uncounted when the flags end as they were in the last line.
        self.assertGreaterEqual(sum(int(c) for _, _, c in lines), 300 - 1e9 / PERIOD - 1)
        self.assertIn(("3", "7"), [(m, f) for m, f, _ in lines])

    def test_orientation_lost_in_3dof(self):
        # Without a tracked orientation (flags 1) for 0.5 s after PathStart: TrackingLost; shorter is allowed.
        at = PATH_START + 300
        out = self.three_dof(at + 600, orientation_lost_at=at, orientation_lost_for=100)
        self.assertEqual(self.stop_refresh(out, "TrackingLost"), at + 46)
        out = self.three_dof(at + 600, orientation_lost_at=at, orientation_lost_for=40)
        self.assertEqual(self.exit_reason(out), "SessionStopped")


class Reference(unittest.TestCase):
    """The separate code itself, against the fixed numbers of the contracts."""

    def test_fixed_numbers(self):
        lines = (ref.Path(__file__).parent / "contract/correction.reference.csv").read_text().splitlines()[1:]
        right = wrong = 0
        for line in lines:
            _, variant, *numbers = line.split(",")
            values = [float(v) for v in numbers]
            r, h, p, s = (ref.pose(values[i:i + 7]) for i in (0, 7, 14, 21))
            turned, moved = ref.difference(ref.submitted(r, h, p), s)
            same = max(map(abs, turned)) < 1e-9 and max(map(abs, moved)) < 1e-9
            self.assertEqual(same, variant == "right", line)
            right, wrong = right + same, wrong + (not same)
        self.assertTrue(right > 3 and wrong > 10)


if __name__ == "__main__":
    unittest.main()
