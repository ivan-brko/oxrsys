# SPDX-License-Identifier: MPL-2.0
"""Lab option "surface" (LabSurface.h): the decoder writes into a surface swapchain (XR_KHR_android_surface_swapchain,
XR_FB_android_surface_swapchain_create), each picture at a time a little before the display time it was drawn for, and
the compositor takes it; the app draws nothing while there is video. The fake headset models the surface's queue as
BufferQueue does with presentation times and composes each refresh 4 ms before its display time. It says which picture
each refresh showed, and whether the pose submitted for that refresh was that picture's render pose; the client's own
count of it, made by its model of the queue, must agree. FAKE_HEADSET: a build with records."""
import re
import unittest

from client import ClientTest, order_text

# The fake's display times follow its clock (xr_lead_us) in real time. The client wakes 14 ms before each display time.
REAL = dict(refreshes=600, xr_lead_us=14000, real_time=1, worn=1)
# The Mac draws for 8 ms after the display time of the sample: each picture is due at the refresh after its release.
ON_TIME = dict(REAL, id_ahead_us=8000)


def numbers(line):
    return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line)}


def fake_surface(out):
    line = re.search(r"^FAKE surface: made=(.*)$", out.log, re.M)
    return numbers("made=" + line[1]) if line else None


def client_totals(out):
    line = re.search(r"LAB surface totals: (.*)$", out.log, re.M)
    return {k.removeprefix("surface_"): v for k, v in numbers(line[1]).items()}


def gpu(out):
    return numbers(re.search(r"^FAKE gpu: (.*)$", out.log, re.M)[1])


class Surface(ClientTest):
    def run_with(self, text="surface", order=True, **options):
        prepare = (lambda files: (files / "lab-perf.txt").write_text(text)) if text is not None else None
        return self.client(order_text() if order else None, prepare, **options)

    def assertClean(self, out, connects=1):
        """Nothing the surface forbids: no second producer, no window or surface used after it went, no release that has
        to wait for a free buffer, no picture without its time, no call on the surface swapchain but its destruction."""
        s = fake_surface(out)
        self.assertNotIn("FAKE ERROR", out.log)
        self.assertEqual(s["made"], 1)
        self.assertEqual(s["connects"], connects)
        for name in ("window_refs", "producer", "blocked", "untimed", "after_free", "second_producer", "wrong_calls",
                     "wrong_size"):
            self.assertEqual(s[name], 0, name)
        self.assertEqual(s["jni_attaches"], s["jni_detaches"])
        self.assertIn("FAKE surface swapchain destroyed", out.log)
        return s

    def assertAgrees(self, out, slack=0):
        """The client's model of the compositor counts what the fake compositor did."""
        s, c = fake_surface(out), client_totals(out)
        self.assertEqual(c["released"], s["released"])
        self.assertEqual(c["dropped"], s["not_rendered"])
        for name in ("match", "mismatch", "none"):
            self.assertLessEqual(abs(c[name] - s[name]), slack, (name, c, s))
        return s, c

    def test_off_without_the_word(self):
        out = self.run_with("p3", **ON_TIME)
        self.assertNotIn("LAB surface", out.log)
        self.assertNotIn("FAKE surface", out.log)
        self.assertGreater(gpu(out)["pictures"], 500)  # drawn by the app, as before

    def test_refused_without_the_extensions(self):
        for ext, missing in ((0, "XR_KHR_android_surface_swapchain"), (2, "XR_FB_android_surface_swapchain_create")):
            with self.subTest(ext=ext):
                out = self.run_with(surface_ext=ext, **ON_TIME)
                self.assertIn(f"LAB surface refused: the runtime lacks {missing}; the normal path draws", out.log)
                self.assertNotIn("FAKE surface extensions enabled", out.log)
                self.assertNotIn("FAKE surface swapchain", out.log)
                self.assertNotIn("FAKE ERROR", out.log)
                self.assertGreater(gpu(out)["pictures"], 500)

    def test_pictures_go_into_the_surface_and_are_shown_on_time(self):
        out = self.run_with(**ON_TIME)
        self.assertIn("LAB perf options: surface", out.log)
        # The surface is declared at the size of the decoder's pictures, which the server announced; each eye's rectangle
        # is half of it (the fake checks every layer).
        self.assertIn("LAB surface swapchain: 3360x1760, synchronous, timestamps", out.log)
        self.assertIn("FAKE surface: codec 1 connects, 3360x1760", out.log)
        s = self.assertClean(out)
        s, c = self.assertAgrees(out)
        # Nothing from an image reader, nothing drawn but the shell before the first picture.
        self.assertEqual(gpu(out)["pictures"], 0)
        self.assertLess(gpu(out)["draws"], 20)
        self.assertGreater(s["released"], 580)
        self.assertGreater(s["projection_layers"], 580)
        self.assertEqual(s["quad_layers"], 0)
        # Each picture waits in the queue for its refresh (it is due 4 ms before the display time it was drawn for) and
        # is shown there, with its own pose.
        self.assertGreater(s["most_ahead_us"], 10000)
        self.assertGreater(s["latched"], 580)
        self.assertGreater(s["match"], 580)
        self.assertEqual(s["mismatch"], 0)
        self.assertEqual(c["ahead"], 0)
        # What the consumer really took, from MediaCodec's frame-rendered callback: every one the model had shown.
        self.assertIn("LAB surface: frame-rendered callback set (0, found by default, API level 34)", out.log)
        # The Mac hears of the pictures as on the normal path: a latency report a second (its "client latency" lines,
        # which the bench counts), compositor and total to the model's latch, and the log says so.
        reports = numbers(re.search(r"^FAKE latency reports: (.*)$", out.log, re.M)[1])
        self.assertIn("LAB surface: latency reports to the Mac: compositor and total to the model's latch", out.log)
        self.assertGreaterEqual(reports["with_total"], 5)

        self.assertGreater(c["rendered"], 560)
        self.assertLessEqual(abs(c["rendered"] - s["rendered"]), 2)
        self.assertEqual(c["rendered_model_shown"], c["rendered"])

        # Records: every refresh with a picture names it; acquire_ns once, when it went into the surface.
        intervals = out.records["intervals"]
        shown = [i for i in intervals if i["presentation_time_us"]]
        self.assertGreater(len(shown), 580)
        firsts = [i for i in shown if i["acquire_ns"]]
        self.assertEqual(len(firsts), len({i["presentation_time_us"] for i in shown}))
        for i in firsts:
            self.assertLess(i["acquire_ns"], i["end_ns"])
        # FrameTiming, one per new picture, from the decoder's output to the wake-up of the refresh that carries it.
        self.assertGreater(len(out.timing), 560)
        times = [t[3] for t in out.timing]
        self.assertEqual(times, sorted(times))
        self.assertTrue({t // 1000 for t in times} <= {i["presentation_time_us"] for i in shown})
        # Given in the refresh before the one that carries it: before its wake-up, by about a refresh.
        before = sorted(t[4] for t in out.timing)
        self.assertTrue(0 < before[len(before) // 2] < 2 * 11_111_111, before[len(before) // 2])
        self.assertTrue(all(-100_000_000 < b < 100_000_000 for b in before))

    def test_a_picture_that_comes_late_is_shown_by_the_next_composition(self):
        """As with the real Mac: drawn for the sample's display time, it comes later. The client submits the pose of a
        picture whose render pose came but that the decoder has not given yet, when it expects it in time."""
        # 17 ms: the picture comes about 6 ms after the next refresh's wake-up and 4 ms before its composition, a margin
        # on both sides for a busy Mac (with 15 ms a third of the pictures were out by the wake-up there).
        out = self.run_with(late_output_us=17000, **REAL)
        s = self.assertClean(out)
        s, c = self.assertAgrees(out)
        self.assertEqual(s["most_ahead_us"], 0)  # due at once
        self.assertGreater(c["ahead"], 560)
        self.assertGreater(s["match"], 560)
        self.assertEqual(s["mismatch"], 0)
        shown = {i["presentation_time_us"] for i in out.records["intervals"] if i["presentation_time_us"]}
        self.assertGreater(len(shown), 560)
        # Records: acquire_ns is when the picture went into the surface, so 0 for one submitted before that: only the
        # refreshes that did not expect their picture ahead of it can have one.
        intervals = out.records["intervals"]
        self.assertLessEqual(len([i for i in intervals if i["acquire_ns"]]), len(intervals) - c["ahead"])
        self.assertGreater(len(out.timing), 560)
        self.assertTrue(any(t[4] < 0 for t in out.timing))  # given after the wake-up of the refresh that carries it

    def test_a_picture_that_comes_just_before_the_composition_is_expected_there(self):
        """19 ms: the picture comes about 8 ms after the next refresh's wake-up, a little before the fake compositor
        takes its picture 4 ms before the display time. Only a client whose model has that lead expects it there (with
        a 7 ms lead 200 to 300 of 600 refreshes were mismatches)."""
        out = self.run_with(late_output_us=19000, **REAL)
        self.assertClean(out)
        s, c = self.assertAgrees(out)
        self.assertGreater(c["ahead"], 540)
        self.assertGreater(s["match"], 540)
        # With the right lead the picture comes only some 2 ms before the latch, so a refresh of a busy Mac may miss
        # it: 0 in most runs, 3 in one of six, 23 once during lab/test.sh, always somewhere in the middle of the run.
        # The start, where a regression showed before, is held to none by the 17 ms test.
        self.assertLessEqual(s["mismatch"], 30)
        # Pictures submitted ahead of their release have their latency too, once they are out.
        reports = numbers(re.search(r"^FAKE latency reports: (.*)$", out.log, re.M)[1])
        self.assertGreaterEqual(reports["with_total"], 5)

    def test_the_latch_lead_is_a_lab_option(self):
        """lead=<ms>: the model's latch that long before the display time. Against a compositor that latches 10 ms before
        it, a picture 19 ms late comes after that latch, before the one 4 ms before it: lead=10 expects it a refresh
        later, as the compositor shows it; with 4 ms nearly every refresh is a mismatch (596 of 597 in a run)."""
        out = self.run_with("surface lead=10", late_output_us=19000, latch_lead_us=10000, **REAL)
        self.assertIn("LAB perf options: surface lead=10", out.log)
        self.assertIn("latch lead 10000 us", out.log)
        self.assertIn("compositor and total to the model's latch (display time - 10000 us)", out.log)
        self.assertClean(out)
        s, c = self.assertAgrees(out)
        self.assertGreater(s["match"], 540)
        self.assertLessEqual(s["mismatch"], 30)
        out = self.run_with("surface", late_output_us=19000, latch_lead_us=10000, **REAL)
        self.assertIn("latch lead 4000 us", out.log)
        self.assertGreater(fake_surface(out)["mismatch"], 300)

    def test_a_picture_too_late_for_its_refresh_is_counted_as_a_mismatch(self):
        """The Mac's sample is for the display time of the refresh the client is about to submit: the picture comes
        after that submission and is shown there all the same, with the previous picture's pose."""
        out = self.run_with(**REAL)
        self.assertClean(out)
        s, c = self.assertAgrees(out)
        self.assertGreater(s["mismatch"], 560)
        # At the stream start the first two pictures may wait in the surface together (seen in about half the runs),
        # and the second is then shown at its own refresh.
        self.assertLessEqual(s["match"], 1)
        self.assertLessEqual(s["not_rendered"], 1)

    def test_pictures_far_ahead_are_dropped_and_the_decoder_never_waits(self):
        out = self.run_with(id_ahead_us=60000, **REAL)
        s = self.assertClean(out)
        self.assertAgrees(out)
        self.assertGreater(s["not_rendered"], 100)
        self.assertGreater(s["most_ahead_us"], 50000)
        self.assertGreater(s["latched"], 100)
        # A queued picture that is not due yet is not taken: the pose submitted is still the shown picture's.
        self.assertGreater(s["match"], 560)
        self.assertEqual(s["mismatch"], 0)

    def test_a_rebuilt_decoder_writes_into_the_same_surface(self):
        for name, fault in (("error", dict(codec_error_at=200)), ("codec", dict(h264_from=300))):
            with self.subTest(name):
                out = self.run_with(**ON_TIME, **fault)
                self.assertClean(out, connects=2)
                self.assertAgrees(out, slack=2)
                # The old codec lets the surface go before the new one connects: one producer at a time.
                log = out.log
                self.assertLess(log.index("FAKE surface: codec 1 lets the surface go"),
                                log.index("FAKE surface: codec 2 connects"))
                self.assertGreater(fake_surface(out)["released"], 400)
                self.assertNotIn("did not start beside the old one", log)

    def test_a_lost_connection_and_a_stopped_session_leave_nothing_behind(self):
        out = self.run_with(drop_at=300, **ON_TIME)
        self.assertClean(out, connects=2)
        self.assertGreater(fake_surface(out)["released"], 500)
        out = self.run_with(stop_at=300, **ON_TIME)
        s = self.assertClean(out)
        log = out.log
        self.assertLess(log.index("FAKE surface: codec 1 lets the surface go"), log.index("FAKE surface swapchain destroyed"))
        self.assertIn("LAB surface totals:", log)

    def test_a_quad_per_eye_when_the_runtime_refuses_the_projection_layer(self):
        out = self.run_with(surface_projection=0, **ON_TIME)
        s = self.assertClean(out)
        self.assertAgrees(out)
        self.assertIn("LAB surface: xrEndFrame refused the projection layer of the surface", out.log)
        self.assertEqual(s["refused"], 1)
        self.assertEqual(s["projection_layers"], 0)
        self.assertGreater(s["quad_layers"], 580)
        self.assertGreater(s["match"], 580)

    def test_a_new_size_takes_a_new_surface_of_that_size(self):
        out = self.run_with(resize_at=200, **ON_TIME)
        log = out.log
        s = fake_surface(out)
        self.assertNotIn("FAKE ERROR", log)  # each eye's rectangle is half of the pictures, before and after
        for name in ("window_refs", "producer", "blocked", "after_free", "second_producer", "wrong_calls", "wrong_size"):
            self.assertEqual(s[name], 0, name)
        self.assertIn("FAKE the Mac resizes its stream to 2880x1504", log)
        # The codec of the old size lets its surface go before the new surface is made; the new codec connects to it.
        old_gone = log.index("FAKE surface: codec 1 lets the surface go")
        made = log.index("LAB surface swapchain: 2880x1504, synchronous, timestamps")
        self.assertLess(old_gone, made)
        self.assertLess(made, log.index("FAKE surface: codec 2 connects, 2880x1504"))
        self.assertEqual(s["made"], 2)
        self.assertEqual(s["connects"], 2)
        self.assertEqual(s["jni_attaches"], s["jni_detaches"])
        self.assertGreater(s["match"], 500)

    def test_the_normal_path_again_when_the_runtime_refuses_the_quads_too(self):
        # The new decoder starts at a keyframe, which the Mac sends when asked.
        out = self.run_with(surface_projection=0, surface_quads=0, answer_keyframes=1, **ON_TIME)
        log = out.log
        self.assertIn("LAB surface: xrEndFrame refused the quads of the surface too", log)
        s = fake_surface(out)
        self.assertNotIn("FAKE ERROR", log)
        for name in ("window_refs", "producer", "blocked", "after_free", "second_producer", "wrong_calls", "wrong_size"):
            self.assertEqual(s[name], 0, name)
        # The surface goes once its codec is gone, and a codec with an image reader takes over: the app draws.
        self.assertLess(log.index("FAKE surface: codec 1 lets the surface go"), log.index("FAKE surface swapchain destroyed"))
        self.assertEqual(s["connects"], 1)
        self.assertGreater(gpu(out)["pictures"], 400)
        self.assertEqual(s["projection_layers"] + s["quad_layers"], 0)

    def test_another_failure_of_xrendframe_changes_nothing(self):
        out = self.run_with(end_error_at=100, **ON_TIME)
        s = self.assertClean(out)
        self.assertIn("LAB surface: xrEndFrame failed (-2), not a refusal of the layer", out.log)
        self.assertGreater(s["projection_layers"], 580)
        self.assertEqual(s["quad_layers"], 0)

    def test_runtime_metrics_with_the_stats(self):
        out = self.run_with("surface metrics", meta_metrics=1, **dict(ON_TIME, refreshes=1000))
        self.assertIn("LAB metrics: result 0, 2 counters: app/motion_to_photon_latency compositor/dropped_frame_count",
                      out.log)
        # Stats every 10 s of display time, with the surface's counts and the runtime's.
        stats = re.findall(r"LAB perf stats: (.*)$", out.log, re.M)
        self.assertTrue(stats)
        self.assertIn(" surface_released=", stats[0])
        # The decoder's line again with every stats line: logcat may have dropped the first by the end of a run.
        self.assertEqual(out.log.count("LAB surface: the decoder writes into the surface swapchain, max 3360x2200 (again); "
                                       "frame-rendered callback set (0, found by default, API level 34)"), len(stats))
        self.assertTrue(stats[0].endswith("meta:app/motion_to_photon_latency=1.500 meta:compositor/dropped_frame_count=3"))
        out = self.run_with("metrics", **dict(ON_TIME, refreshes=1000))
        self.assertIn("LAB metrics not started: no XR_META_performance_metrics", out.log)
        self.assertNotIn("FAKE metrics", out.log)
        self.assertNotIn("meta:", out.log)
        self.assertNotIn("(again)", out.log)  # the normal path


if __name__ == "__main__":
    unittest.main(verbosity=2)
