# SPDX-License-Identifier: MPL-2.0
"""Lab options that cut the client's own work per refresh (LabPerf.h), switched by lab-perf.txt in the app's files
folder, read only when an order is accepted. Without the file, or without an order, nothing changes. P1: performance levels (XR_EXT_performance_settings). P2: a GPU fence instead
of glFinish before the previous picture goes back to the decoder ("fence"), and one EGLImage per decoder buffer
("cache"). P3: the frame loop's thread for the runtime (XR_KHR_android_thread_settings). The fake headset counts every
picture that goes back to the decoder while the GPU may still read it. FAKE_HEADSET: a build with records."""
import re
import unittest

from client import ClientTest, order_text


def gpu(out):
    line = re.search(r"^FAKE gpu: (.*)$", out.log, re.M)
    return {k: int(v) for k, v in re.findall(r"(\w+)=(-?\d+)", line[1])}


def options(text):
    return lambda files: (files / "lab-perf.txt").write_text(text)


class Perf(ClientTest):
    def run_with(self, text, refreshes=600, order=True, **more):
        return self.client(order_text() if order else None, options(text) if text is not None else None,
                           refreshes=refreshes, **more)

    def assertSafe(self, out):
        g = gpu(out)
        self.assertGreater(g["pictures"], 500)
        self.assertEqual(g["unsafe_releases"], 0)
        self.assertEqual(g["wrong_binding"], 0)
        self.assertEqual(g["destroyed_bound"], 0)
        self.assertEqual(g["buffer_refs_left"], 0)
        self.assertEqual(g["images_made"], g["images_destroyed"])
        self.assertEqual(g["fence_fds_left"], 0)
        self.assertNotIn("FAKE ERROR", out.log)
        return g

    def assertAsBefore(self, out, watching=True):
        """What the client did before these options: glFinish before each picture goes back, an image per picture.
        Every lab run enables XR_EXT_performance_settings for its notices (LabClocks.h), and sets no level with it;
        watching=False: not enabled (nowatch, or no lab run)."""
        g = self.assertSafe(out)
        self.assertIn(f"FAKE performance settings {'enabled' if watching else 'not enabled'}, thread settings not enabled",
                      out.log)
        self.assertNotIn("FAKE performance level", out.log)
        self.assertNotIn("FAKE thread type", out.log)
        self.assertEqual(g["fences_made"], 0)
        self.assertEqual(g["glFinish"], g["pictures"] - g["shutdown_releases"])
        self.assertEqual(g["images_made"], g["pictures"])

    def test_without_the_file_nothing_changes(self):
        out = self.run_with(None)
        self.assertIn("LAB perf options: none (no lab-perf.txt)", out.log)
        self.assertAsBefore(out)

    def test_without_an_order_the_file_is_not_read(self):
        out = self.run_with("p1 p2 p3", order=False)
        self.assertNotIn("LAB", out.log)
        self.assertAsBefore(out, watching=False)

    def test_nowatch_enables_the_extensions_as_before(self):
        out = self.run_with("nowatch", perf_notice_at=100)
        self.assertIn("LAB perf options: nowatch", out.log)
        self.assertNotIn("LAB perf: runtime", out.log)
        self.assertNotIn("LAB perf notice", out.log)
        self.assertAsBefore(out, watching=False)
        self.assertRegex(out.log, r"LAB clocks v1 steady_ms=\d+ ext=off cpu_level=unset gpu_level=unset notices=0 ")
        # A level still enables it.
        out = self.run_with("nowatch gpu=low", refreshes=300)
        self.assertIn("FAKE performance settings enabled", out.log)
        self.assertEqual(re.findall(r"^FAKE performance level (cpu|gpu) (\d+)$", out.log, re.M), [("gpu", "25")])

    def test_an_unknown_word_refuses_the_whole_file(self):
        out = self.run_with("p2 p1 turbo")
        self.assertIn("LAB perf options refused: unknown word 'turbo'; none used", out.log)
        self.assertAsBefore(out)

    def test_levels(self):
        for text, cpu, gpu_level in (("p1", 50, 50), ("p1boost", 75, 75), ("cpu=boost,gpu=low", 75, 25),
                                     ("gpu=high", None, 50)):
            with self.subTest(text):
                out = self.run_with(text, refreshes=300)
                self.assertIn("FAKE performance settings enabled, thread settings not enabled", out.log)
                levels = re.findall(r"^FAKE performance level (cpu|gpu) (\d+)$", out.log, re.M)
                wanted = ([("cpu", str(cpu))] if cpu else []) + [("gpu", str(gpu_level))]
                self.assertEqual(levels, wanted)
                for domain, level in wanted:
                    name = {"25": "low", "50": "high", "75": "boost"}[level]
                    self.assertIn(f"LAB perf level {domain}={name}: result 0", out.log)
                # Set once the session runs, before the first refresh is drawn.
                self.assertLess(out.log.index("FAKE performance level"), out.log.index("FAKE the frame loop is thread"))

    def test_levels_without_the_extension(self):
        out = self.run_with("p1", perf_ext=0)
        self.assertIn("LAB perf: runtime does not have XR_EXT_performance_settings", out.log)
        self.assertIn("LAB perf level cpu=high not set: no XR_EXT_performance_settings", out.log)
        self.assertIn("FAKE performance settings not enabled", out.log)
        self.assertSafe(out)

    def test_notices_of_the_runtime_are_logged(self):
        out = self.run_with("watch", perf_notice_at=100)
        self.assertIn("LAB perf notice: gpu thermal normal -> warning", out.log)
        self.assertIn("LAB perf notice: cpu rendering warning -> impaired", out.log)
        self.assertNotIn("FAKE performance level", out.log)
        # Without a word too: every lab run watches.
        out = self.run_with(None, perf_notice_at=100)
        self.assertIn("LAB perf: runtime has XR_EXT_performance_settings", out.log)
        self.assertIn("LAB perf notice: gpu thermal normal -> warning", out.log)
        self.assertIn("LAB perf notice: cpu rendering warning -> impaired", out.log)
        self.assertNotIn("FAKE performance level", out.log)
        out = self.run_with(None, perf_notice_at=100, order=False)
        self.assertNotIn("LAB perf notice", out.log)

    def test_clock_lines(self):
        """LabClocks.h: a line a second of real time, from the start of the lab run to its end, with the levels asked
        for, the notices, and the clocks (none readable on this Mac: "-")."""
        out = self.run_with("cpu=boost gpu=save", refreshes=450, real_time=1, perf_notice_at=100)
        self.assertRegex(out.log, r"LAB clocks sources: none unreadable: /sys/class/kgsl/kgsl-3d0/gpuclk:ENOENT ")
        lines = re.findall(r"^.*LAB clocks v1 (.*)$", out.log, re.M)
        self.assertGreaterEqual(len(lines), 5)  # 5 s, and the line at the end
        fields = [dict(word.split("=", 1) for word in line.split()) for line in lines]
        for f in fields:
            self.assertEqual(list(f)[:9], ["steady_ms", "ext", "cpu_level", "gpu_level", "notices", "cpu_notice",
                                           "gpu_notice", "gpu_hz", "gpu_busy_pct"])
            self.assertEqual((f["ext"], f["gpu_hz"], f["gpu_busy_pct"]), ("on", "-", "-"))
        times = [int(f["steady_ms"]) for f in fields]
        for before, after in zip(times[:-2], times[1:-1]):
            self.assertTrue(900 <= after - before <= 1300, times)
        self.assertLessEqual(times[-1] - times[-2], 1300)
        last = fields[-1]
        self.assertEqual((last["cpu_level"], last["gpu_level"], last["notices"], last["cpu_notice"], last["gpu_notice"]),
                         ("boost", "save", "2", "-/i/-", "-/-/w"))
        self.assertEqual((fields[0]["notices"], fields[0]["cpu_notice"]), ("0", "-/-/-"))
        # The last line comes when the run ends: after it is asked to end, before the process goes.
        self.assertLess(out.log.index("LAB run ends: reason"), out.log.rindex("LAB clocks v1 "))
        self.assertLess(out.log.rindex("LAB clocks v1 "), out.log.index("LAB run ended"))
        self.assertGreater(out.log.rindex("LAB clocks v1 "), out.log.rindex("LAB perf notice"))

    def test_a_level_that_fails_is_shown(self):
        out = self.run_with("gpu=high", perf_ext=0, refreshes=300)
        self.assertRegex(out.log, r"LAB clocks v1 steady_ms=\d+ ext=off cpu_level=unset gpu_level=failed:-9 ")

    def test_fence_instead_of_glfinish(self):
        out = self.run_with("fence", refreshes=1200, drop_at=600)
        self.assertIn("LAB perf: fence with EGL_ANDROID_native_fence_sync", out.log)
        g = self.assertSafe(out)
        self.assertEqual(g["glFinish"], 0)
        self.assertEqual(g["fences_used"], g["pictures"] - g["shutdown_releases"])
        self.assertEqual(g["images_made"], g["pictures"])

    def test_fence_falls_back_to_glfinish(self):
        for more, line in (({"native_fence": 0}, "LAB perf: fence not possible, glFinish as before"),
                           ({"fence_fails": 1}, "LAB perf: fence with EGL_ANDROID_native_fence_sync")):
            with self.subTest(more):
                out = self.run_with("fence", refreshes=1000, **more)
                self.assertIn(line, out.log)
                g = self.assertSafe(out)
                self.assertEqual(g["fences_used"], 0)
                self.assertEqual(g["glFinish"], g["pictures"] - g["shutdown_releases"])
        self.assertRegex(out.log, r"fence_failures=[1-9]")

    def test_one_image_per_buffer(self):
        out = self.run_with("cache", refreshes=1200, drop_at=600)
        g = self.assertSafe(out)
        # Three buffers per image reader, and a new reader after the reconnect. The old reader's buffers are let go
        # when the first picture of the new one comes: three, and the new picture's buffer while it is imported.
        self.assertEqual((g["readers"], g["images_made"], g["most_buffers_held"]), (2, 6, 4))
        self.assertEqual(g["glFinish"], g["pictures"] - g["shutdown_releases"])
        self.assertRegex(out.log, r"LAB perf stats: .* images_made=[36] images_reused=\d{3}")

    def test_an_image_that_cannot_be_made(self):
        out = self.run_with("cache", image_fails=2)
        self.assertEqual(out.log.count("LAB perf cache: eglCreateImageKHR failed"), 2)
        self.assertNotIn("eglGetNativeClientBufferANDROID failed", out.log)
        g = self.assertSafe(out)
        self.assertEqual(g["images_made"], 3)

    def test_more_buffers_than_the_cache_holds(self):
        # Taken in turn, 20 buffers miss a cache of 12 every time: an image per picture, as without the cache, and
        # never more than 12 buffers held, plus the picture being imported.
        out = self.run_with("cache", buffers=20)
        g = self.assertSafe(out)
        self.assertEqual(g["images_made"], g["pictures"])
        self.assertEqual(g["most_buffers_held"], 13)
        out = self.run_with("cache", buffers=12)
        g = self.assertSafe(out)
        self.assertEqual((g["images_made"], g["most_buffers_held"]), (12, 12))

    def test_all_together(self):
        out = self.run_with("p1 p2 p3", refreshes=2000)
        self.assertIn("LAB order accepted: run", out.log)
        self.assertIn("LAB perf options: cpu=high gpu=high fence cache thread", out.log)
        g = self.assertSafe(out)
        self.assertEqual((g["glFinish"], g["images_made"]), (0, 3))
        # The records keep their meaning: every picture taken after the wake-up and before the end of its refresh.
        for v in out.records["intervals"]:
            if v["acquire_ns"]:
                self.assertLess(v["acquire_ns"], v["end_ns"])
        stats = re.findall(r"LAB perf stats: wake_end_us=(\d+)/(\d+)/(\d+) n=(\d+) render_us=\S+ n=\d+ "
                           r"acquire_us=\S+ n=(\d+) import_us=\S+ n=\d+ images_made=(\d+) images_reused=(\d+) "
                           r"fences=(\d+) fence_failures=0", out.log)
        # One line per 10 s of display time: 900 refreshes at 90 Hz.
        self.assertEqual(len(stats), 2)
        for p50, p90, top, refreshes, pictures, made, reused, fences in stats:
            self.assertLessEqual(int(p50), int(p90))
            self.assertLessEqual(int(p90), int(top))
            self.assertIn(int(refreshes), (900, 901, 902))
            self.assertEqual(int(made) + int(reused), int(pictures))
            self.assertIn(int(fences), (int(pictures), int(pictures) - 1))

    def test_thread_of_the_frame_loop(self):
        out = self.run_with("thread")
        self.assertIn("LAB perf thread renderer-main: result 0", out.log)
        registered = re.search(r"^FAKE thread type 3, thread (\d+)$", out.log, re.M)
        frame_loop = re.search(r"^FAKE the frame loop is thread (\d+)$", out.log, re.M)
        self.assertEqual(registered[1], frame_loop[1])
        out = self.run_with("p3", thread_ext=0)
        self.assertIn("LAB perf: runtime does not have XR_KHR_android_thread_settings", out.log)
        self.assertIn("LAB perf thread not set: no XR_KHR_android_thread_settings", out.log)
        self.assertNotIn("FAKE thread type", out.log)
        self.assertSafe(out)


if __name__ == "__main__":
    unittest.main()
