# SPDX-License-Identifier: MPL-2.0
"""What the headset is told that the pictures' colours mean (XR_FB_color_space): BT.709 in every start, in the normal client
too, after every session begin and before the first frame. The lab word colourspace=default|rec709|p3|rec2020 (LabPerf.h)
says something else, or nothing (default), and logs what the headset says about colours. Whatever the runtime answers,
the stream goes on. Also the lab word yuvmatrix (LabYuvFit.h). FAKE_HEADSET: a build with records; FAKE_NORMAL: the normal build."""
import os
import re
import unittest

import client
from client import ClientTest, order_text

SPACES = {"rec709": 2, "p3": 6, "rec2020": 1}
UNSUPPORTED = -1000108000
SET = "colour space rec709 set: result 0"


class Colour(ClientTest):
    def run_with(self, text=None, order=True, refreshes=300, normal=False, **more):
        """A lab build with lab-perf.txt, or the normal client (never an order)."""
        prepare = None if text is None else lambda files: (files / "lab-perf.txt").write_text(text)
        client.PROGRAM = os.environ["FAKE_NORMAL" if normal else "FAKE_HEADSET"]
        try:
            return self.client(order_text() if order and not normal else None, prepare, refreshes=refreshes, **more)
        finally:
            client.PROGRAM = os.environ["FAKE_HEADSET"]

    def asked(self, out):
        """(space, session, times begun, refreshes so far) of each xrSetColorSpaceFB."""
        return [(int(space), session, int(begun), int(refreshes)) for space, session, begun, refreshes in re.findall(
            r"^FAKE colour space (-?\d+) asked for: session (\w+), begun (\d+) times, (\d+) refreshes$", out.log, re.M)]

    def extensions(self, out):
        """What the client asks xrCreateInstance for, each as often as it stands there."""
        return sorted(re.search(r"^FAKE extensions asked for: (.*)$", out.log, re.M)[1].split())

    def said(self, out):
        """The client's own lines on colours."""
        return re.findall(r"^OXRSys-Android: ((?:LAB )?colour space.*)$", out.log, re.M)

    def assertStreamed(self, out, least=250):
        """New pictures came to the end."""
        self.assertGreater(int(re.search(r"^FAKE gpu: .*\bpictures=(\d+)", out.log, re.M)[1]), least)
        self.assertNotIn("FAKE ERROR", out.log)

    # Every kind of start that has no word: (normal build, order, lab-perf.txt, start of the client's line).
    WITHOUT_A_WORD = ((True, False, None, ""), (False, False, None, ""), (False, False, "colourspace=p3", ""),
                      (False, True, None, "LAB "), (False, True, "p2", "LAB "), (False, True, "colourspace=srgb", "LAB "))

    def test_every_start_says_bt709(self):
        for normal, order, text, start in self.WITHOUT_A_WORD:
            with self.subTest(normal=normal, order=order, text=text):
                out = self.run_with(text, order=order, normal=normal)
                self.assertEqual(self.asked(out), [(2, "there", 1, 0)])
                self.assertEqual(self.said(out), [start + SET])
                self.assertStreamed(out)
                if not order:
                    self.assertEqual(re.findall("LAB.*", out.log),
                                     [] if normal else ["LAB everyday: samplephase on (no accepted order)"])
        self.assertIn("LAB perf options refused: unknown word 'colourspace=srgb'; none used", out.log)

    def test_no_other_extension(self):
        # The headset offers everything the client knows of; a second time, an extension could cost the whole start.
        normal = ["XR_EXT_hand_tracking", "XR_FB_color_space", "XR_FB_display_refresh_rate", "XR_KHR_opengl_es_enable"]
        lab = sorted(normal + ["XR_KHR_convert_timespec_time"])
        offered = {"rates": 1, "meta_metrics": 1}
        self.assertEqual(self.extensions(self.run_with(normal=True, **offered)), normal)
        self.assertEqual(self.extensions(self.run_with(order=False, **offered)), lab)
        for text in (None, "colourspace=default", *(f"colourspace={word}" for word in SPACES)):
            with self.subTest(text):
                self.assertEqual(self.extensions(self.run_with(text, **offered)), lab)

    def test_only_a_begun_session_is_told(self):
        # Not again when the session becomes focused, nor after the system menu.
        for normal, start in ((True, ""), (False, "LAB ")):
            out = self.run_with(normal=normal, focus_at=50)
            self.assertEqual(out.log.count("Session state: 4 -> 5"), 2)
            self.assertEqual(self.asked(out), [(2, "there", 1, 0)])
            self.assertEqual(self.said(out), [start + SET])
            self.assertStreamed(out)

    def test_each_word_sets_its_space(self):
        for word, space in SPACES.items():
            with self.subTest(word):
                out = self.run_with(f"colourspace={word}")
                self.assertIn(f"LAB perf options: colourspace={word}", out.log)
                self.assertEqual(self.asked(out), [(space, "there", 1, 0)])
                self.assertEqual(self.said(out), [
                    "LAB colour space of the display itself (not what the compositor takes for our pictures): p3(6), result 0",
                    "LAB colour spaces the headset lists: rec2020(1) rift_cv1(3) quest(5) p3(6) rec709(2), result 0",
                    f"LAB colour space {word} set: result 0"])
                self.assertStreamed(out)

    def test_default_sets_nothing(self):
        for ext in (1, 0):
            out = self.run_with("colourspace=default", colour_ext=ext)
            self.assertEqual(self.asked(out), [])
            self.assertEqual(self.said(out)[-1], "LAB colour space default: nothing set, the headset takes its own")
            self.assertStreamed(out)

    def test_a_refused_space_is_logged_and_the_stream_goes_on(self):
        for more, result in (({"colour_709": 0}, UNSUPPORTED), ({"colour_result": -2}, -2)):
            for normal, start in ((True, ""), (False, "LAB ")):
                with self.subTest(normal=normal, **more):
                    out = self.run_with(normal=normal, **more)
                    self.assertEqual(self.asked(out), [(2, "there", 1, 0)])
                    self.assertEqual(self.said(out), [f"{start}colour space rec709 refused: result {result}"])
                    self.assertStreamed(out)

    def test_without_the_extension(self):
        for normal, text, start in ((True, None, ""), (False, None, "LAB "), (False, "colourspace=rec709", "LAB ")):
            with self.subTest(normal=normal, text=text):
                out = self.run_with(text, normal=normal, colour_ext=0)
                self.assertNotIn("XR_FB_color_space", re.search(r"Enabled OpenXR extensions: .*", out.log)[0])
                self.assertEqual(self.asked(out), [])
                self.assertEqual(self.said(out)[-1],
                                 start + "colour space rec709 not set: the runtime has no XR_FB_color_space")
                self.assertEqual(self.said(out)[:-1], [] if text is None else [
                    "LAB colour spaces the headset lists: none, it has no XR_FB_color_space"])
                self.assertStreamed(out)

    def test_an_extension_without_its_function(self):
        for normal, start in ((True, ""), (False, "LAB ")):
            out = self.run_with(normal=normal, colour_ext=2)
            self.assertEqual(self.said(out), [start + "colour space rec709 not set: the runtime has no xrSetColorSpaceFB"])
            self.assertStreamed(out)

    def test_a_missing_list_function(self):
        # Only the lab word lists; the space is set all the same.
        for normal, start in ((True, ""), (False, "LAB ")):
            out = self.run_with(normal=normal, colour_ext=3)
            self.assertEqual(self.said(out), [start + SET])
            self.assertStreamed(out)
        out = self.run_with("colourspace=p3", colour_ext=3)
        self.assertEqual(self.asked(out), [(6, "there", 1, 0)])
        self.assertEqual(self.said(out)[1:], ["LAB colour spaces the headset lists: none, result -7",
                                              "LAB colour space p3 set: result 0"])
        self.assertStreamed(out)

    def test_a_headset_that_says_nothing_about_itself(self):
        out = self.run_with("colourspace=rec709", colour_own=-1, colour_list_fails=1)
        self.assertEqual(self.said(out), [
            "LAB colour space of the display itself (not what the compositor takes for our pictures): not given, result 0",
            "LAB colour spaces the headset lists: none, result -2", "LAB " + SET])
        self.assertStreamed(out)

    def test_said_again_after_a_sleep(self):
        # The normal client goes on after the sleep.
        out = self.run_with(normal=True, wake_at=100)
        self.assertEqual(self.asked(out), [(2, "there", 1, 0), (2, "there", 2, 100)])
        self.assertEqual(self.said(out), [SET, SET])
        self.assertStreamed(out, least=150)
        # A lab run ends when the headset sleeps; here the session is ready again before the main loop sees that. What
        # the headset says about itself comes once per start.
        out = self.run_with("colourspace=rec709", wake_at=100)
        self.assertEqual(self.asked(out), [(2, "there", 1, 0), (2, "there", 2, 100)])
        self.assertEqual(len(self.said(out)), 4)
        self.assertEqual(self.said(out)[2:], ["LAB " + SET] * 2)

    def test_with_the_surface_option(self):
        # Then the compositor reads the decoder's pictures itself, and nothing else of the app touches their colours.
        out = self.run_with("surface", refreshes=600)
        self.assertIn("LAB surface: the decoder writes into the surface swapchain", out.log)
        self.assertEqual(self.asked(out), [(2, "there", 1, 0)])

    def test_with_sound(self):
        # The Mac's sound (test_audio.py) and the colours meet in the app's start and after a sleep: the space is told at
        # every session begin, the sound's connection comes with the Mac's, later. In real time, for the sound; the headset
        # is worn again (on_at) half a second after it woke.
        hz = 90
        for normal, refused in ((True, 0), (False, 0), (True, -2)):
            with self.subTest(normal=normal, refused=refused):
                out = self.run_with(order=False, normal=normal, refreshes=8 * hz, real_time=1, audio=1,
                                    colour_result=refused, wake_at=3 * hz, on_at=3 * hz + hz // 2)
                self.assertEqual([(space, begun) for space, _, begun, _ in self.asked(out)], [(2, 1), (2, 2)])
                self.assertEqual(self.said(out), [SET if refused == 0 else "colour space rec709 refused: result -2"] * 2)
                events = re.findall(r"^FAKE (colour space 2 asked for|audio connection \d+ asked for)", out.log, re.M)
                self.assertEqual(events, ["colour space 2 asked for", "audio connection 1 asked for",
                                          "colour space 2 asked for", "audio connection 2 asked for"])
                sounding, wrong = map(int, re.search(r"sounding_ms=(\d+) silent_ms=\d+ wrong=(\d+)", out.log).groups())
                self.assertGreater(sounding, 3000)
                self.assertEqual(wrong, 0)
                self.assertStreamed(out)
        # And the other way round: without sound, or with an output that does not open, the colours are told all the same.
        for more in ({"audio": 0}, {"audio": 1, "audio_open_fails": 1}):
            with self.subTest(**more):
                out = self.run_with(normal=True, refreshes=3 * hz, real_time=1, **more)
                self.assertEqual(self.asked(out), [(2, "there", 1, 0)])
                self.assertEqual(self.said(out), [SET])

    def matrix(self, out):
        """(what the client says of the driver's matrix, the reads of picture points: kind, refreshes so far)."""
        reads = re.findall(r"^FAKE glReadPixels 16x16 as (\w+), a picture bound 1, (\d+) refreshes$", out.log, re.M)
        self.assertEqual(len(reads), out.log.count("FAKE glReadPixels"))
        return re.findall(r"LAB yuv matrix: (.*)", out.log), [(kind, int(at)) for kind, at in reads]

    def test_the_drivers_matrix_is_measured_once(self):
        # Also with a second connection, which counts its pictures from 0 again.
        for matrix, other in ((709, 601), (601, 709)):
            with self.subTest(matrix):
                out = self.run_with("yuvmatrix", yuv_matrix=matrix, refreshes=600, drop_at=300)
                self.assertIn("LAB perf options: yuvmatrix", out.log)
                (said,), reads = self.matrix(out)
                self.assertTrue(said.startswith(f"bt{matrix} fits, "), said)
                errors = dict(re.findall(r"bt(\d+) ([\d.]+) \(limited\)", said))
                self.assertLess(float(errors[str(matrix)]), 1)
                self.assertGreater(float(errors[str(other)]), 3)
                self.assertEqual([kind for kind, _ in reads], ["rgb", "yuv"])
                self.assertEqual(reads[0][1], reads[1][1])
                self.assertGreaterEqual(reads[0][1], 120)
                self.assertLess(reads[0][1], 200)
                self.assertStreamed(out, least=400)

    def test_the_matrix_is_measured_only_with_its_word(self):
        for normal, order, text, _ in self.WITHOUT_A_WORD:
            self.assertEqual(self.matrix(self.run_with(text, order=order, normal=normal)), ([], []))
        self.assertEqual(self.matrix(self.run_with("yuvmatrix", order=False)), ([], []))

    def test_a_matrix_that_cannot_be_measured(self):
        for option, said, reads in (({"yuv_ext": 0}, "not measured, the driver has no GL_EXT_YUV_target", 0),
                                    ({"yuv_error": 1}, "not measured, the picture could not be read (GL error 0x502)", 2),
                                    ({"yuv_grey": 1}, "not clear, mean error bt601 0.00 (limited), bt709 0.00 (limited) of "
                                                      "255, 0 points", 2)):
            with self.subTest(said):
                out = self.run_with("yuvmatrix", **option)
                found = self.matrix(out)
                self.assertEqual((found[0], len(found[1])), ([said], reads))
                self.assertStreamed(out)


if __name__ == "__main__":
    unittest.main()
