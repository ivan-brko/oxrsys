# SPDX-License-Identifier: MPL-2.0
"""Lab word colourspace=default|rec709|p3|rec2020 (LabPerf.h): what the headset is told that the pictures' colours mean
(XR_FB_color_space). Without the word nothing is enabled, called or logged; default only logs what the headset says;
whatever the runtime answers, the stream goes on. FAKE_HEADSET: a build with records."""
import re
import unittest

from client import ClientTest, order_text

EXTENSION = "XR_FB_color_space"
SPACES = {"rec709": 2, "p3": 6, "rec2020": 1}
UNSUPPORTED = -1000108000


class Colour(ClientTest):
    def run_with(self, text, order=True, refreshes=300, **more):
        prepare = None if text is None else lambda files: (files / "lab-perf.txt").write_text(text)
        return self.client(order_text() if order else None, prepare, refreshes=refreshes, **more)

    def enabled(self, out):
        return re.search(r"Enabled OpenXR extensions: (.*)$", out.log, re.M)[1]

    def asked(self, out):
        """(space, session, times begun, refreshes so far) of each xrSetColorSpaceFB."""
        return [(int(space), session, int(begun), int(refreshes)) for space, session, begun, refreshes in re.findall(
            r"^FAKE colour space (-?\d+) asked for: session (\w+), begun (\d+) times, (\d+) refreshes$", out.log, re.M)]

    def said(self, out):
        return re.findall(r"LAB colour space.*$", out.log, re.M)

    def assertStreamed(self, out, least=250):
        """The run went to its end with new pictures all the time."""
        pictures = {v["presentation_time_us"] for v in out.records["intervals"] if v["presentation_time_us"]}
        self.assertGreater(len(pictures), least)
        self.assertNotIn("FAKE ERROR", out.log)
        self.assertNotIn("Session STOPPING", out.log)

    def test_without_the_word_nothing_is_called(self):
        for text, order in ((None, True), ("p2", True), ("colourspace=rec709", False), ("colourspace=srgb", True)):
            with self.subTest(text=text, order=order):
                out = self.run_with(text, order=order)
                self.assertNotIn(EXTENSION, out.log)
                self.assertNotIn("FAKE colour space", out.log)
                self.assertEqual(self.said(out), [])
                if order:
                    self.assertStreamed(out)
        self.assertIn("LAB perf options refused: unknown word 'colourspace=srgb'; none used", out.log)

    def test_each_word_sets_its_space_once_before_the_first_refresh(self):
        for word, space in SPACES.items():
            with self.subTest(word):
                out = self.run_with(f"colourspace={word}")
                self.assertIn(f"LAB perf options: colourspace={word}", out.log)
                self.assertIn(EXTENSION, self.enabled(out))
                self.assertEqual(self.asked(out), [(space, "there", 1, 0)])
                self.assertEqual(self.said(out), [
                    "LAB colour space: runtime has XR_FB_color_space",
                    "LAB colour space of the display itself (not what the compositor takes for our pictures): p3(6), result 0",
                    "LAB colour spaces the headset lists: rec2020(1) rift_cv1(3) quest(5) p3(6) rec709(2), result 0",
                    f"LAB colour space {word} set: result 0"])
                self.assertStreamed(out)

    def test_default_asks_the_headset_and_sets_nothing(self):
        out = self.run_with("colourspace=default")
        self.assertIn(EXTENSION, self.enabled(out))
        self.assertEqual(self.asked(out), [])
        self.assertEqual(len(self.said(out)), 4)
        self.assertEqual(self.said(out)[-1], "LAB colour space default: nothing set, the headset's default stays")
        self.assertStreamed(out)

    def test_a_refused_space_is_logged_and_the_stream_goes_on(self):
        for more, result in (({"colour_709": 0}, UNSUPPORTED), ({"colour_result": -2}, -2)):
            with self.subTest(more):
                out = self.run_with("colourspace=rec709", **more)
                self.assertEqual(self.asked(out), [(2, "there", 1, 0)])
                self.assertEqual(self.said(out)[-1],
                                 f"LAB colour space rec709 refused: result {result}; the headset's default stays")
                self.assertStreamed(out)

    def test_without_the_extension(self):
        for word in ("rec709", "default"):
            with self.subTest(word):
                out = self.run_with(f"colourspace={word}", colour_ext=0)
                self.assertNotIn(EXTENSION, self.enabled(out))
                self.assertEqual(self.asked(out), [])
                self.assertEqual(self.said(out), [
                    "LAB colour space: runtime does not have XR_FB_color_space",
                    f"LAB colour space {word} not set: XR_FB_color_space cannot be used; the headset's default stays"])
                self.assertStreamed(out)

    def test_an_extension_without_its_function(self):
        out = self.run_with("colourspace=rec709", colour_ext=2)
        self.assertEqual(self.said(out), [
            "LAB colour space: runtime has XR_FB_color_space",
            "LAB colour space rec709 not set: XR_FB_color_space cannot be used; the headset's default stays"])
        self.assertStreamed(out)

    def test_a_headset_that_says_nothing_about_itself(self):
        out = self.run_with("colourspace=rec709", colour_own=-1, colour_list_fails=1)
        self.assertEqual(self.said(out)[1:], [
            "LAB colour space of the display itself (not what the compositor takes for our pictures): not given, result 0",
            "LAB colour spaces the headset lists: none, result -2",
            "LAB colour space rec709 set: result 0"])
        self.assertStreamed(out)

    def test_set_again_when_the_session_begins_again(self):
        # A lab run ends when the headset sleeps; here the session is ready again before the main loop sees that.
        out = self.run_with("colourspace=rec709", wake_at=100)
        self.assertEqual(self.asked(out), [(2, "there", 1, 0), (2, "there", 2, 100)])
        said = self.said(out)
        self.assertEqual(said.count("LAB colour space rec709 set: result 0"), 2)
        self.assertEqual(sum("lists" in line for line in said), 1) # what the headset says about itself: once per start
        self.assertEqual(sum("display itself" in line for line in said), 1)

    def test_with_the_surface_option(self):
        # Then the compositor reads the decoder's pictures itself, and nothing else of the app touches their colours.
        out = self.run_with("surface colourspace=rec709", refreshes=600)
        self.assertIn("LAB surface: the decoder writes into the surface swapchain", out.log)
        self.assertEqual(self.asked(out), [(2, "there", 1, 0)])


if __name__ == "__main__":
    unittest.main()
