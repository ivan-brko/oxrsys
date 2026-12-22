# SPDX-License-Identifier: MPL-2.0
"""The Mac's sound in the normal client (QuestAudioPlayer, QuestAudioBuffer), in real time: a fake Mac sends 48 kHz blocks
on a connection of their own, and a fake AAudio output takes them at its own pace. FAKE_HEADSET: the normal build."""
import re
import unittest

import client

AUDIO_OUTPUT_BIT = 0x8
HZ = 72


class Audio(client.ClientTest):
    def run_client(self, seconds, **options):
        out = self.client(None, refreshes=int(seconds * HZ), hz=HZ, real_time=1, **options)
        self.assertNotIn("FAKE ERROR", out.log)
        self.assertRegex(out.log, "FAKE android_main returned|FAKE the main loop sleeps without limit")
        found = re.search(r"FAKE audio: connections=(\d+) streams=(\d+) open=(\d+) sounding_ms=(\d+) silent_ms=(\d+) wrong=(\d+)",
                          out.log)
        names = ("connections", "streams", "open", "sounding_ms", "silent_ms", "wrong")
        out.audio = dict(zip(names, map(int, found.groups()))) if found else None
        if found:
            self.assertEqual((out.audio["open"], out.audio["wrong"]), (0, 0))
        return out

    def states(self, out):
        return [dict(part.split("=") for part in line.split()) for line in
                re.findall(r"Headset audio: (low_ms=.*)", out.log)]

    def test_the_mac_is_heard(self):
        out = self.run_client(5, audio=1, xr_lead_us=30000, xr_is_steady=1)
        self.assertEqual((out.audio["connections"], out.audio["streams"]), (1, 1))
        self.assertIn("FAKE audio output opened rate=48000 channels=2 float=1", out.log)
        self.assertGreater(out.audio["sounding_ms"], 2000)
        capabilities = re.findall(r"FAKE client capabilities 0x([0-9a-f]+)", out.log)
        self.assertTrue(capabilities and all(int(c, 16) & AUDIO_OUTPUT_BIT for c in capabilities))
        state = self.states(out)[-1]
        # The fake device: 2 bursts of 2 ms, and 10 ms of hardware behind them.
        self.assertEqual(state["device_buffer_ms"], "4.0")
        self.assertGreater(float(state["device_latency_ms"]), 8)
        self.assertLess(float(state["device_latency_ms"]), 20)
        self.assertNotEqual(state["sound_minus_picture_ms"], "unknown")
        # Shared with the system's own sounds.
        self.assertIn("low_latency=1 exclusive=0", out.log)

    def test_a_mac_without_sound_changes_nothing(self):
        out = self.run_client(2, audio=0)
        self.assertIsNone(out.audio)
        self.assertNotIn("Headset audio", out.log)
        self.assertNotIn("port 9947", out.log)

    def test_no_sound_from_the_app_opens_no_output(self):
        out = self.run_client(3, audio=1, audio_silent=1)
        self.assertEqual((out.audio["connections"], out.audio["streams"]), (1, 0))

    def test_a_missing_adb_reverse_is_tried_again_seldom_and_logged_once(self):
        for reverse in (0, 2):
            with self.subTest(reverse=reverse):
                out = self.run_client(5, audio=1, audio_reverse=reverse)
                # At once, then after 1, 2, 4 and always 5 s more. The run has 5 s or, on a busy Mac, more.
                asked = [int(ms) for ms in re.findall(r"FAKE audio connection \d+ asked for at (\d+) ms", out.log)]
                self.assertGreaterEqual(len(asked), 3)
                for n, waited in enumerate(b - a for a, b in zip(asked, asked[1:])):
                    self.assertGreaterEqual(waited, min(1000 * 2 ** n, 5000) - 1, asked)
                    self.assertLess(waited, min(1000 * 2 ** n, 5000) + 500, asked)
                self.assertEqual(out.audio["streams"], 0)
                self.assertEqual(out.log.count("no sound from the Mac"), 1)
                # The picture goes on as with sound: the frame loop never waits for the audio connection.
                self.assertGreater(len(out.ends), 4 * HZ)

    def test_the_connection_comes_back(self):
        for fault in ("audio_ends_ms", "audio_bad_ms"):
            with self.subTest(fault=fault):
                out = self.run_client(5, audio=1, **{fault: 1000})
                self.assertEqual((out.audio["connections"], out.audio["streams"]), (2, 2))
                self.assertGreater(out.audio["sounding_ms"], 1500)
        self.assertIn("the Mac sent something that is not 48 kHz stereo sound", out.log)

    def test_another_output_replaces_one_that_goes_away(self):
        out = self.run_client(4, audio=1, audio_lost_ms=1000)
        self.assertIn("FAKE the audio output is gone", out.log)
        self.assertEqual((out.audio["connections"], out.audio["streams"]), (1, 2))
        self.assertGreater(out.audio["sounding_ms"], 1500)

    def test_without_an_output_the_mac_gets_its_sound_back(self):
        # The Mac is silent while the connection stands.
        out = self.run_client(3, audio=1, audio_open_fails=1)
        self.assertEqual(out.audio["streams"], 0)
        stood = [int(ms) for ms in re.findall(r"FAKE audio connection \d+ over after (\d+) ms", out.log)]
        self.assertTrue(stood and max(stood) < 500, stood)

    def test_an_output_that_opens_but_does_not_run_ends_the_connection(self):
        # Within the second of sound after which the Mac falls silent.
        out = self.run_client(4, audio=1, audio_dead=1)
        self.assertGreaterEqual(out.audio["streams"], 2)
        stood = [int(ms) for ms in re.findall(r"FAKE audio connection \d+ over after (\d+) ms", out.log)]
        self.assertTrue(stood and max(stood) < 950, stood)
        self.assertNotIn("no sound from the Mac", out.log)

    def test_an_output_that_stops_without_an_error_ends_the_connection(self):
        out = self.run_client(5, audio=1, audio_stops_ms=1000)
        self.assertIn("the headset's output stopped without an error", out.log)
        self.assertEqual((out.audio["connections"], out.audio["streams"]), (2, 2))
        still = int(re.search(r"FAKE the audio output stands still at (\d+) ms", out.log)[1])
        over = int(re.search(r"FAKE audio connection 1 over after \d+ ms, at (\d+) ms", out.log)[1])
        self.assertGreater(over - still, 700)
        self.assertLess(over - still, 1000) # the Mac plays again after that
        self.assertGreater(out.audio["sounding_ms"], 1500)

    def test_outputs_that_go_away_again_and_again_are_opened_ever_more_seldom(self):
        out = self.run_client(5, audio=1, audio_lost_ms=100, audio_lost_all=1)
        asked = [int(ms) for ms in re.findall(r"FAKE audio connection \d+ asked for at (\d+) ms", out.log)]
        over = [int(ms) for ms in re.findall(r"FAKE audio connection \d+ over after \d+ ms, at (\d+) ms", out.log)]
        self.assertGreaterEqual(len(asked), 3)
        # The second one follows at once, all later ones after 1, 2 and 4 s without a connection.
        self.assertEqual(out.audio["streams"], out.audio["connections"] + 1)
        for n, waited in enumerate(b - a for a, b in zip(over, asked[1:])):
            self.assertGreaterEqual(waited, 1000 * 2 ** n - 60, (asked, over))
            self.assertLess(waited, 1000 * 2 ** n + 500, (asked, over))

    def test_a_headset_that_is_taken_off_ends_the_sound(self):
        out = self.run_client(6, audio=1, off_at=2 * HZ, on_at=4 * HZ)
        self.assertEqual((out.audio["connections"], out.audio["streams"]), (2, 2))
        off = int(re.search(r"FAKE the headset is taken off at (\d+) ms", out.log)[1])
        over = int(re.search(r"FAKE audio connection 1 over after \d+ ms, at (\d+) ms", out.log)[1])
        self.assertGreaterEqual(over, off)
        self.assertLess(over - off, 300)

    def test_a_new_connection_to_the_mac_brings_the_sound_back(self):
        out = self.run_client(6, audio=1, drop_at=2 * HZ)
        self.assertGreaterEqual(out.audio["connections"], 2)
        self.assertEqual(out.audio["streams"], out.audio["connections"])

    def test_the_session_stops(self):
        out = self.run_client(4, audio=1, stop_at=2 * HZ, destroy_ms=6000)
        self.assertEqual(out.audio["connections"], 1)

    def test_a_device_that_runs_dry_gets_a_larger_buffer_up_to_a_limit(self):
        for wanted, buffer_ms in ((4, "8.0"), (100, "12.0")):
            with self.subTest(wanted=wanted):
                out = self.run_client(5, audio=1, audio_xruns=wanted)
                self.assertEqual(self.states(out)[-1]["device_buffer_ms"], buffer_ms)


if __name__ == "__main__":
    unittest.main(verbosity=2)
