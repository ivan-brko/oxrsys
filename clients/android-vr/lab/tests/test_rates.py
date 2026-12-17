# SPDX-License-Identifier: MPL-2.0
"""The display rate. The normal client asks for 72 Hz, the default of upstream, and for 90 Hz when the Mac wants it. The
lab builds ask for 90 Hz already when the session is created. ClientConnect waits until the requested rate is active
(our commit "Report the Quest display refresh after the requested change settles"), so all report 90 Hz from the first
connection on."""
import os
import re
import unittest

import client
from test_motion import motion_order


class Rates(client.ClientTest):
    """A rate that the session already asked for is not asked for again (our change to "Report the Quest display
    refresh after the requested change settles"): that would start the wait for the switch anew."""
    def steps(self, program, order, **options):
        client.PROGRAM = os.environ[program]
        out = self.client(order, **{"refreshes": 600, "rates": 1, "drop_at": 300, **options})
        return re.findall(r"asks for .*|ClientConnect.*refresh=\d+Hz|Active display refresh.*|Frame timing display.*"
                          r"|Display refresh \d+Hz (?:reached|not reached).*", out.log)

    def test_lab_builds_start_at_90_hz(self):
        normal = self.steps("FAKE_NORMAL", None)
        print("\n".join(normal))
        self.assertEqual([line for line in normal if line.startswith("asks")],
                         ["asks for 72 Hz, the display has 72 Hz", "asks for 90 Hz, the display has 72 Hz"])
        self.assertEqual([line[-4:] for line in normal if line.startswith("ClientConnect")], ["90Hz", "90Hz"])
        for program, order in (("FAKE_PLAIN", client.order_text()), ("FAKE_MOTION", motion_order())):
            lab = self.steps(program, order)
            print("\n".join(lab))
            asks = [line for line in lab if line.startswith("asks")]
            # At the start, before any connection, and only then: the announces of both connections ask for the same rate.
            self.assertEqual(asks, ["asks for 90 Hz, the display has 72 Hz"])
            self.assertLess(lab.index(asks[0]), min(i for i, line in enumerate(lab) if line.startswith("ClientConnect")))
            self.assertEqual([line[-4:] for line in lab if line.startswith("ClientConnect")], ["90Hz", "90Hz"])

    def test_slow_switch_on_a_late_connection(self):
        # As the review showed with this fake, not on a headset: the Mac comes 1.5 s after the start and the display needs
        # 0.7 s for a switch.
        # The normal client asks for 90 Hz only then, waits 0.5 s and reports 72 Hz. The lab builds asked at the start.
        options = {"refreshes": 400, "drop_at": 0, "real_time": 1, "mac_from_ms": 1500, "rate_after_ms": 700}
        reported = {}
        for program, order in (("FAKE_NORMAL", None), ("FAKE_PLAIN", client.order_text()),
                               ("FAKE_MOTION", motion_order())):
            steps = self.steps(program, order, **options)
            reported[program] = [line[-4:] for line in steps if line.startswith("ClientConnect")]
        self.assertEqual(reported, {"FAKE_NORMAL": ["72Hz"], "FAKE_PLAIN": ["90Hz"], "FAKE_MOTION": ["90Hz"]})

    def test_slow_switch_with_the_mac_at_once(self):
        # The display needs 1.2 s for a switch and the Mac is there at once. The normal client waits at most 0.5 s and
        # reports 72 Hz; the lab builds wait at most 2 s and report 90 Hz. Every build writes how long the switch took.
        options = {"refreshes": 400, "drop_at": 0, "real_time": 1, "mac_from_ms": 0, "rate_after_ms": 1200}
        reported = {}
        for program, order in (("FAKE_NORMAL", None), ("FAKE_PLAIN", client.order_text()),
                               ("FAKE_MOTION", motion_order())):
            steps = self.steps(program, order, **options)
            print("\n".join(steps))
            reported[program] = [line[-4:] for line in steps if line.startswith("ClientConnect")]
            took = [int(ms) for ms in re.findall(r"Display refresh 90Hz reached (\d+) ms after the request", "\n".join(steps))]
            self.assertEqual(len(took), 1, program)
            self.assertGreaterEqual(took[0], 1200, program)
            self.assertLess(took[0], 1500, program)
            missed = re.findall(r"Display refresh 90Hz not reached after (\d+) ms", "\n".join(steps))
            if program == "FAKE_NORMAL":
                self.assertEqual(len(missed), 1)
                self.assertGreaterEqual(int(missed[0]), 500)
                self.assertLess(int(missed[0]), 700)
            else:
                self.assertEqual(missed, [], program)
        self.assertEqual(reported, {"FAKE_NORMAL": ["72Hz"], "FAKE_PLAIN": ["90Hz"], "FAKE_MOTION": ["90Hz"]})


if __name__ == "__main__":
    unittest.main()
