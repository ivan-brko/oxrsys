# SPDX-License-Identifier: MPL-2.0
"""The display rate: the lab builds ask for the same rates in the same steps as the normal client. ClientConnect waits
until the requested rate is active (our commit "Report the Quest display refresh after the requested change settles"),
so already the first connection reports 90 Hz, which 1.3.0 did not."""
import os
import re
import unittest

import client
from test_motion import motion_order


class Rates(client.ClientTest):
    def steps(self, program, order):
        client.PROGRAM = os.environ[program]
        out = self.client(order, refreshes=600, rates=1, drop_at=300)
        return re.findall(r"asks for .*|ClientConnect.*refresh=\d+Hz|Active display refresh.*|Frame timing display.*",
                          out.log)

    def test_same_steps_as_the_normal_client(self):
        normal = self.steps("FAKE_NORMAL", None)
        print("\n".join(normal))
        self.assertEqual([line for line in normal if line.startswith("asks")],
                         ["asks for 72 Hz, the display has 72 Hz", "asks for 90 Hz, the display has 72 Hz",
                          "asks for 90 Hz, the display has 90 Hz"])
        self.assertEqual([line[-4:] for line in normal if line.startswith("ClientConnect")], ["90Hz", "90Hz"])
        self.assertEqual(self.steps("FAKE_PLAIN", client.order_text()), normal)
        self.assertEqual(self.steps("FAKE_MOTION", motion_order()), normal)


if __name__ == "__main__":
    unittest.main()
