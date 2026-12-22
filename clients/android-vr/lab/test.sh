#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# All tests that need no headset. Opens no port, uses no network, no Gradle and no adb.
# Usage: OPENXR_SRC=<checkout of OpenXR-SDK release-1.1.57> lab/test.sh
# lab/tests/mutations.py shows that these tests can fail.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/common.sh"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
export PYTHONDONTWRITEBYTECODE=1 LAB_DISPLAY_RATE_HZ=90 # the 120 Hz builds below say so themselves

echo "== Contracts unchanged"
(cd "$REPO_DIR/common/lab" && shasum -a 256 -c headers.sha256)

echo "== Parts"
for sanitizer in address,undefined thread; do
  "$LAB_DIR/tests/build-parts.sh" "$OUT/lab_test" -fsanitize=$sanitizer
  "$OUT/lab_test"
done

echo "== The whole client with records"
"$LAB_DIR/tests/build-host.sh" "$OUT/records" -DOXRSYS_LAB=1
FAKE_HEADSET="$OUT/records/fake_headset" python3 "$LAB_DIR/tests/test_records.py"

echo "== The whole client with the path"
"$LAB_DIR/tests/build-host.sh" "$OUT/motion" -DOXRSYS_LAB=1 -DOXRSYS_LAB_MOTION=1
FAKE_HEADSET="$OUT/motion/fake_headset" python3 "$LAB_DIR/tests/test_motion.py"

echo "== Three tracking samples per refresh, as in the packages, in real time"
TRACKING_SAMPLES=3 "$LAB_DIR/tests/build-host.sh" "$OUT/records3" -DOXRSYS_LAB=1
TRACKING_SAMPLES=3 "$LAB_DIR/tests/build-host.sh" "$OUT/motion3" -DOXRSYS_LAB=1 -DOXRSYS_LAB_MOTION=1
FAKE_HEADSET="$OUT/motion3/fake_headset" FAKE_RECORDS="$OUT/records3/fake_headset" python3 "$LAB_DIR/tests/test_tracking.py"

echo "== Frame timing for the Mac's phase lock, with records and in the normal client"
"$LAB_DIR/tests/build-host.sh" "$OUT/normal"
FAKE_HEADSET="$OUT/records/fake_headset" FAKE_NORMAL="$OUT/normal/fake_headset" python3 "$LAB_DIR/tests/test_timing.py"

echo "== The Mac's sound, in the normal client, in real time"
FAKE_HEADSET="$OUT/normal/fake_headset" python3 "$LAB_DIR/tests/test_audio.py"

echo "== Lab options that cut the client's own work per refresh (lab-perf.txt), with records"
FAKE_HEADSET="$OUT/records/fake_headset" python3 "$LAB_DIR/tests/test_perf.py"

echo "== Lab option surface: the decoder writes into a surface swapchain (lab-perf.txt), with records"
FAKE_HEADSET="$OUT/records/fake_headset" python3 "$LAB_DIR/tests/test_surface.py"

echo "== What the headset is told that the colours mean, in the normal client and with the lab word colourspace"
FAKE_HEADSET="$OUT/records/fake_headset" FAKE_NORMAL="$OUT/normal/fake_headset" python3 "$LAB_DIR/tests/test_colour.py"

echo "== The display rate of the normal client and of both lab clients"
FAKE_HEADSET=- FAKE_NORMAL="$OUT/normal/fake_headset" FAKE_PLAIN="$OUT/records/fake_headset" \
  FAKE_MOTION="$OUT/motion/fake_headset" python3 "$LAB_DIR/tests/test_rates.py"

echo "== Lab builds for 120 Hz (LAB_DISPLAY_RATE_HZ=120), with 3 tracking samples per refresh as the packages"
LAB_DISPLAY_RATE_HZ=120 TRACKING_SAMPLES=3 "$LAB_DIR/tests/build-host.sh" "$OUT/plain120" -DOXRSYS_LAB=1
LAB_DISPLAY_RATE_HZ=120 TRACKING_SAMPLES=3 "$LAB_DIR/tests/build-host.sh" "$OUT/motion120" -DOXRSYS_LAB=1 -DOXRSYS_LAB_MOTION=1
FAKE_HEADSET="$OUT/plain120/fake_headset" FAKE_PLAIN120="$OUT/plain120/fake_headset" \
  FAKE_MOTION120="$OUT/motion120/fake_headset" FAKE_PLAIN90="$OUT/records/fake_headset" python3 "$LAB_DIR/tests/test_rate120.py"

echo "== What CMake accepts, and what is in the libraries"
"$LAB_DIR/test-build.sh"
echo "All tests passed"
