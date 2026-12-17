#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# build-parts.sh PROGRAM [compiler options]: builds lab_test. SOURCES: see build-host.sh.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/../common.sh"
PROGRAM="$1"; shift
SOURCES="${SOURCES:-$CPP_DIR}"
mkdir -p "$PROGRAM.include/android"
echo '#define OXRSYS_LAB_COMMIT "test"' >"$PROGRAM.include/LabCommit.h"
cp "$NDK/toolchains/llvm/prebuilt/darwin-x86_64/sysroot/usr/include/android/log.h" "$PROGRAM.include/android/"
clang++ -std=c++20 -O1 -g -Wall -Wextra -Wpedantic -Werror -include "$LAB_DIR/tests/android_shim.h" \
  -I"$SOURCES" -I"$REPO_DIR/common" -isystem "$PROGRAM.include" -DOXRSYS_LAB_MOTION=1 -DOXRSYS_ANDROID_APP_ID='"test"' \
  -DOXRSYS_LAB_WRITE_PERIOD_MS=10 "$@" "$LAB_DIR/tests/lab_test.cpp" "$SOURCES"/Lab*.cpp -o "$PROGRAM"
