#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# Checks what CMake accepts and refuses for lab builds, and that only the build with the path contains it.
# No Gradle, no network, no headset.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/common.sh"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

accepts() { native_configure "$OUT/$1" "${@:2}" >"$OUT/log" 2>&1 || { cat "$OUT/log"; echo "FAIL $1"; exit 1; }; echo "ok   $1"; }
refuses() {  # NAME "TEXT OF THE MESSAGE" ARGS
  if native_configure "$OUT/$1" "${@:3}" >"$OUT/log" 2>&1; then echo "FAIL $1: was accepted"; exit 1; fi
  tr -s ' \n' ' ' <"$OUT/log" | grep -qF "$2" || { cat "$OUT/log"; echo "FAIL $1: refused for another reason"; exit 1; }
  echo "ok   $1"
}
accepts normal-build -DOXRSYS_ANDROID_APP_ID=$STOCK_ID
accepts plain-lab-build -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID.labdevplain
accepts motion-build -DOXRSYS_LAB=ON -DOXRSYS_LAB_MOTION=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID.labdev
refuses path-without-lab "OXRSYS_LAB_MOTION needs OXRSYS_LAB" -DOXRSYS_LAB_MOTION=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID
refuses path-with-normal-id "needs a lab application id" -DOXRSYS_LAB=ON -DOXRSYS_LAB_MOTION=ON \
  -DOXRSYS_ANDROID_APP_ID=$STOCK_ID
refuses lab-with-normal-id "needs a lab application id" -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID
refuses lab-without-id "needs a lab application id" -DOXRSYS_LAB=ON
refuses lab-not-optimised "does not optimise" -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID.labdev \
  -DOXRSYS_ANDROID_BUILD_PROFILE=ReleaseStable

# The path's name, hash and log text, and its functions. Before the library is stripped, so that nothing can hide.
for build in normal-build plain-lab-build motion-build; do
  "$CMAKE" --build "$OUT/$build" >"$OUT/log" 2>&1 || { cat "$OUT/log"; echo "FAIL $build does not build"; exit 1; }
done
path_parts() {
  local library="$OUT/$1/liboxrsys_android.so"
  { "$NDK_BIN/llvm-nm" -C "$library"; "$NDK_BIN/llvm-strings" -a "$library"; } \
    | grep -cE 'lab::(Injector|PlayablePath|PathIsExact|Rebase|InjectedEye|SubmittedPose|standard_v1::(detail|Evaluate|Digest))|^standard-v1|3bd6fa6e570edeac|LAB path starts' || true
}
[ "$("$NDK_BIN/llvm-strings" -a "$OUT/normal-build/liboxrsys_android.so" | grep -c 'LAB decoder' || true)" = 0 ] \
  || { echo "FAIL the normal build describes the decoder"; exit 1; }
echo "ok   the normal build does not describe the decoder"
for build in normal-build plain-lab-build; do
  [ "$(path_parts $build)" = 0 ] || { echo "FAIL $build contains the path"; exit 1; }
  echo "ok   no path in $build"
done
[ "$(path_parts motion-build)" -ge 5 ] || { echo "FAIL the search does not find the path in motion-build"; exit 1; }
echo "ok   path found in motion-build"
