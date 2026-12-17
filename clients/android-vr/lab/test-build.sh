#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# Checks what CMake accepts and refuses for lab builds. No Gradle, no network, no headset.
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
accepts lab-build -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID.labdev
refuses lab-with-normal-id "needs a lab application id" -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID
refuses lab-without-id "needs a lab application id" -DOXRSYS_LAB=ON
refuses lab-not-optimised "does not optimise" -DOXRSYS_LAB=ON -DOXRSYS_ANDROID_APP_ID=$STOCK_ID.labdev \
  -DOXRSYS_ANDROID_BUILD_PROFILE=ReleaseStable
