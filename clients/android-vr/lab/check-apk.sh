#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# check-apk.sh LAB.apk ID NAME [NORMAL.apk]: reads id, name and the tracking lines from a package. With a second package it
# also proves that the two manifests differ in nothing but id, name and that a lab package does not require head tracking.
set -euo pipefail
AAPT="$(ls "${ANDROID_HOME:-$HOME/Library/Android/sdk}"/build-tools/*/aapt2 | tail -1)"
APK="$1" ID="$2" NAME="$3"
fail() { echo "FAIL $*"; exit 1; }
BADGING="$("$AAPT" dump badging "$APK")"
TREE="$("$AAPT" dump xmltree --file AndroidManifest.xml "$APK")"
grep -q "^package: name='$ID' " <<<"$BADGING" || fail "id: $(head -1 <<<"$BADGING")"
grep -q "^application-label:'$NAME'$" <<<"$BADGING" || fail "name: $(grep '^application-label:' <<<"$BADGING")"
grep -q "^uses-permission: name='com.oculus.permission.HAND_TRACKING'" <<<"$BADGING" || fail "hand tracking permission"
grep -q "uses-feature-not-required: name='oculus.software.handtracking'" <<<"$BADGING" || fail "hand tracking is not optional"
grep -q "uses-feature-not-required: name='android.hardware.vr.headtracking'" <<<"$BADGING" || fail "head tracking is required"
! grep -q "^application-debuggable" <<<"$BADGING" || fail "debuggable: not the optimised build type"
echo "ok   $ID, '$NAME', head and hand tracking optional, not debuggable"
if [ $# -gt 3 ]; then
  strip() { "$AAPT" dump xmltree --file AndroidManifest.xml "$1" | sed -E 's/\(line=[0-9]+\)//; s/ \(Raw: .*\)//'; }
  CHANGED="$(diff <(strip "$4") <(strip "$APK") | grep '^[<>]' || true)"
  echo "$CHANGED"
  [ -z "$(grep -vE ' package=|:label\(|:required\(' <<<"$CHANGED")" ] || fail "the manifests differ in more than id, name and head tracking"
  [ "$(grep -c ':required(' <<<"$CHANGED")" = 2 ] || fail "more than one feature is required in one manifest only"
  echo "ok   only id, name and the required head tracking differ"
fi
