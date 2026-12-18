#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# Builds one lab package without downloads: lab/build.sh motion|plain|normal [more Gradle options]
# LAB_DISPLAY_RATE_HZ=120: a lab package that asks for 120 Hz at the start, in app/build/lab/<mode>-120hz.
#   motion  records and path    net.demonixis.oxrsys.android.labdev
#   plain   records, no path    net.demonixis.oxrsys.android.labdevplain
#   normal  the normal app, only to compare with
# Needs OPENXR_SRC (checkout of OpenXR-SDK release-1.1.57). LAB_JAVA_HOME: the only Java that may run.
#
# Gradle opens a UDP port on all interfaces. So the macOS firewall must block incoming connections for that Java, and
# every open port of the build is written to a file. The build stops if another program of the build opens one that is
# not limited to this Mac, or if another Java runs.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/common.sh"
MODE="${1:-}"
case "$MODE" in
  motion) SWITCHES=(-PoxrsysLab=true -PoxrsysLabMotion=true -PoxrsysAndroidDisplayRefreshRateHz=$LAB_DISPLAY_RATE_HZ)
    ID=$STOCK_ID.labdev NAME="OXRSys LAB MOTION" ;;
  plain) SWITCHES=(-PoxrsysLab=true -PoxrsysAndroidDisplayRefreshRateHz=$LAB_DISPLAY_RATE_HZ) ID=$STOCK_ID.labdevplain NAME="OXRSys Lab $(sed -n 's/^OXRSYS_VERSION *= *//p' "$REPO_DIR/config/OXRSysVersion.xcconfig")" ;;
  normal) SWITCHES=() ID=$STOCK_ID NAME="" ;;
  *) sed -n '3,13p' "$0"; exit 2 ;;
esac
UNITY_JAVA=/Applications/Unity/Hub/Editor/6000.3.30f1/PlaybackEngines/AndroidPlayer/OpenJDK
export JAVA_HOME="${LAB_JAVA_HOME:-$UNITY_JAVA}" ANDROID_HOME="$SDK"
JAVA="$JAVA_HOME/bin/java"
VERSION="$(sed -n 's/^JAVA_RUNTIME_VERSION="\(.*\)"/\1/p' "$JAVA_HOME/release")"
BLOCKED="$(/usr/libexec/ApplicationFirewall/socketfilterfw --getappblocked "$JAVA")"
echo "$BLOCKED"
grep -q "is blocked" <<<"$BLOCKED" || { echo "ERROR: the firewall does not block this Java, nothing was started"; exit 1; }

OUT="$CLIENT_DIR/app/build/lab/$MODE"
[ "$MODE" = normal ] || [ "$LAB_DISPLAY_RATE_HZ" = 90 ] || OUT="$OUT-${LAB_DISPLAY_RATE_HZ}hz"
mkdir -p "$OUT"
MARK="oxrsys-lab-build-$$"
LISTENERS="$OUT/listeners.txt"
: >"$LISTENERS"

# Our processes: everything with the mark in its arguments, and all their children.
ours() {
  ps -axo pid=,ppid=,command= | awk -v mark="$MARK" -v root="$GRADLE" '
    { parent[$1] = $2; if (index($0, mark) || $1 == root) mine[$1] = 1 }
    END { do { again = 0; for (p in parent) if (!(p in mine) && (parent[p] in mine)) { mine[p] = 1; again = 1 } } while (again)
          for (p in mine) if (p in parent) print p }'
}
stop() { echo "STOP: $1"; kill $(ours) 2>/dev/null || true; wait "$GRADLE" 2>/dev/null || true; exit 1; }

cd "$CLIENT_DIR"
sh ./gradlew --no-daemon --offline --console=plain -Dorg.gradle.java.home="$JAVA_HOME" \
  -Dorg.gradle.jvmargs="-Xmx2g -D$MARK=1" -Porg.gradle.java.installations.auto-detect=false \
  -Porg.gradle.java.installations.auto-download=false -Porg.gradle.java.installations.paths="$JAVA_HOME" \
  -Pkotlin.compiler.execution.strategy=in-process -Pandroid.builder.sdkDownload=false \
  -PoxrsysOpenXrSource="$OPENXR_SRC" ${SWITCHES[@]+"${SWITCHES[@]}"} "${@:2}" assembleOptimizedRelease >"$OUT/gradle.log" 2>&1 &
GRADLE=$!
trap 'kill $(ours) 2>/dev/null || true' INT TERM
while kill -0 "$GRADLE" 2>/dev/null; do
  PIDS="$(ours | paste -sd, -)"
  if [ -n "$PIDS" ]; then
    OTHER_JAVA="$(ps -o comm= -p "$PIDS" | grep '/java$' | grep -vxF "$JAVA" || true)"
    [ -z "$OTHER_JAVA" ] || stop "another Java runs: $OTHER_JAVA"
    # p pid, c command, n address; TCP only when it listens, UDP always
    OPEN="$( { lsof -nP -a -p "$PIDS" -iTCP -sTCP:LISTEN -Fpcn; lsof -nP -a -p "$PIDS" -iUDP -Fpcn; } 2>/dev/null \
      | awk '/^p/{p=substr($0,2)} /^c/{c=substr($0,2)} /^n/{print p, c, substr($0,2)}' | sort -u || true)"
    while read -r pid command address; do
      [ -n "$pid" ] || continue
      program="$(ps -o comm= -p "$pid" || true)"
      echo "$(date +%T) $pid ${program:-$command} $address" >>"$LISTENERS"
      case "$address" in 127.0.0.1:* | "[::1]:"*) continue ;; esac
      [ -z "$program" ] || [ "$program" = "$JAVA" ] || stop "$program has opened $address"
    done <<<"$OPEN"
  fi
  sleep 2
done
wait "$GRADLE" || { tail -40 "$OUT/gradle.log"; echo "ERROR: Gradle failed, see $OUT/gradle.log"; exit 1; }

# The display rate that the native code of this package asks for at the start: from the CMake cache of the build
# whose library is in the package (same ELF build ID). The newest cache need not be it: Gradle leaves an up-to-date
# build of another rate untouched.
build_id() { { "$NDK_BIN/llvm-readelf" -n "$1" 2>/dev/null || true; } | sed -n 's/.*Build ID: //p'; }
PACKAGED_SO="$OUT/packaged-liboxrsys_android.so"
unzip -p "$CLIENT_DIR/app/build/outputs/apk/optimizedRelease/app-optimizedRelease.apk" lib/arm64-v8a/liboxrsys_android.so \
  >"$PACKAGED_SO" || true
PACKAGED_ID="$(build_id "$PACKAGED_SO")"
rm -f "$PACKAGED_SO"
[ -n "$PACKAGED_ID" ] || { echo "FAIL the package has no native library with a build ID"; exit 1; }
CACHE=""
for SO in "$CLIENT_DIR"/app/build/intermediates/cxx/*/*/obj/arm64-v8a/liboxrsys_android.so; do
  [ "$(build_id "$SO")" = "$PACKAGED_ID" ] || continue
  HASH="$(basename "$(dirname "$(dirname "$(dirname "$SO")")")")"
  CACHE="$(ls "$CLIENT_DIR"/app/.cxx/*/"$HASH"/arm64-v8a/CMakeCache.txt 2>/dev/null || true)"
done
[ -n "$CACHE" ] || { echo "FAIL the native build of the package is not found"; exit 1; }
grep -q "^OXRSYS_ANDROID_APP_ID:STRING=$ID\$" "$CACHE" || { echo "FAIL the package's native build is not for $ID"; exit 1; }
RATE="$(sed -n 's/^OXRSYS_PREFERRED_DISPLAY_REFRESH_RATE_HZ:STRING=//p' "$CACHE")"
WANT=72; [ "$MODE" = normal ] || WANT=$LAB_DISPLAY_RATE_HZ
[ "$RATE" = "$WANT" ] || { echo "FAIL the package asks for $RATE Hz at the start, not $WANT Hz"; exit 1; }
echo "ok   asks for $RATE Hz at the start"
APK="$OUT/oxrsys-develop-lab-$MODE.apk"
cp "$CLIENT_DIR/app/build/outputs/apk/optimizedRelease/app-optimizedRelease.apk" "$APK"
echo "Ports seen:"; cut -d' ' -f3- "$LISTENERS" | sort | uniq -c
if [ "$MODE" != normal ]; then
  NORMAL="$CLIENT_DIR/app/build/lab/normal/oxrsys-develop-lab-normal.apk"
  [ -f "$NORMAL" ] || NORMAL=""
  "$LAB_DIR/check-apk.sh" "$APK" "$ID" "$NAME" $NORMAL
  PATH_TEXT="$(unzip -p "$APK" lib/arm64-v8a/liboxrsys_android.so | "$NDK_BIN/llvm-strings" -a - | grep -c '^standard-v1$' || true)"
  [ "$PATH_TEXT" -gt 0 ] && HAS=motion || HAS=plain
  [ "$HAS" = "$MODE" ] || { echo "FAIL the package is not what was asked for: $HAS"; exit 1; }
  echo "ok   path in the package: $([ $HAS = motion ] && echo yes || echo no)"
fi
echo "java     $VERSION ($JAVA)"
echo "commit   $(git -C "$REPO_DIR" rev-parse HEAD)$([ -z "$(git -C "$REPO_DIR" status --porcelain)" ] || echo ' with local changes')"
echo "sha256   $(shasum -a 256 "$APK")"
