#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# build-host.sh OUT_FOLDER [compiler options]: builds fake_headset, the Quest client for this Mac. See fake_headset.cpp.
# SOURCES=folder takes the client's sources from a changed copy (used to show that the tests can fail).
# TRACKING_SAMPLES: tracking samples per refresh (the packages send 3). 1 by default: the tests that expect one sample per
# refresh, sent by the frame loop, stay exact; test_tracking.py builds with 3.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/../common.sh"
OUT="$1"; shift
SOURCES="${SOURCES:-$CPP_DIR}"
mkdir -p "$OUT/ndk" "$OUT/gen"
NDK_INCLUDE="$NDK/toolchains/llvm/prebuilt/darwin-x86_64/sysroot/usr/include"
cp -R "$NDK_INCLUDE"/{aaudio,android,media,EGL,GLES2,GLES3,KHR,jni.h} "$OUT/ndk/"
printf '#define OXRSYS_LAB_COMMIT "0123456789012345678901234567890123456789"\n' >"$OUT/gen/LabCommit.h"
FILES=(main XrApp QuestAudioBuffer QuestAudioPlayer QuestFrameReassembler NetworkReceiver VideoDecoder TrackingSender UsbNetworkLink QuestPassthroughAlphaPolicy QuestShellInteraction)
for file in "$SOURCES"/Lab*.cpp; do
  [ -e "$file" ] && [ "$(basename "$file")" != LabMotion.cpp ] && FILES+=("$(basename "$file" .cpp)")
done
case " $* " in *" -DOXRSYS_LAB_MOTION=1 "*) FILES+=(LabMotion) ;; esac
RATE=72 # as the packages: lab builds start at another rate
case " $* " in *" -DOXRSYS_LAB=1 "*) RATE=$LAB_DISPLAY_RATE_HZ ;; esac
pids=()
for file in "${FILES[@]}" fake_headset; do
  path="$SOURCES/$file.cpp"; [ $file = fake_headset ] && path="$LAB_DIR/tests/fake_headset.cpp"
  clang++ -std=c++20 -O1 -g -w -include "$LAB_DIR/tests/android_shim.h" -I"$SOURCES" -I"$REPO_DIR/common" \
    -I"$OUT/gen" -I"$OPENXR_SRC/include" -I"$OUT/ndk" -I"$LAB_DIR/tests/shim" -I"$NDK/sources/android/native_app_glue" \
    -DXR_USE_PLATFORM_ANDROID -DXR_USE_GRAPHICS_API_OPENGL_ES -DXR_USE_TIMESPEC -DOXRSYS_LAB_WRITE_PERIOD_MS=10 -DOXRSYS_BUILD=1 \
    -DOXRSYS_PREFERRED_DISPLAY_REFRESH_RATE_HZ=$RATE -DOXRSYS_ANDROID_APP_ID="\"$STOCK_ID.labtest\"" \
    -DOXRSYS_TRACKING_SAMPLES_PER_REFRESH=${TRACKING_SAMPLES:-1} "$@" \
    -c "$path" -o "$OUT/$file.o" &
  pids+=($!)
  # At most LAB_JOBS (4) compilers at once.
  if [ ${#pids[@]} -ge "${LAB_JOBS:-4}" ]; then wait "${pids[0]}"; pids=("${pids[@]:1}"); fi
done
for pid in "${pids[@]}"; do wait "$pid"; done
clang++ "$@" $(printf "$OUT/%s.o " "${FILES[@]}") "$OUT/fake_headset.o" -o "$OUT/fake_headset"
