# SPDX-License-Identifier: MPL-2.0
# Shared by the scripts in this folder.
LAB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CLIENT_DIR="$(dirname "$LAB_DIR")"
CPP_DIR="$CLIENT_DIR/app/src/main/cpp"
REPO_DIR="$(cd "$CLIENT_DIR/../.." && pwd)"
SDK="${ANDROID_HOME:-$HOME/Library/Android/sdk}"
NDK="${ANDROID_NDK:-$SDK/ndk/28.2.13676358}"
NDK_BIN="$NDK/toolchains/llvm/prebuilt/darwin-x86_64/bin"
CMAKE="$SDK/cmake/3.22.1/bin/cmake"
STOCK_ID=net.demonixis.oxrsys.android
# What lab builds ask for at the start: 90 as in app/build.gradle.kts, or 120 (LAB_DISPLAY_RATE_HZ=120 lab/build.sh ...).
# The Mac's announce (refresh_rate_hz of its settings file) decides once connected; the start rate only spares the switch.
LAB_DISPLAY_RATE_HZ="${LAB_DISPLAY_RATE_HZ:-90}"
case "$LAB_DISPLAY_RATE_HZ" in 90 | 120) ;; *) echo "ERROR: LAB_DISPLAY_RATE_HZ must be 90 or 120" >&2; exit 1 ;; esac
[ -d "${OPENXR_SRC:-}/include/openxr" ] \
  || { echo "ERROR: set OPENXR_SRC to a checkout of OpenXR-SDK release-1.1.57" >&2; exit 1; }

# native_configure BUILD_FOLDER [-D...]: the CMake part of the Gradle build, without Gradle and without downloads.
native_configure() {
  local out="$1"; shift
  "$CMAKE" -S "$CPP_DIR" -B "$out" -G Ninja -DCMAKE_MAKE_PROGRAM="$SDK/cmake/3.22.1/bin/ninja" \
    -DCMAKE_TOOLCHAIN_FILE="$NDK/build/cmake/android.toolchain.cmake" -DANDROID_NDK="$NDK" -DANDROID_ABI=arm64-v8a \
    -DANDROID_PLATFORM=android-29 -DANDROID_STL=c++_shared -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DFETCHCONTENT_FULLY_DISCONNECTED=ON \
    -DFETCHCONTENT_SOURCE_DIR_OPENXR="$OPENXR_SRC" -DOXRSYS_ANDROID_BUILD_PROFILE=OptimizedRelease "$@"
}
