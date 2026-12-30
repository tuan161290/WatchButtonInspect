#!/bin/bash
# Build `ehmi` for the Luckfox Lume inside the SDK container (Ubuntu 22.04, luckfox/README.md).
#
#   tools/build_in_container.sh [source root] [build folder]
#
# source root: the repo copy holding luckfox/ and firmware/ (default: two levels above this script);
# LVGL 9.6 is taken from firmware/managed_components/lvgl__lvgl, or LVGL_DIR.
# The compiler is the SDK's Buildroot toolchain: LUME_CROSS, or found under LUME_SDK (default
# /work/Lume-sdk). EHMI_VERSION names the build on the About page. Output: <build folder>/ehmi (default /work/phone-build/ehmi).
set -euo pipefail

SRC=${1:-$(cd "$(dirname "$0")/../.." && pwd)}
BUILD=${2:-/work/phone-build}
LUME_SDK=${LUME_SDK:-/work/Lume-sdk}
LVGL_DIR=${LVGL_DIR:-$SRC/firmware/managed_components/lvgl__lvgl}

if [ -z "${LUME_CROSS:-}" ]; then
    # Buildroot's external or internal toolchain: the first arm*-linux-gnueabihf-gcc under the SDK
    gcc_path=$(find "$LUME_SDK" -path '*/bin/arm*-linux-gnueabihf-gcc' -type f -o \
                                -path '*/bin/arm*-linux-gnueabihf-gcc' -type l 2>/dev/null | sort | head -n1)
    if [ -z "$gcc_path" ]; then
        echo "No arm*-linux-gnueabihf-gcc under $LUME_SDK: set LUME_CROSS" >&2
        exit 1
    fi
    LUME_CROSS=${gcc_path%gcc}
fi
if [ -z "${LUME_SYSROOT:-}" ]; then
    LUME_SYSROOT=$("${LUME_CROSS}gcc" -print-sysroot 2>/dev/null || true)
fi
export LUME_CROSS LUME_SYSROOT
echo "compiler: ${LUME_CROSS}gcc ($("${LUME_CROSS}gcc" -dumpversion)), sysroot: ${LUME_SYSROOT:-default}"

if ! command -v cmake >/dev/null; then
    # Buildroot builds its own host cmake; use it if the container has none
    host_cmake=$(find "$LUME_SDK" -path '*/host/bin/cmake' -type f 2>/dev/null | head -n1)
    [ -n "$host_cmake" ] || { echo "cmake missing: apt-get install cmake ninja-build" >&2; exit 1; }
    PATH=$(dirname "$host_cmake"):$PATH
fi
GEN=Ninja
command -v ninja >/dev/null || GEN="Unix Makefiles"
cmake -S "$SRC/luckfox" -B "$BUILD" -G "$GEN" \
      -DCMAKE_TOOLCHAIN_FILE="$SRC/luckfox/cmake/lume-toolchain.cmake" \
      -DLUME_CROSS="$LUME_CROSS" -DLUME_SYSROOT="$LUME_SYSROOT" -DLVGL_DIR="$LVGL_DIR" \
      -DEHMI_VERSION="${EHMI_VERSION:-}"
if ! cmake --build "$BUILD" -j"$(nproc)"; then
    # again without -j and keep going, so the log lists every file that fails
    cmake --build "$BUILD" -- -k 2>&1 | grep -E 'error|warning: implicit' >&2 || true
    exit 1
fi
"${LUME_CROSS}strip" -o "$BUILD/ehmi.stripped" "$BUILD/ehmi"
ls -l "$BUILD/ehmi" "$BUILD/ehmi.stripped"
