#!/bin/bash
# Build and run loadcell_test.c in the WSL of the Lume build (tools/build_wsl.sh fetched the compiler):
#     wsl -d Ubuntu -u root -e bash luckfox/test/loadcell_test.sh [other loadcell.c]
set -euo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd)
SRC=${1:-$R/firmware/components/loadcell/loadcell.c}
D=/root/lume/root
export PATH=$D/usr/bin:$PATH LD_LIBRARY_PATH=$D/usr/lib/x86_64-linux-gnu
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
C=$R/firmware/components
arm-linux-gnueabihf-gcc --sysroot="$D" -static -O1 -std=gnu17 -Wall -Wno-unused-parameter -include "$R/luckfox/port/include/lume_compat.h" \
    -I "$R/luckfox/config" -I "$R/luckfox/port/include" -I "$C/loadcell/include" -I "$C/board/include" -I "$C/machine/include" \
    "$R/luckfox/test/loadcell_test.c" "$SRC" "$R/luckfox/port/freertos_posix.c" "$R/luckfox/port/esp_timer_posix.c" \
    -lm -lpthread -o "$T/t"
timeout 60 qemu-arm "$T/t"
