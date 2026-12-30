#!/bin/bash
# Build and run clock_test.c (and files_test.c) in the WSL of the Lume build (tools/build_wsl.sh fetched the compiler):
#     wsl -d Ubuntu -u root -e bash luckfox/test/clock_test.sh
set -euo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd)
D=/root/lume/root
export PATH=$D/usr/bin:$PATH LD_LIBRARY_PATH=$D/usr/lib/x86_64-linux-gnu
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
C=$R/firmware/components
CC="arm-linux-gnueabihf-gcc --sysroot=$D -static -O1 -std=gnu17 -Wall -Wextra -Wno-unused-parameter -Wno-format-truncation
    -Wno-missing-field-initializers -U_TIME_BITS -U_FILE_OFFSET_BITS -U_FORTIFY_SOURCE"
$CC -D_GNU_SOURCE= -include "$R/luckfox/port/include/lume_compat.h" -Wl,--wrap=time,--wrap=settimeofday \
    -I "$R/luckfox/config" -I "$R/luckfox/port/include" -I "$C/board/include" -I "$C/machine/include" \
    "$R/luckfox/test/clock_test.c" "$C/machine/machine_clock.c" "$R/luckfox/port/clock_log_lume.c" \
    "$R/luckfox/port/nvs_file.c" "$R/luckfox/port/esp_misc.c" "$R/luckfox/port/freertos_posix.c" \
    "$R/luckfox/port/esp_timer_posix.c" -lm -lpthread -o "$T/clock"
mkdir "$T/data" "$T/files"
timeout 60 qemu-arm "$T/clock" "$T/data"
$CC -I "$C/result/include" -I "$C/inspect/include" "$R/luckfox/test/files_test.c" "$C/result/result_files.c" \
    "$C/result/result_csv.c" "$C/inspect/inspect_recipe.c" -lm -o "$T/files_test"
timeout 100 qemu-arm "$T/files_test" "$T/files" | tail -4
