#!/bin/bash
# Called by xlsx_test.py: build xlsx_test.c in the WSL of the Lume build and run it on the CSV files in folder $1
set -euo pipefail
R=$(cd "$(dirname "$0")/../.." && pwd)
D=/root/lume/root
export PATH=$D/usr/bin:$PATH LD_LIBRARY_PATH=$D/usr/lib/x86_64-linux-gnu
C=$R/firmware/components
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
arm-linux-gnueabihf-gcc --sysroot=$D -static -O1 -std=gnu17 -Wall -Wextra -Wno-format-truncation -U_TIME_BITS -U_FILE_OFFSET_BITS \
    -I "$C/result/include" -I "$C/inspect/include" "$R/luckfox/test/xlsx_test.c" "$C/result/result_xlsx.c" -o "$T/x"
cp "$1"/*.csv "$T/"
timeout 50 qemu-arm "$T/x" "$T"/*.csv "$T/none.csv"
timeout 50 qemu-arm "$T/x" "$T"/*.csv > /dev/null # again, over the first ones
ls "$T" | grep tmp && exit 1
cp "$T"/*.xlsx "$1/"
