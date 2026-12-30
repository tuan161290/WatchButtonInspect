#!/bin/bash
# port/label_copy_lume.c against a text that changes while it is drawn: the ARM LVGL of the last build, in qemu.
# In Ubuntu under WSL as root, after tools/build_wsl.sh. Without the copy the test must get stuck, with it it must end.
set -euo pipefail
W=$(cd "$(dirname "$0")" && pwd); T=/root/lume; O=$T/label_test
export PATH=$T/root/usr/bin:$PATH LD_LIBRARY_PATH=$T/root/usr/lib/x86_64-linux-gnu
mkdir -p $O; cd $T/build
ninja -t commands ehmi > $O/cmds; cc=$(grep -m1 'hmi_remote_lume.c.o -c' $O/cmds || grep -m1 'c .*hmi_remote_lume.c$' $O/cmds)
F=$(sed -E 's/ -o .*//; s/ -M[A-Z]+( [^ ]*\.o(\.d)?)?//g' <<< "$cc")
lib=$(find $T/build -name liblvgl.a | head -1)
sed 's/\r$//' "$W/label_test.c" > $O/t.c; sed 's/\r$//' "$W/../port/label_copy_lume.c" > $O/c.c
eval "$F -w -c $O/t.c -o $O/t.o"; eval "$F -w -c $O/c.c -o $O/c.o"
L="arm-linux-gnueabihf-gcc -static -mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard -Wl,--wrap=lv_text_get_size_attributes -Wl,--wrap=lv_text_get_next_line"
$L -o $O/without $O/t.o $lib -lm -lpthread
$L -Wl,--wrap=lv_draw_label -o $O/with $O/t.o $O/c.o $lib -lm -lpthread
(rc=0; timeout 40 qemu-arm $O/without 1000 > $O/without.out 2>&1 || rc=$?; echo "exit $rc" >> $O/without.out) &
(rc=0; timeout 40 qemu-arm $O/with 1000 > $O/with.out 2>&1 || rc=$?; echo "exit $rc" >> $O/with.out) &
wait || true
echo "without the copy: $(tr '\n' ' ' < $O/without.out)"; echo "with the copy:    $(tr '\n' ' ' < $O/with.out)"
grep -q 'exit 2' $O/without.out && grep -q 'exit 0' $O/with.out && echo "label test: ok" || { echo "label test: FAILED"; exit 1; }
