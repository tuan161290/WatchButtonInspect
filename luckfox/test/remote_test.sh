#!/bin/bash
# The lock of the remote screen (hmi/hmi_remote_lume.c), tried from outside: the ARM program with a fake display and touch
# in qemu, a VNC viewer against it. In Ubuntu under WSL as root, after tools/build_wsl.sh built the same source:
#
#   remote_test.sh [part ...]     parts of remote_test.py, all at the same time (default: every one)
#
# Pictures and logs: /root/lume/remote_test. Nothing is moved: remote_fake.c prints the commands instead.
set -euo pipefail
W=$(cd "$(dirname "$0")" && pwd); T=/root/lume; O=$T/remote_test
export PATH=$T/root/usr/bin:$PATH LD_LIBRARY_PATH=$T/root/usr/lib/x86_64-linux-gnu
if [ "${1:-}" = --inner ]; then # its own network and /run
    ip link set lo up; R=$(mktemp -d /tmp/remote.XXXX); mount -t tmpfs none /run; mkdir -p $R/data
    truncate -s $((720*4*2560)) $R/fb; mkfifo $R/touch; printf remote12 > $R/data/vnc.pw
    case "$2" in idle|always) export IDLE=6000 ;; esac
    go() { # the program, then part $1 against it
    FAKE_ON=1 EHMI_FBDEV=$R/fb EHMI_TOUCH_DEV=$R/touch EHMI_ECAT_IF=lo EHMI_VNC_IF=lo EHMI_DATA=$R/data \
        qemu-arm $O/ehmi_test < /dev/null > $R/log 2>&1 &
    P=$!
    R=$R P=$P W=$W OUT=$O timeout 100 python3 -I "$W/remote_test.py" "$1" || rc=$?
    kill $P; wait $P 2>/dev/null || true
    cp $R/log $O/$1.log; }
    rc=0; go "$2"
    [ "$2" = always ] && go restarted # with the same data
    rm -rf "$R"; exit $rc
fi
mkdir -p $O; cd $T/build
ninja -t commands ehmi > $O/cmds
cc=$(grep -m1 'hmi_remote_lume.c.o -c' $O/cmds || grep -m1 'c .*hmi_remote_lume.c$' $O/cmds)
sed -e 's/__real_/trace_/g' -e 's/^#define UNLOCK_IDLE_MS .*/#define UNLOCK_IDLE_MS (uint32_t)(getenv("IDLE") ? atoi(getenv("IDLE")) : 600000)/' \
    $T/src/luckfox/hmi/hmi_remote_lume.c > $O/remote_t.c
sed 's/\r$//' "$W/remote_fake.c" > $O/fake_t.c
F=$(sed -E 's/ -o .*//; s/ -M[A-Z]+( [^ ]*\.o(\.d)?)?//g' <<< "$cc")
eval "$F -w -include stdlib.h -c $O/remote_t.c -o $O/remote_t.o"; eval "$F -w -include stdlib.h -c $O/fake_t.c -o $O/fake_t.o"
ln=$(tail -1 $O/cmds); ln=${ln/ -o ehmi / -o $O/ehmi_test }
ln=$(sed -E "s#[^ ]*hmi_remote_lume\.c\.o#$O/remote_t.o $O/fake_t.o -Wl,--wrap=ioctl -Wl,--wrap=ecat_axes_read -Wl,--wrap=inspect_view -Wl,--wrap=panel_status#" <<< "$ln")
eval "$ln"
[ $# -gt 0 ] || set -- locked unlock never relock idle always
for p; do unshare -mn --propagation private bash "$W/remote_test.sh" --inner $p > $O/$p.out 2>&1 & done
wait
cat $(for p; do echo $O/$p.out; done)
! grep -L ' ok, 0 failed$' $(for p; do echo $O/$p.out; done) | grep .
