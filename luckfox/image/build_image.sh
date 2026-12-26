#!/bin/bash
# Build the Luckfox Lume image of this machine inside the SDK container, as the SDK's user (not root):
#
#   image/build_image.sh <SDK folder> <ehmi, stripped> [v1|v2]
#
# v1: 5-DSI-TOUCH-B (SKU 33898, 33904), v2: 5-DSI-TOUCH-B-V2 (patch_sdk.py). Changes the SDK it is given: keep
# another copy for other machines. Result: <SDK>/out/t153_linux_luckfox_lume_uart0.img (on-board NAND) and
# ..._sdboot.img (microSD); the log goes to <SDK>/../build.log.
set -euo pipefail
SDK=$(cd "$1" && pwd)
APP=$2
HERE=$(cd "$(dirname "$0")" && pwd)
OVERLAY=$SDK/target/t153/buildroot/luckfox_lume/overlay
TARGET=$SDK/out/t153/luckfox_lume/buildroot/buildroot/target # what an earlier build installed stays in here

python3 "$HERE/patch_sdk.py" "$SDK/device/config/chips/t153/configs/luckfox_lume" "${3:-v1}"

# The Luckfox demo draws on the same screen.
rm -f "$OVERLAY"/etc/init.d/S71lvgl_launcher "$OVERLAY"/usr/bin/luckfox_lvgl_demo \
      "$TARGET"/etc/init.d/S71lvgl_launcher "$TARGET"/usr/bin/luckfox_lvgl_demo
install -D -m 755 "$APP" "$OVERLAY/opt/ehmi/ehmi"
install -D -m 755 "$HERE/../rootfs/S90ehmi" "$OVERLAY/etc/init.d/S90ehmi"
install -D -m 755 "$HERE/../rootfs/ehmi-cmd" "$OVERLAY/usr/bin/ehmi-cmd"

# eth1 is the EtherCAT port: no DHCP, ARP or IPv6 frames of dhcpcd between the drives' frames.
CONF=$OVERLAY/etc/dhcpcd.conf
[ -f "$CONF" ] || cp "$(ls "$SDK"/buildroot/buildroot-*/package/dhcpcd/dhcpcd.conf "$TARGET/etc/dhcpcd.conf" 2>/dev/null | tail -n1)" "$CONF"
grep -q '^denyinterfaces eth1' "$CONF" || printf '\n# EtherCAT port (S90ehmi)\ndenyinterfaces eth1\n' >> "$CONF"

cd "$SDK"
./build.sh > ../build.log 2>&1 || { tail -n 40 ../build.log; exit 1; }
ls -l out/*.img
sha256sum out/*.img
