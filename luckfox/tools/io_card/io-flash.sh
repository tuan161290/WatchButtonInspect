#!/bin/sh
# On the T153: read or program the IO card's STM32F100 without an ST-LINK (README.md in this folder).
#   io-flash.sh probe              identify the chip, change nothing
#   io-flash.sh backup <file>      save its 64 KB flash
#   io-flash.sh write <file.bin>   erase, program, verify, start (take a backup first)
# The HMI is stopped and UART3 given up meanwhile; both come back at the end, also after an error.
cd "$(dirname "$0")" || exit 1
TTY=/sys/class/tty/ttyAS3/device
DRV=$(readlink -f $TTY/driver); DEV=$(basename "$(readlink -f $TTY)")
case "$1" in
    probe) CMD="flash probe 0; stm32f1x options_read 0" ;;
    backup) [ -n "$2" ] || { echo "backup <file>"; exit 1; }
        CMD="flash probe 0; dump_image $2 0x08000000 0x10000" ;;
    write) [ -s "$2" ] || { echo "no file $2"; exit 1; }
        CMD="flash write_image erase $2 0x08000000 bin; verify_image $2 0x08000000 bin; reset run" ;;
    *) sed -n 2,6p "$0"; exit 1 ;;
esac
[ -n "$DEV" ] && [ -d "$DRV" ] || { echo "UART3 driver not found"; exit 1; }
back() {
    [ -e "$DRV/$DEV" ] || echo "$DEV" > "$DRV/bind"
    /etc/init.d/S90ehmi start
}
trap back EXIT
trap 'exit 130' INT TERM HUP
/etc/init.d/S90ehmi stop
echo "$DEV" > "$DRV/unbind" || exit 1
./openocd -s tcl -f t153-swd.cfg -c "init; halt; $CMD; shutdown"
rc=$?
[ $rc = 0 ] && echo "io-flash: $1 OK" || echo "io-flash: $1 FAILED ($rc)"
exit $rc
