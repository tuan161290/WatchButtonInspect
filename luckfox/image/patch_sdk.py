"""Set the Luckfox Lume SDK up for this machine: the Waveshare 5-DSI-TOUCH-B on the DSI connector, SPI1 for
the ADS1220 and UART3 and UART6 for the IO board and the QR scanner (luckfox/README.md).

    python3 patch_sdk.py <SDK>/device/config/chips/t153/configs/luckfox_lume [v1|v2]

v1 (default): 5-DSI-TOUCH-B, SKU 33898, with case 33904: HX8394.   v2: 5-DSI-TOUCH-B-V2, SKU 36610, 36694.
Both are 720 x 1280 on 2 lanes; the display driver and so the start-up sequence differ.

Changes <folder>/linux-5.10-origin/board.dts and <folder>/uboot-board.dts (the boot logo), whatever 720 x 1280
Waveshare panel they were set up for; run it again to change the version. The first run keeps each file as
*.before-watch. Sequences and timings: Raspberry Pi kernel rpi-6.18.y, panel-waveshare-dsi-v2.c (2026-10-28),
ws_panel_5_a_* (v1) and ws_panel_5_b_* (v2).
"""
import os
import re
import shutil
import sys

# (delay in ms after it, bytes)
SEQ = {
    "v1": [
        (0, "B9 FF 83 94"),
        (0, "B1 48 0A 6A 09 33 54 71 71 2E 45"),
        (0, "BA 61 03 68 6B B2 C0"),
        (0, "B2 00 80 64 0C 06 2F"),
        (0, "B4 1C 78 1C 78 1C 78 01 0C 86 75 00 3F 1C 78 1C 78 1C 78 01 0C 86"),
        (0, "D3 00 00 00 00 00 00 08 08 32 10 05 00 05 32 13 C1 00 01 32 10 08 00 00 37 03 07 07 37 05 05 37 "
            "0C 40"),
        (0, "D5 18 18 18 18 22 23 20 21 04 05 06 07 00 01 02 03 18 18 18 18 18 18 18 18 18 18 18 18 18 18 18 "
            "18 18 18 18 18 18 18 18 18 19 19 19 19"),
        (0, "D6 18 18 19 19 21 20 23 22 03 02 01 00 07 06 05 04 18 18 18 18 18 18 18 18 18 18 18 18 18 18 18 "
            "18 18 18 18 18 18 18 18 18 19 19 18 18"),
        (0, "E0 07 08 09 0D 10 14 16 13 24 36 48 4A 58 6F 76 80 97 A5 A8 B5 C6 62 63 68 6F 72 78 7F 7F 00 02 "
            "08 0D 0C 0E 0F 10 24 36 48 4A 58 6F 78 82 99 A4 A0 B1 C0 5E 5E 64 6B 6C 73 7F 7F"),
        (0, "CC 0B"),
        (0, "C0 1F 73"),
        (0, "B6 6B 6B"),
        (0, "D4 02"),
        (0, "BD 01"),
        (0, "B1 00"),
        (0, "BD 00"),
        (0, "BF 40 81 50 00 1A FC 01"),
        (200, "11"),
        (0, "B2 00 80 64 0C 06 2F 00 00 00 00 C0 18"),
        (80, "29"),
    ],
    "v2": [(120, "11"), (30, "29")],
}
# clock, h: front porch, sync, back porch, v: the same
TIMING = {"v1": (70000000, 40, 30, 20, 30, 10, 4), "v2": (70000000, 80, 10, 30, 6, 6, 12)}


def sequence(ver):
    """Allwinner's panel-init-sequence: type (05 no parameter, 15 one, 39 a long write), delay, length, bytes."""
    rows = []
    for delay, text in SEQ[ver]:
        b = text.split()
        typ = "05" if len(b) == 1 else "15" if len(b) == 2 else "39"
        rows.append("            %s %02X %02X %s" % (typ, delay, len(b), " ".join(b)))
    return "panel-init-sequence = [\n" + "\n".join(rows) + "\n         ];"


def timing(ver):
    clk, hfp, hs, hbp, vfp, vs, vbp = TIMING[ver]
    rows = [("clock-frequency", clk), ("hback-porch", hbp), ("hactive", 720), ("hfront-porch", hfp),
            ("hsync-len", hs), ("vback-porch", vbp), ("vactive", 1280), ("vfront-porch", vfp), ("vsync-len", vs)]
    return "timing0: timing0 {\n" + "".join("               %s = <%d>;\n" % r for r in rows) + "            };"


def sub1(pat, rep, s, flags=re.S):
    out, n = re.subn(pat, lambda m: rep, s, count=1, flags=flags)
    if n != 1:
        sys.exit("not found: " + pat)
    return out


def block(s, head):
    """Start and end of the node whose line begins with `head` (nested braces counted)."""
    m = re.search(r"^[ \t]*" + re.escape(head) + r"[^\n]*\{", s, re.M)
    if not m:
        sys.exit("node not found: " + head)
    depth, i = 1, m.end()
    while depth:
        depth += {"{": 1, "}": -1}.get(s[i], 0)
        i += 1
    return m.start(), i


def edit(s, head, fn):
    a, b = block(s, head)
    return s[:a] + fn(s[a:b]) + s[b:]


def panel(ver):
    def fn(n):
        n = sub1(r"dsi,flags = <[^;]*;", "dsi,flags = <0xa01>;", n)
        n = sub1(r"dsi,lanes = <\d+>;", "dsi,lanes = <2>;", n)
        n = re.sub(r"/\*[^\n]*panel-waveshare-dsi-v2\.c[^\n]*\*/\n\s*", "", n)
        n = sub1(r"panel-init-sequence = \[.*?\];",
                 "/* 5-DSI-TOUCH-B %s, Raspberry Pi driver panel-waveshare-dsi-v2.c */\n         " % ver.upper() +
                 sequence(ver), n)
        return sub1(r"timing0: timing0 \{.*?\};", timing(ver), n)
    return fn


def status(n, value="okay"):
    i = n.index("status =")  # the node's own, before any child's
    return n[:i] + sub1(r'status = "\w+";', 'status = "%s";' % value, n[i:])


def save(path, s):
    if not os.path.exists(path + ".before-watch"):
        shutil.copy2(path, path + ".before-watch")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(s)
    print("patched", path)


def main():
    base = sys.argv[1]
    ver = sys.argv[2] if len(sys.argv) > 2 else "v1"
    if ver not in SEQ:
        sys.exit(__doc__)
    kernel, uboot = base + "/linux-5.10-origin/board.dts", base + "/uboot-board.dts"

    def read(p):
        s = open(p, encoding="utf-8").read()
        s = edit(s, "panel_0: panel_0@0", panel(ver))
        return re.sub(r"/\* -+ [^\n]*dsi-touch[^\n]* -+ \*/",
                      "/* --------------- 5-dsi-touch-b %s (720x1280, 2 lanes) --------------- */" % ver, s, count=1)

    s = read(kernel)
    for n in ("&uart3", "&uart6", "&spi1"):
        s = edit(s, n + " ", status)
    s = edit(s, "&uart5 ", lambda t: status(t, "disabled"))  # not used; an earlier version of this script set it
    # UART6 on header pins 12 (TX) and 16 (RX); Luckfox's file has RX on pin 26 (PA15)
    for n in ("uart6_pins_active: ", "uart6_pins_sleep: "):
        s = edit(s, n, lambda t: sub1(r'(?:[ \t]*// pins = [^\n]*\n)?[ \t]*pins = "PC6", "\w+";',
                                      '\t\tpins = "PC6", "PC7";', t))
    # Pull-ups: an RX line with nothing connected must idle high
    for n in ("uart3_pins_active: ", "uart6_pins_active: "):
        s = edit(s, n, lambda t: t if "bias-pull-up" in t else
                 sub1(r'(function = "uart\d";)', re.search(r'function = "uart\d";', t).group(0) + "\n\t\tbias-pull-up;", t))
    # The Pi overlay mirrors no touch axis for the 5" (unlike the 9")
    s = edit(s, "gt9xx ", lambda t: sub1(r"goodix,revert_x = <\d+>;[^\n]*", "goodix,revert_x = <0>;", sub1(
        r"touchscreen-size-x = <\d+>;", "touchscreen-size-x = <720>;", sub1(
            r"touchscreen-size-y = <\d+>;", "touchscreen-size-y = <1280>;", t))))
    save(kernel, s)
    save(uboot, read(uboot))


main()
