"""Make the font files of the HMI (components/hmi/fonts) and the icon code points header.

    python make_fonts.py FLUENT_DIR OPENSANS_DIR
    python make_fonts.py - ../../components/hmi/fonts     only OpenSansExtra

FLUENT_DIR holds FluentSystemIcons-Regular/-Filled .ttf and .json from
github.com/microsoft/fluentui-system-icons (folder fonts/, MIT licence). OPENSANS_DIR holds the
Open Sans 3.003 OpenSans-Regular.ttf and OpenSans-SemiBold.ttf (OFL, no reserved font name).
Needs fontTools (pip install fonttools).

Writes to components/hmi/fonts:
  FluentIcons-Regular.ttf, FluentIcons-Filled.ttf  only the icons in ICONS below, at the sizes found
                                                   of SIZES (each size is its own drawing in Fluent)
  OpenSansExtra-Regular.ttf, -SemiBold.ttf         the characters of EXTRA, which Selawik lacks; the
                                                   text fonts fall back to them
and components/hmi/hmi_icon_glyphs.h: the code point of every icon, per style and size (0: none).

Selawik (the text font) is used as Microsoft ships it: its licence reserves the name, so it is not
subset or changed here.
"""
import json
import os
import sys

from fontTools import subset
from fontTools.ttLib import TTFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "..", "components", "hmi", "fonts"))
HEADER = os.path.normpath(os.path.join(HERE, "..", "..", "components", "hmi", "hmi_icon_glyphs.h"))

# Fluent names (ic_fluent_<name>_<size>_<style>); every one is taken in both styles when it exists.
ICONS = [
    "add", "alert", "arrow_counterclockwise", "arrow_download", "arrow_move", "arrow_right", "arrow_sync",
    "arrow_upload", "brightness_high", "calendar_clock", "checkmark", "checkmark_circle", "chevron_down",
    "chevron_left", "chevron_right", "chevron_up", "circle", "clock", "delete", "desktop", "developer_board",
    "dismiss", "dismiss_circle", "document_bullet_list", "edit", "eye_off", "history", "home", "info",
    "lock_closed", "more_horizontal", "person", "play", "play_circle", "plug_connected", "pulse", "qr_code",
    "save", "scales", "settings", "smartwatch", "stop", "subtract", "target", "top_speed", "usb_stick",
    "warning", "wifi_1", "wrench",
]
SIZES = [16, 20, 24, 48]
# The minus sign, >= and the Vietnamese letters Selawik lacks (Home of the phone machine, 2026-12-27)
EXTRA = "\u2212\u2265" + "\u01A0\u01A1\u01AF\u01B0\u0128\u0129\u0168\u0169" + "".join(
    chr(c) for c in range(0x1EA0, 0x1EFA))


def icon_fonts(fluent_dir):
    table = {}
    for style in ("Regular", "Filled"):
        src = os.path.join(fluent_dir, f"FluentSystemIcons-{style}")
        with open(src + ".json", encoding="utf-8") as f:
            cps = json.load(f)
        keep = []
        for name in ICONS:
            for size in SIZES:
                cp = cps.get(f"ic_fluent_{name}_{size}_{style.lower()}")
                if cp:
                    keep.append(cp)
                table[(name, style, size)] = cp or 0
        opts = subset.Options()
        opts.layout_features = []
        opts.name_IDs = ["*"]  # keep the copyright and licence notices
        opts.notdef_outline = False
        font = TTFont(src + ".ttf")
        sub = subset.Subsetter(opts)
        sub.populate(unicodes=keep)
        sub.subset(font)
        out = os.path.join(OUT, f"FluentIcons-{style}.ttf")
        font.save(out)
        print(out, os.path.getsize(out), "bytes,", len(keep), "glyphs")
    return table


def extra_fonts(opensans_dir):
    for weight in ("Regular", "SemiBold"):
        opts = subset.Options()
        opts.layout_features = []
        opts.name_IDs = ["*"]
        opts.notdef_outline = False
        font = TTFont(os.path.join(opensans_dir, f"OpenSans-{weight}.ttf"))
        sub = subset.Subsetter(opts)
        sub.populate(text=EXTRA)
        sub.subset(font)
        out = os.path.join(OUT, f"OpenSansExtra-{weight}.ttf")
        font.save(out)
        print(out, os.path.getsize(out), "bytes")


def header(table):
    missing = [n for n in ICONS if not any(table[(n, s, z)] for s in ("Regular", "Filled") for z in SIZES)]
    if missing:
        sys.exit("not in Fluent: " + ", ".join(missing))
    lines = [
        "/* Made by tools/hmi_icons/make_fonts.py: code points of the Fluent UI System Icons in",
        " * fonts/FluentIcons-Regular.ttf and -Filled.ttf, per size drawing (0: Fluent has none). */",
        "#pragma once",
        "",
    ]
    for name in ICONS:
        for style in ("Regular", "Filled"):
            vals = ", ".join(f"0x{table[(name, style, z)]:04X}" for z in SIZES)
            lines.append(f"#define HMI_FI_{name.upper()}_{style[0]} {{{vals}}}")
    lines.append("#define HMI_FI_SIZES {" + ", ".join(str(z) for z in SIZES) + "}")
    with open(HEADER, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    print(HEADER)


if __name__ == "__main__":
    if sys.argv[1] != "-":  # "-": only the extra characters, without the Fluent files
        header(icon_fonts(sys.argv[1]))
    extra_fonts(sys.argv[2])
