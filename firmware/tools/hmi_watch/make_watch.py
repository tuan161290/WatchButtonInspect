"""Picture of the watch for the Home page (user, 2026-12-14: the watch seen from the top, its buttons
marked with the result of their point, the one being pressed blinking): PNG -> LVGL RGB565 image in
components/hmi/hmi_watch_img.c.

usage: python make_watch.py [watch.png]   (default: watch_top.png next to this script)

Copied from the horizontal machine's firmware (2026-12-14), same size as there.
Python only, no Pillow: the PNG reader and the area weights of ../hmi_logo/make_logo.py. The picture is
made at the size it is shown (HEIGHT px high on the 7"), so LVGL draws it without scaling. Its white
background stays: it lies on a white card. Where the buttons are: WATCH_MARKS in hmi_page_main.c, as
fractions of the picture.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'hmi_logo'))
from make_logo import read_png, weights  # noqa: E402

OUT = os.path.normpath(os.path.join(HERE, '..', '..', 'components', 'hmi', 'hmi_watch_img.c'))
HEIGHT = 174


def resample(w, h, px, dst_h):
    dst_w = max(1, round(w * dst_h / h))
    wx, wy = weights(w, dst_w), weights(h, dst_h)
    tmp = [[tuple(sum(row[k][c] * f for k, f in taps) for c in range(3)) for taps in wx] for row in px]
    return dst_w, [[tuple(min(255, round(sum(tmp[k][x][c] * f for k, f in taps))) for c in range(3))
                    for x in range(dst_w)] for taps in wy]


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'watch_top.png')
    w, h, px = read_png(src)
    dw, img = resample(w, h, px, HEIGHT)
    data = bytearray()
    for row in img:
        for r, g, b in row:
            v = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
            data += bytes((v & 255, v >> 8))  # RGB565, little endian
    body = ',\n    '.join(', '.join(f'0x{v:02x}' for v in data[i:i + 16]) for i in range(0, len(data), 16))
    with open(OUT, 'w', newline='\n') as f:
        f.write(f'/* The watch seen from the top, for the Home page: RGB565 made by tools/hmi_watch/make_watch.py\n'
                f' * from {os.path.basename(src)} ({w}x{h}). Do not edit; run the script again. */\n\n'
                f'#include "lvgl.h"\n\n'
                f'static const uint8_t s_hmi_watch_img_map[] = {{\n    {body},\n}};\n\n'
                f'const lv_image_dsc_t hmi_watch_img = {{\n'
                f'    .header = {{.magic = LV_IMAGE_HEADER_MAGIC, .cf = LV_COLOR_FORMAT_RGB565, .w = {dw}, '
                f'.h = {HEIGHT}, .stride = {dw * 2}}},\n'
                f'    .data_size = sizeof(s_hmi_watch_img_map),\n'
                f'    .data = s_hmi_watch_img_map,\n}};\n')
    print(f'hmi_watch_img: {dw}x{HEIGHT} from {w}x{h}, {len(data)} bytes\nwrote {OUT}')


if __name__ == '__main__':
    main()
