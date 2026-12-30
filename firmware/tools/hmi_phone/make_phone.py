"""Picture of the phone frame for the Home page (user, 2026-12-27): the upper left of the frame, enlarged,
with its four keys on the left edge; Home draws the arrows of points 1 to 12 to them. PNG -> LVGL RGB565
image and the places of the keys on it, in components/hmi/hmi_phone_img.c.

usage: python make_phone.py [phone.png]   (default: phone_frame.png next to this script)

Python only, no Pillow: the PNG reader of ../hmi_logo/make_logo.py. The picture is made at the size it is
shown on the 720 px high display (5-DSI-TOUCH-B); another display scales it (hmi_page_main.c). Its white
background stays: it lies on a white card.

For another phone: put its picture here, set KEYS to the rows each key takes on its left edge (where the
outline steps out) and EDGE to the column of the keys, CROP to what Home shows, and run the script again.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'hmi_logo'))
from make_logo import read_png  # noqa: E402

OUT = os.path.normpath(os.path.join(HERE, '..', '..', 'components', 'hmi', 'hmi_phone_img.c'))
# Pixels of phone_frame.png (422 x 652). Measured on its outline: the keys lie at column 36, the frame
# beside them at 38; VOL-UP and VOL-DOWN are one rocker, parted by a notch at rows 135 to 138.
KEYS = [('VOL-UP', 106, 134), ('VOL-DOWN', 139, 166), ('POWER', 204, 233), ('FUNCTION', 257, 288)]
EDGE = 36
CROP = (32, 20, 186, 301)  # left, top, right, bottom
SCALE = 1.35


def taps(n_dst, start):
    """Catmull-Rom weights of each destination pixel over the source pixels, from `start` on"""
    out = []
    for i in range(n_dst):
        c = start + (i + 0.5) / SCALE - 0.5
        k0 = math.floor(c) - 1
        w = []
        for k in range(k0, k0 + 4):
            x = abs(c - k)
            w.append((k, 1.5 * x**3 - 2.5 * x**2 + 1 if x < 1 else -0.5 * x**3 + 2.5 * x**2 - 4 * x + 2))
        out.append(w)
    return out


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'phone_frame.png')
    w, h, px = read_png(src)
    x0, y0, x1, y1 = CROP
    dw, dh = round((x1 - x0) * SCALE), round((y1 - y0) * SCALE)
    tx, ty = taps(dw, x0), taps(dh, y0)
    clamp = lambda v, n: 0 if v < 0 else n - 1 if v >= n else v  # noqa: E731
    rows = {}
    for t in ty:
        for k, _ in t:
            k = clamp(k, h)
            if k not in rows:
                rows[k] = [tuple(sum(px[k][clamp(j, w)][c] * f for j, f in taps_x) for c in range(3)) for taps_x in tx]
    data = bytearray()
    for t in ty:
        for x in range(dw):
            r, g, b = (min(255, max(0, round(sum(rows[clamp(k, h)][x][c] * f for k, f in t)))) for c in range(3))
            v = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
            data += bytes((v & 255, v >> 8))  # RGB565, little endian
    body = ',\n    '.join(', '.join(f'0x{v:02x}' for v in data[i:i + 16]) for i in range(0, len(data), 16))
    fy = lambda y: (y - y0) / (y1 - y0)  # noqa: E731
    keys = ',\n    '.join(f'{{{fy(a):.4f}f, {fy(b + 1):.4f}f}}' for _, a, b in KEYS)
    names = ', '.join(n for n, _, _ in KEYS)
    with open(OUT, 'w', newline='\n') as f:
        f.write(f'/* The upper left of the phone frame, for the Home page: RGB565 made by tools/hmi_phone/make_phone.py\n'
                f' * from {os.path.basename(src)} ({w}x{h}). Do not edit; run the script again. */\n\n'
                f'#include "hmi_internal.h"\n\n'
                f'/* {names} */\n'
                f'const hmi_phone_key_t hmi_phone_keys[INSPECT_KEYS] = {{\n    {keys},\n}};\n'
                f'const float hmi_phone_edge = {(EDGE - x0) / (x1 - x0):.4f}f;\n\n'
                f'static const uint8_t s_hmi_phone_img_map[] = {{\n    {body},\n}};\n\n'
                f'const lv_image_dsc_t hmi_phone_img = {{\n'
                f'    .header = {{.magic = LV_IMAGE_HEADER_MAGIC, .cf = LV_COLOR_FORMAT_RGB565, .w = {dw}, '
                f'.h = {dh}, .stride = {dw * 2}}},\n'
                f'    .data_size = sizeof(s_hmi_phone_img_map),\n'
                f'    .data = s_hmi_phone_img_map,\n}};\n')
    print(f'hmi_phone_img: {dw}x{dh} from {w}x{h}, {len(data)} bytes\nwrote {OUT}')


if __name__ == '__main__':
    main()
