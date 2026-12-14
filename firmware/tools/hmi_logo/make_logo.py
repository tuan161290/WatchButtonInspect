"""Company logo for the HMI (user, 2026-12-08: HOYEON): PNG -> LVGL ARGB8888 images in components/hmi/hmi_logo.c.

usage: python make_logo.py [logo.png]   (default: hoyeon_logo.png next to this script)

Python only (zlib), no Pillow. The white around the logo becomes transparent: a flood fill from the
border over near-white pixels in the mark, every near-white pixel below it (the counters of the letters
too). The white bars inside the mark stay white. Each image is made at the size it is shown, by area
averaging with premultiplied alpha, so LVGL draws it without scaling:
    hmi_logo_corner mark and name, 76 px high  top-left corner of the shell, over the rail
    hmi_logo_bar    mark and name, 46 px high  title bar, while the rail is hidden
    hmi_logo_mark   the mark, 55 px high       Settings, machine card
    hmi_logo_full   mark and name, 213 px high Settings > About
"""
import os
import struct
import sys
import zlib
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, '..', '..', 'components', 'hmi', 'hmi_logo.c'))
WHITE_MIN = 225  # a pixel whose every channel is at least this is white
# 7" JC1060 (1024x600): the 4" sizes 44 / 170 times 1.25, as HMI_S scales the rest of the screen. The
# logo with its name in the corner (user's boss, 2026-12-14): 76 px high, the name then about 14 px; in
# the 55 px title bar 46 px (the name about 8 px), only while the rail is hidden.
SIZES = [('hmi_logo_corner', 'full', 76), ('hmi_logo_bar', 'full', 46), ('hmi_logo_mark', 'mark', 55),
         ('hmi_logo_full', 'full', 213)]


def read_png(path):
    data = open(path, 'rb').read()
    assert data[:8] == b'\x89PNG\r\n\x1a\n', 'not a PNG'
    pos, idat = 8, b''
    while pos < len(data):
        n, tag = struct.unpack('>I4s', data[pos:pos + 8])
        body = data[pos + 8:pos + 8 + n]
        if tag == b'IHDR':
            w, h, depth, ctype, _, _, inter = struct.unpack('>IIBBBBB', body)
        elif tag == b'IDAT':
            idat += body
        elif tag == b'IEND':
            break
        pos += 12 + n
    assert depth == 8 and ctype in (2, 6) and inter == 0, 'only 8-bit RGB or RGBA, not interlaced'
    bpp = 3 if ctype == 2 else 4
    raw = zlib.decompress(idat)
    stride = w * bpp
    prev = bytearray(stride)
    px = []
    i = 0
    for _ in range(h):
        ft = raw[i]
        line = bytearray(raw[i + 1:i + 1 + stride])
        i += 1 + stride
        for x in range(stride):
            a = line[x - bpp] if x >= bpp else 0
            b = prev[x]
            c = prev[x - bpp] if x >= bpp else 0
            if ft == 1:
                line[x] = (line[x] + a) & 255
            elif ft == 2:
                line[x] = (line[x] + b) & 255
            elif ft == 3:
                line[x] = (line[x] + ((a + b) >> 1)) & 255
            elif ft == 4:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                line[x] = (line[x] + (a if pa <= pb and pa <= pc else b if pb <= pc else c)) & 255
        px.append([tuple(line[x * bpp:x * bpp + 3]) + ((line[x * bpp + 3],) if bpp == 4 else (255,))
                   for x in range(w)])
        prev = line
    return w, h, px


def background(w, h, px):
    """True where the pixel is the white around the logo."""
    white = [[p[3] < 128 or min(p[:3]) >= WHITE_MIN for p in row] for row in px]
    bg = [[False] * w for _ in range(h)]
    q = deque((x, y) for y in range(h) for x in range(w) if (x in (0, w - 1) or y in (0, h - 1)) and white[y][x])
    for x, y in q:
        bg[y][x] = True
    while q:
        x, y = q.popleft()
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < w and 0 <= ny < h and white[ny][nx] and not bg[ny][nx]:
                bg[ny][nx] = True
                q.append((nx, ny))
    # The bands of rows with something in them: the mark, then the name
    rows = [any(not b for b in r) for r in bg]
    bands, y = [], 0
    while y < h:
        if rows[y]:
            y0 = y
            while y < h and rows[y]:
                y += 1
            bands.append((y0, y))
        y += 1
    bands = [b for b in bands if b[1] - b[0] >= 4]  # specks of noise
    assert len(bands) >= 2, f'expected the mark and the name, found {len(bands)} band(s)'
    mark, name = bands[0], bands[-1]
    for y in range(mark[1], h):  # below the mark: the counters of the letters are white around the logo too
        for x in range(w):
            if white[y][x]:
                bg[y][x] = True
    return bg, mark, name


def bbox(bg, y0, y1):
    xs = [x for y in range(y0, y1) for x, b in enumerate(bg[y]) if not b]
    return min(xs), y0, max(xs) + 1, y1


def weights(n_src, n_dst):
    """Area weights: for each output pixel, (source index, weight) summing to 1."""
    s = n_src / n_dst
    out = []
    for i in range(n_dst):
        a, b = i * s, (i + 1) * s
        taps, k = [], int(a)
        while k < b and k < n_src:
            cover = min(b, k + 1) - max(a, k)
            if cover > 0:
                taps.append((k, cover / s))
            k += 1
        out.append(taps)
    return out


def resample(px, bg, box, dst_h):
    x0, y0, x1, y1 = box
    sw, sh = x1 - x0, y1 - y0
    dst_w = max(1, round(sw * dst_h / sh))
    # premultiplied, alpha 0..1
    src = [[(0.0, 0.0, 0.0, 0.0) if bg[y][x] else (px[y][x][0], px[y][x][1], px[y][x][2], 1.0) for x in range(x0, x1)]
           for y in range(y0, y1)]
    wx, wy = weights(sw, dst_w), weights(sh, dst_h)
    tmp = []
    for row in src:
        tmp.append([tuple(sum(row[k][c] * f for k, f in taps) for c in range(4)) for taps in wx])
    img = []
    for taps in wy:
        line = []
        for x in range(dst_w):
            r, g, b, a = (sum(tmp[k][x][c] * f for k, f in taps) for c in range(4))
            if a <= 0.0:
                line.append((0, 0, 0, 0))
            else:
                line.append(tuple(min(255, round(v / a)) for v in (r, g, b)) + (min(255, round(a * 255)),))
        img.append(line)
    return dst_w, dst_h, img


def c_image(name, w, h, img):
    data = bytearray()
    for row in img:
        for r, g, b, a in row:
            data += bytes((b, g, r, a))  # ARGB8888 in memory: B, G, R, A
    lines = [', '.join(f'0x{v:02x}' for v in data[i:i + 16]) for i in range(0, len(data), 16)]
    body = ',\n    '.join(lines)
    return (f'static const uint8_t s_{name}_map[] = {{\n    {body},\n}};\n\n'
            f'const lv_image_dsc_t {name} = {{\n'
            f'    .header = {{.magic = LV_IMAGE_HEADER_MAGIC, .cf = LV_COLOR_FORMAT_ARGB8888, .w = {w}, .h = {h}, '
            f'.stride = {w * 4}}},\n'
            f'    .data_size = sizeof(s_{name}_map),\n'
            f'    .data = s_{name}_map,\n}};\n')


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'hoyeon_logo.png')
    w, h, px = read_png(src)
    bg, mark, name = background(w, h, px)
    boxes = {'mark': bbox(bg, *mark)}
    mb, nb = boxes['mark'], bbox(bg, *name)
    boxes['full'] = (min(mb[0], nb[0]), mb[1], max(mb[2], nb[2]), nb[3])
    parts = [f'/* Company logo (HOYEON) for the HMI: ARGB8888 images made by tools/hmi_logo/make_logo.py from\n'
             f' * {os.path.basename(src)} ({w}x{h}). Do not edit; run the script again. */\n\n#include "lvgl.h"\n']
    for cname, part, dh in SIZES:
        iw, ih, img = resample(px, bg, boxes[part], dh)
        parts.append(c_image(cname, iw, ih, img))
        print(f'{cname}: {iw}x{ih} from {part} {boxes[part]}')
    with open(OUT, 'w', newline='\n') as f:
        f.write('\n'.join(parts))
    print(f'wrote {OUT}')


if __name__ == '__main__':
    main()
