"""Capture raw ADS1220 samples with 'lc dump' and analyse the noise.

usage: lc_noise.py PORT [N] [SCALE counts/gf] [save.txt]
"""
import cmath
import math
import sys
import time

import serial

port = sys.argv[1]
n = int(sys.argv[2]) if len(sys.argv) > 2 else 4096
scale = float(sys.argv[3]) if len(sys.argv) > 3 else 348.25
save = sys.argv[4] if len(sys.argv) > 4 else None

s = serial.Serial()
s.port, s.baudrate, s.timeout, s.dtr, s.rts = port, 115200, 0.1, False, False
s.open()
s.read(65536)
s.write(f'lc dump {n}\r\n'.encode())
buf = bytearray()
end = time.time() + n * 0.002 + 15
while time.time() < end and b'END ' not in buf:
    buf += s.read(65536)
buf += s.read(256)
s.close()
lines = buf.decode('utf-8', 'replace').splitlines()
i0 = next(i for i, l in enumerate(lines) if l.startswith('DUMP '))
rate = float(lines[i0].split()[2]) or 1000.0
x = []
for l in lines[i0 + 1:]:
    if l.startswith('END'):
        print(l)
        break
    try:
        x.append(int(l))
    except ValueError:
        pass
if save:
    open(save, 'w').write('\n'.join(map(str, x)))
N = len(x)
mean = sum(x) / N
print(f'{N} samples, {rate:.0f} SPS, mean {mean:.0f} counts = {mean / scale:.1f} gf')


def std(v):
    m = sum(v) / len(v)
    return math.sqrt(sum((a - m) ** 2 for a in v) / len(v))


# slow drift removed (linear fit) to see the noise alone
t = range(N)
tm = (N - 1) / 2
b = sum((i - tm) * (v - mean) for i, v in zip(t, x)) / sum((i - tm) ** 2 for i in t)
d = [v - mean - b * (i - tm) for i, v in zip(t, x)]
print(f'drift {b * rate / scale:+.2f} gf/s; peak-to-peak {(max(d) - min(d)) / scale:.2f} gf')
print('moving average   rms noise')
for k in (1, 4, 8, 16, 20, 32, 40, 64):
    acc = [sum(d[i:i + k]) / k for i in range(0, N - k)]
    print(f'  {k:3d} samples   {std(acc):7.1f} counts = {std(acc) / scale:.3f} gf  (lag {k / 2 / rate * 1000:.0f} ms)')


def fft(a):
    n = len(a)
    if n == 1:
        return a
    e, o = fft(a[0::2]), fft(a[1::2])
    w = [cmath.exp(-2j * math.pi * k / n) * o[k] for k in range(n // 2)]
    return [e[k] + w[k] for k in range(n // 2)] + [e[k] - w[k] for k in range(n // 2)]


M = 1 << int(math.log2(N))
win = [0.5 - 0.5 * math.cos(2 * math.pi * i / M) for i in range(M)]
X = fft([complex(d[i] * win[i]) for i in range(M)])
p = [abs(X[k]) ** 2 for k in range(M // 2)]
tot = sum(p[1:])
df = rate / M
bands = [(0, 5), (5, 45), (45, 55), (55, 95), (95, 105), (105, 145), (145, 155), (155, rate / 2)]
print('share of the noise power by band (Hz):')
for lo, hi in bands:
    sh = sum(p[k] for k in range(1, M // 2) if lo <= k * df < hi) / tot
    print(f'  {lo:5.0f}-{hi:5.0f}  {sh * 100:5.1f} %')
peaks = sorted(range(2, M // 2), key=lambda k: -p[k])
print('strongest lines:', ', '.join(f'{k * df:.1f} Hz ({p[k] / tot * 100:.1f}%)' for k in peaks[:8]))
