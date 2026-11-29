"""Send console commands to the running board (no reset) and print what comes back.

usage: serial_cmd.py PORT SECONDS_PER_CMD "cmd1" ["cmd2" ...]
"""
import sys
import time

import serial

port, wait = sys.argv[1], float(sys.argv[2])
s = serial.Serial()
s.port = port
s.baudrate = 115200
s.timeout = 0.1
s.dtr = False
s.rts = False
s.open()
s.read(65536)
for cmd in sys.argv[3:]:
    s.write((cmd + '\r\n').encode())
    end = time.time() + wait
    out = bytearray()
    while time.time() < end:
        out += s.read(4096)
    sys.stdout.write(f'>>> {cmd}\n' + out.decode('utf-8', errors='replace') + '\n')
s.close()
