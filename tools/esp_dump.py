#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Capture raw I/Q from the ESP (console 'dump'), save as complex64 .npy. usage: esp_dump.py <carrier> <out.npy> [gain]"""
import sys, time, serial, numpy as np

c, out = sys.argv[1], sys.argv[2]
s = serial.Serial(); import glob; s.port = (glob.glob("/dev/serial/by-id/*Espressif*") or ["/dev/ttyACM0"])[0]; s.baudrate = 115200; s.timeout = 0.2; s.dtr = False; s.rts = False; s.open()
s.write(b"\r"); time.sleep(0.3); s.read(65536)
if len(sys.argv) > 3:
    s.write(f"gain {sys.argv[3]}\r".encode()); time.sleep(0.3); s.read(65536)
s.write(f"dump {c}\r".encode())
buf = b""; end = time.time() + 30
while time.time() < end and b"END" not in buf:
    buf += s.read(1 << 16)
txt = buf.decode(errors="replace")
body = txt[txt.index("DUMP"):txt.index("END")]
hdr, data = body.split("\n", 1)
w = np.array([int(x, 16) for x in data.split()], dtype=np.int64)
def sx(v): return np.where(v >= 512, v - 1024, v)
i = sx((w >> 10) & 1023); q = sx(w & 1023)
np.save(out, (i + 1j * q).astype(np.complex64))
print(hdr, "->", len(w), "samples")
