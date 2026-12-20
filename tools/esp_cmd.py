#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Send console commands to the ESP and print the output until the prompt returns (or timeout)."""
import sys, time, serial

import glob
port = (glob.glob("/dev/serial/by-id/*Espressif*") or ["/dev/ttyACM0"])[0]
args = sys.argv[1:]
timeout = 60.0
if args and args[0].startswith("-t"):
    timeout = float(args[0][2:]); args = args[1:]
s = serial.Serial(port, 115200, timeout=0.1)
def read_until_prompt(t):
    buf = b""; end = time.time() + t
    while time.time() < end:
        d = s.read(4096)
        if d:
            buf += d
            if buf.rstrip().endswith(b"dect>"): break
    return buf.decode(errors="replace")
s.write(b"\r"); read_until_prompt(2)
for cmd in args:
    s.write(cmd.encode() + b"\r")
    out = read_until_prompt(timeout)
    sys.stdout.write(out); sys.stdout.flush()
