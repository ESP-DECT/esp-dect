# SPDX-License-Identifier: AGPL-3.0-or-later
"""The ESP's host link over the USB console: frames A5 5A type len payload between text lines.
ESP -> host: 'U' one frame of call audio (flags, 40 octets G.726), 'E' events (text), 'T' time (u32 sequence, u64
ESP microseconds; see clock.py). Host -> ESP: 'D' audio,
'C' commands: hangup, quit, ping, ring <tpui> !<hex IEs>, send <hex NWK message>, info <hex CC-INFO IEs>,
facility <hex IEs>, page <tpui> (a link, no call)."""
import threading, time

import serial

from . import ies


class Esp:
    MAX_CMD = 160  # the ESP's command buffer

    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.wlock = threading.Lock()
        self.rx_time = 0.0  # time.monotonic() when the frame just yielded had arrived (at the latest)

    def send(self, typ, payload):
        with self.wlock:
            self.s.write(b"\xa5\x5a" + typ + bytes([len(payload)]) + payload)

    def cmd(self, text):
        b = text.encode() if isinstance(text, str) else text
        if len(b) > self.MAX_CMD:
            raise ValueError(f"host link command longer than {self.MAX_CMD}")
        self.send(b"C", b)
        time.sleep(0.02)

    def console(self, line):
        """A line for the ESP's console (before the base station runs)."""
        with self.wlock:
            self.s.write(line.encode() + b"\r")

    # ---- the handset
    def info(self, ie_bytes):
        """CC-INFO in the current call (or the call being set up) with these IEs."""
        self.cmd(b"info " + ie_bytes.hex().encode())

    def facility(self, ie_bytes):
        """Call-associated FACILITY with these information elements."""
        self.cmd(b"facility " + ie_bytes.hex().encode())

    def ciss_facility(self, ie_bytes):
        """Connectionless CISS-FACILITY used by Siemens/Gigaset base services."""
        # TI/TV 6 is the connectionless transaction value, PD 4 is CISS.
        self.nwk(b"\x64\x62" + bytes(ie_bytes))

    def nwk(self, msg):
        """A whole NWK message (protocol discriminator/TI octet, type, IEs) on the handset's link."""
        self.cmd(b"send " + msg.hex().encode())

    def display(self, text):
        for ie in ies.display(text):
            self.info(ie)

    def page(self, tpui):
        """Page the handset for a link only (no call, no ringing): event "page response" when it is there."""
        self.cmd(f"page {tpui:04x}")

    def ring(self, tpui, setup_ies):
        self.cmd(f"ring {tpui:04x} !{setup_ies.hex()}")

    def hangup(self):
        self.cmd("hangup")

    def frames(self):
        """Yields ('text', line), (type, payload), and (None, None) when there is nothing to read."""
        buf, text = bytearray(), bytearray()
        while True:
            # return as soon as a byte is there, so that rx_time is close to when a 'T' frame arrived
            d = self.s.read(1)
            if d and self.s.in_waiting:
                d += self.s.read(self.s.in_waiting)
            if d:
                self.rx_time = time.monotonic()
            buf += d
            while buf:
                i = buf.find(b"\xa5\x5a")
                if i < 0:
                    keep = 1 if buf.endswith(b"\xa5") else 0
                    text += buf[:len(buf) - keep]
                    del buf[:len(buf) - keep]
                    break
                text += buf[:i]
                del buf[:i]
                if len(buf) < 4 or len(buf) < 4 + buf[3]:
                    break
                typ, payload = bytes(buf[2:3]), bytes(buf[4:4 + buf[3]])
                del buf[:4 + buf[3]]
                yield typ, payload
            while b"\n" in text:
                line, _, rest = text.partition(b"\n")
                text = bytearray(rest)
                yield "text", line.decode(errors="replace").rstrip("\r")
            if not d or (not buf and not text):  # nothing came: let the caller run its timers
                yield None, None
