# SPDX-License-Identifier: AGPL-3.0-or-later
"""G.726 32 kbit/s (components/dect_phy/g726.c, bit-exact with the ESP's) and tones."""
import ctypes, os, subprocess

import numpy as np

from .config import HOST


def _lib():
    so = os.path.join(HOST, "libg726.so")
    if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(os.path.join(HOST, "..", "components", "dect_phy", "g726.c")):
        subprocess.check_call(["make", "-s", "-C", HOST, "libg726.so"])
    lib = ctypes.CDLL(so)
    lib.g726_state_size.restype = ctypes.c_uint
    return lib


LIB = _lib()


class G726:
    def __init__(self):
        self.st = ctypes.create_string_buffer(LIB.g726_state_size())
        LIB.g726_init(self.st)

    def encode(self, pcm):  # 80 int16 -> 40 bytes
        pcm = np.ascontiguousarray(pcm, dtype=np.int16)
        out = ctypes.create_string_buffer(len(pcm) // 2)
        LIB.g726_encode_frame(self.st, pcm.ctypes.data_as(ctypes.c_void_p), len(pcm), out)
        return out.raw

    def decode(self, data):  # 40 bytes -> 80 int16
        pcm = np.zeros(len(data) * 2, dtype=np.int16)
        LIB.g726_decode_frame(self.st, data, len(data) * 2, pcm.ctypes.data_as(ctypes.c_void_p))
        return pcm


def tone(freqs, seconds, level=0.25, on=None, off=None):
    """Sum of sines at 8 kHz; optional on/off cadence in seconds."""
    n = int(seconds * 8000)
    t = np.arange(n) / 8000
    x = sum(np.sin(2 * np.pi * f * t) for f in freqs) / len(freqs)
    if on:
        x *= (t % (on + off)) < on
    return (x * level * 32767).astype(np.int16)


def to_pcm8k(data):
    """Any audio file (bytes) -> 8 kHz mono int16, through ffmpeg."""
    p = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-i", "pipe:0", "-f", "s16le", "-ac", "1",
                        "-ar", "8000", "pipe:1"], input=data, capture_output=True, check=True)
    return np.frombuffer(p.stdout, np.int16)
