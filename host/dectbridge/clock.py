# SPDX-License-Identifier: AGPL-3.0-or-later
"""The ESP's crystal, measured against this PC's NTP-disciplined clock.

The ESP's Wi-Fi radio is the DECT radio, so it cannot reach an NTP server itself. Instead it sends 'T' frames over
USB, stamped with its own microsecond timer (the systimer, which runs from the crystal), and the host stamps each
one on arrival with CLOCK_MONOTONIC, whose rate the NTP daemon disciplines. The slope between the two is the
crystal's error.

USB polling and the scheduler only ever delay a frame, so for each second of ESP time the fit keeps the frame that
arrived soonest (the lower envelope), and fits a line through those. Half a minute gives about 0.2 ppm, and runs
repeat within about 0.1 ppm (measured on an ESP32-S3 with frames every 10 ms); a DECT
handset wants the base within a few ppm.

The result is the value for the firmware's `ppb` command: positive when the crystal runs fast. It is kept per
board (by its USB serial number, which is its MAC) in state/xtal.json.
"""
import json, os, time

from .config import STATE

PATH = os.path.join(STATE, "xtal.json")  # per board: {"<usb serial>": {"ppb", "err", "seconds", "when"}}


MAX_PPB = 200_000  # 200 ppm: far beyond any crystal; a fit outside it is garbage

class ClockFit:
    """Pairs (host seconds, ESP microseconds) in; the crystal error in ppb out."""

    def __init__(self):
        self.bins = {}  # ESP second -> (host - esp, esp seconds) of the soonest arrival
        self.d0 = None

    def add(self, host_s, esp_us):
        e = esp_us * 1e-6
        d = host_s - e
        # a frame garbled on the line (another program reading the port) is seconds or years off: not a clock
        if self.d0 is None:
            self.d0 = d
        elif abs(d - self.d0) > 1.0:
            return
        k = int(e)
        if k not in self.bins or d < self.bins[k][0]:
            self.bins[k] = (d, e)

    def span(self):
        """ESP seconds covered."""
        if len(self.bins) < 2:
            return 0.0
        return max(self.bins) - min(self.bins)

    def estimate(self):
        """(ppb, standard error in ppb, seconds covered), or None with fewer than 10 seconds."""
        pts = [self.bins[k] for k in sorted(self.bins)]
        if len(pts) < 10:
            return None
        fit = _line([e for _, e in pts], [d for d, _ in pts])
        # a second whose every frame was late (a busy host) is an outlier above the line: drop and refit
        res = [d - (fit[0] + fit[1] * e) for d, e in pts]
        mad = sorted(abs(r) for r in res)[len(res) // 2] or 1e-6
        kept = [p for p, r in zip(pts, res) if r < 4 * mad]
        if len(kept) >= 10 and len(kept) < len(pts):
            fit = _line([e for _, e in kept], [d for d, _ in kept])
        a, b, se = fit
        # host = esp * (1 + b) + a; a crystal fast by x makes the ESP's seconds short: b = -x
        if abs(b) > MAX_PPB * 1e-9:
            return None  # no crystal is that far off: bad data
        return -b * 1e9, se * 1e9, kept[-1][1] - kept[0][1]


def _line(x, y):
    """Least squares y = a + b x: (a, b, standard error of b)."""
    n = len(x)
    mx, my = sum(x) / n, sum(y) / n
    sxx = sum((xi - mx) ** 2 for xi in x)
    b = sum((xi - mx) * (yi - my) for xi, yi in zip(x, y)) / sxx
    a = my - b * mx
    s2 = sum((yi - a - b * xi) ** 2 for xi, yi in zip(x, y)) / max(n - 2, 1)
    return a, b, (s2 / sxx) ** 0.5


def ntp_synced():
    """True if systemd says the clock is NTP-synchronised, None if it cannot tell."""
    try:
        import subprocess
        out = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True,
                             text=True, timeout=3).stdout.strip()
        return {"yes": True, "no": False}.get(out)
    except (OSError, subprocess.SubprocessError):
        return None


def board_id(port):
    """The ESP's USB serial number (its MAC on the native USB port), or the port name."""
    try:
        from serial.tools import list_ports
        real = os.path.realpath(port)
        for p in list_ports.comports():
            if os.path.realpath(p.device) == real and p.serial_number:
                return p.serial_number.lower()
    except ImportError:
        pass
    return os.path.basename(port)


def load(board):
    """The stored value for this board: dict with ppb, err, seconds, when; or None."""
    try:
        v = json.load(open(PATH)).get(board)
        return v if v and abs(v.get("ppb", 0)) <= MAX_PPB else None
    except (OSError, ValueError):
        return None


def save(board, ppb, err, seconds):
    try:
        allv = json.load(open(PATH))
    except (OSError, ValueError):
        allv = {}
    allv[board] = {"ppb": int(round(ppb)), "err": int(round(err)), "seconds": int(seconds),
                   "when": time.strftime("%Y-%m-%d %H:%M:%S")}
    os.makedirs(STATE, exist_ok=True)
    tmp = PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(allv, f, indent=1, sort_keys=True)
    os.replace(tmp, PATH)


def calibrate(esp, seconds=60, good_ppb=100, min_s=30, say=print):
    """Runs the firmware's `clock` command (radio off) until the fit is within good_ppb (at least min_s, at most
    seconds). Returns (ppb, err, span) or None."""
    fit = ClockFit()
    esp.console("")  # end any half-typed line, so that the command is a line of its own
    time.sleep(0.2)
    esp.s.reset_input_buffer()
    esp.console(f"clock {seconds}")
    end, last_say, est = time.monotonic() + seconds + 5, time.monotonic(), None
    for typ, payload in esp.frames():
        now = time.monotonic()
        if typ == b"T" and len(payload) == 12:
            fit.add(esp.rx_time, int.from_bytes(payload[4:], "little"))
            est = fit.estimate()
            if est and est[2] >= min_s and est[1] <= good_ppb:
                esp.cmd("quit")
                break
            if est and now - last_say >= 10:
                say(f"clock: {est[0]:+.0f} ppb ± {est[1]:.0f} after {est[2]:.0f} s")
                last_say = now
        elif typ == "text" and payload.startswith("clock: done"):
            break
        if now > end:
            break
    # the rest of the run's output, up to the prompt
    stop = time.monotonic() + 2
    for typ, payload in esp.frames():
        if (typ == "text" and payload.startswith("clock: done")) or time.monotonic() > stop:
            break
    return est
