# SPDX-License-Identifier: AGPL-3.0-or-later
"""Starts the base station on the ESP (`fp ... host`) and runs the bridge until it ends or Ctrl-C."""
import argparse, glob, os, threading, time

from . import clock, dialplan, hass, http_api, sip
from .bridge import Bridge
from .config import log
from .link import Esp

USAGE = """Voice bridge for the ESP32-S3 DECT base: the handset's calls go by number to the dial plan.

Dial plan: host/dialplan.json, and state/dialplan.json for your own numbers (same format, wins); pressing call
without dialling is "", the base station menu is "service". Numbers the plan does not have
are called through the SIP account (state/sip.env, see sip.py); without one they get a busy tone.
""" + dialplan.__doc__.split("\n", 2)[2] + "\nHome Assistant s" + hass.__doc__.split("\nS", 1)[1] + \
    "\nIn the environment or in state/hass.env."

KEEP = ("fp: done", "fp: host link", "fp: PP B-fields", "fp: RFPI")  # ESP lines also shown on the terminal


def main():
    ap = argparse.ArgumentParser(description=USAGE, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=(glob.glob("/dev/serial/by-id/*Espressif*") or ["/dev/ttyACM0"])[0])
    ap.add_argument("--minutes", type=float, default=30, help="how long the base station runs (up to 1440)")
    ap.add_argument("--carrier", type=int, default=0)
    ap.add_argument("--gain", type=int, default=8, help="TX gain step")
    ap.add_argument("--ppb", type=int, help="ESP crystal correction in ppb; default: measured against NTP (see "
                    "clock.py), kept per board in state/xtal.json; without NTP: DECT_PPB, else 0")
    ap.add_argument("--calibrate", action="store_true", help="measure the crystal against NTP (radio off), save, exit")
    ap.add_argument("--no-clock-sync", action="store_true", help="do not measure the crystal against NTP")
    ap.add_argument("--open", action="store_true", help="registration open (new handsets, PIN 0000)")
    ap.add_argument("-v", "--verbose", action="store_true", help="print all ESP log lines")
    ap.add_argument("--ring", metavar="NUMBER|NAME", help="ring the handset 3 s after start")
    ap.add_argument("--http", type=int, metavar="PORT", help="HTTP control on this port (see http_api.py)")
    ap.add_argument("--http-bind", default="127.0.0.1", metavar="ADDR", help="0.0.0.0 for other machines (set BRIDGE_TOKEN)")
    ap.add_argument("--no-sip", action="store_true", help="do not register the SIP account (state/sip.env)")
    args = ap.parse_args()

    esp = Esp(args.port)
    esp.console("")
    time.sleep(0.3)
    esp.s.reset_input_buffer()
    board, sync = clock.board_id(args.port), not args.no_clock_sync
    if sync and clock.ntp_synced() is False:
        log("clock: this PC's clock is not NTP-synchronised; not measuring the crystal")
        sync = False
    ppb = choose_ppb(esp, args, board, sync)
    if args.calibrate:
        return
    esp.console(f"ppb {ppb}")
    time.sleep(0.3)
    esp.console(f"fp {args.carrier} {int(args.minutes * 60)} {args.gain} host" + (" open" if args.open else ""))
    log(f"base station on carrier {args.carrier} for {args.minutes:g} min; Ctrl-C stops it")
    br = Bridge(esp)
    if sip.configured() and not args.no_sip:
        try:
            br.sip = sip.SipUA(br.incoming_sip, br.sip_registered)
            log(f"sip: account {br.sip.user} at {br.sip.server} ({'IPv6' if br.sip.family == sip.socket.AF_INET6 else 'IPv4'})")
        except OSError as e:
            log("sip: cannot start:", e)

    def pinger():  # the ESP stops the base station 10 s after the host goes quiet
        while True:
            esp.cmd("ping")
            time.sleep(1)

    threading.Thread(target=pinger, daemon=True).start()
    if args.ring:
        num, _, name = args.ring.partition("|")
        threading.Timer(3, br.ring, (num, name)).start()
    if args.http:
        http_api.start(br, args.http, args.http_bind)
    fit = clock.ClockFit() if sync else None
    try:
        run(esp, br, args.verbose, fit=fit, ppb=ppb)
        if br.sip:
            br.sip.stop()
    except KeyboardInterrupt:
        if br.sip:
            br.sip.stop()
        log("stopping the base station")
        esp.cmd("quit")
        try:
            run(esp, None, False, until=time.time() + 8)  # the ESP's end-of-run dump, to the log file
        except KeyboardInterrupt:
            pass
    if fit:
        keep_fit(board, fit, ppb)


def choose_ppb(esp, args, board, sync):
    """--ppb; else this board's value measured against NTP (measured now if there is none, or with --calibrate);
    else DECT_PPB; else 0."""
    if args.ppb is not None and not args.calibrate:
        return args.ppb
    fallback = int(os.environ.get("DECT_PPB", 0))
    if not sync:
        return fallback
    stored = clock.load(board)
    if stored and not args.calibrate:
        log(f"clock: board {board}: {stored['ppb']:+d} ppb (measured against NTP {stored['when']})")
        return stored["ppb"]
    log(f"clock: measuring board {board}'s crystal against NTP (radio off, up to a minute)")
    est = clock.calibrate(esp, say=log)
    if not est or est[1] > 500:
        log(f"clock: no good measurement; using {fallback:+d} ppb")
        return fallback
    clock.save(board, *est)
    log(f"clock: {est[0]:+.0f} ppb ± {est[1]:.0f} over {est[2]:.0f} s, saved for this board")
    return int(round(est[0]))


def keep_fit(board, fit, ppb):
    """After a run: a measurement over at least two minutes replaces the board's stored value."""
    est = fit.estimate()
    if not est or est[2] < 120 or est[1] > 100:
        return
    clock.save(board, *est)
    log(f"clock: {est[0]:+.0f} ppb ± {est[1]:.0f} over this run ({est[2]:.0f} s), {est[0] - ppb:+.0f} from the "
        "value it ran with; saved for the next start")

def run(esp, br, verbose, until=None, fit=None, ppb=0):
    """Reads the ESP until the base station has ended and its dump is over (or until). The 'T' frames go into fit,
    which is reported every 5 minutes."""
    end_t, start_t, started = None, time.time(), until is not None
    said = time.monotonic()
    for typ, payload in esp.frames():
        if typ == b"T":
            if fit and len(payload) == 12:
                fit.add(esp.rx_time, int.from_bytes(payload[4:], "little"))
                if time.monotonic() - said > 300:
                    said = time.monotonic()
                    est = fit.estimate()
                    if est:
                        drift = est[0] - ppb
                        log(f"clock: crystal {est[0]:+.0f} ppb ± {est[1]:.0f} (running with {ppb:+d})",
                            quiet=abs(drift) < 2000)
            continue
        if not started and time.time() - start_t > 5:
            log("esp: no answer from the ESP for 5 s: is it stuck? (unplug it, or reset its USB port)")
            started = True
        if (until and time.time() > until) or (end_t and time.time() - end_t > 3):
            return
        if typ is None:
            if br:
                br.tick()
        elif typ == "text":
            log("esp" + (": " if payload.startswith(KEEP) else "| ") + payload, quiet=not payload.startswith(KEEP))
            if verbose and not payload.startswith(KEEP):
                print("esp|", payload)
            started = started or "fp: RFPI" in payload
            if payload.startswith("fp: done"):
                end_t = end_t or time.time()
            if (end_t or until) and payload.rstrip().endswith("dect>"):
                return
        elif br and typ == b"U":
            br.audio(payload)
        elif br and typ == b"E":
            ev = payload.decode(errors="replace")
            if ev == "fp end":
                log("esp: base station stopped")
                end_t = time.time()
            br.event(ev)
