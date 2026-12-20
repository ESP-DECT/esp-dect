# SPDX-License-Identifier: AGPL-3.0-or-later
"""Paths, settings (environment, state/bridge.env and state/hass.env) and the log."""
import os, threading, time

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # host/
STATE = os.environ.get("DECT_STATE") or os.path.join(HOST, "..", "state")  # local, not in git
FRAME = 80  # samples per DECT frame (10 ms at 8 kHz)


def load_env():
    """KEY=value lines of state/bridge.env and state/hass.env, unless already in the environment."""
    for name in ("bridge.env", "hass.env"):
        p = os.path.join(STATE, name)
        if not os.path.exists(p):
            continue
        for line in open(p):
            k, _, v = line.strip().partition("=")
            if k and v and not k.startswith("#"):
                os.environ.setdefault(k.strip(), v.strip().strip('"'))


load_env()

_logf, _loglock = None, threading.Lock()


def log(*a, quiet=False):
    """To the terminal (unless quiet) and to state/bridge.log."""
    global _logf
    line = " ".join([time.strftime("%H:%M:%S")] + [str(x) for x in a])
    if not quiet:
        print(line, flush=True)
    with _loglock:
        try:
            if _logf is None:
                os.makedirs(STATE, exist_ok=True)
                _logf = open(os.path.join(STATE, "bridge.log"), "a")
            _logf.write(time.strftime("%Y-%m-%d ") + line + "\n")
            _logf.flush()
        except OSError:
            pass


def handset_tpui():
    """Low 16 bits of the handset's IPUI (its default individual TPUI, used for paging): HANDSET_TPUI, or the IPUI in
    state/handset.txt."""
    if os.environ.get("HANDSET_TPUI"):
        return int(os.environ["HANDSET_TPUI"], 16)
    p = os.path.join(STATE, "handset.txt")
    if os.path.exists(p):
        for line in open(p):
            if line.startswith("IPUI"):
                return int(line.split()[1], 16) & 0xffff
    return None
