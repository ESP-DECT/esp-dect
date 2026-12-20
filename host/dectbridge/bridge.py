# SPDX-License-Identifier: AGPL-3.0-or-later
"""Calls: routes the handset's calls to services by number, rings the handset, and is what the HTTP API drives.

States: idle, paging (the handset has not answered the page yet), ringing, call."""
import collections, threading, time

import numpy as np

from . import dialplan, gigaset, ies
from .audio import G726
from .config import FRAME, handset_tpui, log

PAGE_FOR = 60  # s: keep paging (the ESP pages 10 s at a time) a handset that has not found the base again yet
RING_FOR = 40  # s of ringing before the bridge gives up


class Bridge:
    def __init__(self, esp, sip=None):
        self.esp = esp
        self.sip = sip  # sip.SipUA, set by cli
        self.build = dialplan.builder(esp, self.sip_call)
        self.dial_wait = 0.4
        self.idle_name, self.idle_name_sent = None, None
        self.link_t = time.time()  # the first link-only page waits: the handset usually locates within ~10 s
        self.lock = threading.RLock()
        self.svc, self.number, self.call_t, self.digit_t = None, "", None, 0
        self.ring_req = None  # {"service", "t", "shown", "ies", "rang"}
        self.call_class = 8
        self.enc = self.dec = None
        self.events = collections.deque(maxlen=500)  # (id, time, text): for GET /events
        self.event_id = 0
        self.gigaset_sequence = 0
        self.missed = collections.deque(maxlen=25)

    # ---------------------------------------------------------------- state
    def state(self):
        if self.call_t is not None:
            return "call"
        if self.ring_req:
            return "ringing" if self.ring_req["rang"] else "paging"
        return "idle"

    def status(self):
        with self.lock:
            return {"state": self.state(), "number": self.number if self.call_t is not None else None,
                    "service": self.svc.name if self.svc else None,
                    "call_seconds": round(time.time() - self.call_t, 1) if self.call_t is not None else None,
                    "handset_tpui": f"{handset_tpui():04x}" if handset_tpui() is not None else None,
                    "sip": {"registered": self.sip.registered, "user": self.sip.user} if self.sip else None}

    # ---------------------------------------------------------------- SIP
    def sip_call(self, number):
        """An outgoing SIP call (the service for the handset's call), or None without a registered account."""
        if self.sip and self.sip.registered:
            return self.sip.call(number)
        return None

    def incoming_sip(self, call):
        """A SIP INVITE: ring the handset; the call is the service when it answers. False: busy."""
        with self.lock:
            if not self.ring(call.number, call.display, service=call, on_end=call.not_answered):
                return False
            call.on_end = lambda: self.cancel_ring(call)
            call.ringing()
            return True

    def cancel_ring(self, svc):
        """The far end gave up while the handset rang."""
        with self.lock:
            r = self.ring_req
            if r and r["service"] is svc:
                r["on_end"] = None
                self.hangup_if_request(r)

    def sip_registered(self, ua):
        self.set_idle_name(ua.idle_name)

    # ---------------------------------------------------------------- the handset's standby text (Gigaset)
    def set_idle_name(self, name):
        """The Gigaset handset's standby text (it keeps it). Sent at once while the handset has a link to us, else
        over a link-only page (no ringing)."""
        with self.lock:
            self.idle_name = name
            if name == self.idle_name_sent:
                return
            if self.state() in ("ringing", "call"):
                self.push_idle_name()
            elif self.state() == "idle" and handset_tpui() is not None and time.time() - self.link_t > 30:
                self.link_t = time.time()
                log(f"handset: paging it for its standby text {name!r}")
                self.esp.page(handset_tpui())

    def push_idle_name(self, on_link=False):
        if not self.idle_name or self.idle_name == self.idle_name_sent:
            return
        self.esp.ciss_facility(gigaset.handset_name(self.idle_name, sequence=self.gigaset_sequence))
        self.gigaset_sequence = (self.gigaset_sequence + 1) & 0xff
        self.idle_name_sent = self.idle_name
        log(f"handset: standby text {self.idle_name!r}")

    def note(self, text):
        """Keep an event for the API (keys, handset messages, call progress)."""
        self.event_id += 1
        self.events.append((self.event_id, time.time(), text))

    def gigaset_info(self, build, *args, **kwargs):
        """Send one sequenced Gigaset IE in the current call or while it rings."""
        with self.lock:
            if self.state() not in ("ringing", "call"):
                return False
            kwargs["sequence"] = self.gigaset_sequence
            self.gigaset_sequence = (self.gigaset_sequence + 1) & 0xff
            self.esp.info(build(*args, **kwargs))
            return True

    def gigaset_facility(self, build, *args, **kwargs):
        """Send one sequenced Gigaset IE in a connectionless CISS-FACILITY."""
        with self.lock:
            if self.state() not in ("ringing", "call"):
                return False
            kwargs["sequence"] = self.gigaset_sequence
            self.gigaset_sequence = (self.gigaset_sequence + 1) & 0xff
            self.esp.ciss_facility(build(*args, **kwargs))
            return True

    def notify_missed_calls(self, count=1, new=True):
        """Send both standard and older Gigaset missed-call notifications."""
        with self.lock:
            if self.state() not in ("ringing", "call"):
                return False
            self.esp.ciss_facility(gigaset.missed_calls(count, new))
            self.gigaset_facility(gigaset.proprietary_events, missed=count > 0)
            return True

    # ---------------------------------------------------------------- the handset's calls
    def start(self, entry, label):
        """Run a service (a dial plan entry, a number, or a Service) in the current call."""
        if self.svc:
            self.svc.stop()
        self.svc = entry if isinstance(entry, dialplan.Service) else self.build(entry)
        log(f"call: {label} -> {self.svc.name}")
        self.note(f"service {self.svc.name}")

    def ring(self, number="", name="", service=None, setup_ies=None, hangup_after=None, on_end=None):
        """Page and ring the handset; when answered, run service (dial plan entry or number; default Assist).
        The handset shows name, else number. setup_ies (bytes): the CC-SETUP IEs after <<BASIC-SERVICE>> instead."""
        with self.lock:
            if self.state() != "idle":
                log("ring: busy")
                return False
            tpui = handset_tpui()
            if tpui is None:
                log("ring: no handset IPUI (state/handset.txt)")
                return False
            shown = name or number
            self.ring_req = {"service": service, "t": time.time(), "shown": shown, "rang": False, "tpui": tpui,
                             "ies": setup_ies if setup_ies is not None else ies.ring_ies(shown),
                             "hangup_after": hangup_after, "on_end": on_end}
            self.esp.ring(tpui, self.ring_req["ies"])
            log(f"ring: calling the handset as {shown!r}")
            self.note(f"paging {shown}")
            return True

    def hangup_if_request(self, req):
        with self.lock:
            if self.ring_req is req:
                if req["rang"]:
                    self.missed.appendleft((req["shown"], time.localtime()))
                    self.note(f"missed call {req['shown']}")
                self.hangup()

    def hangup(self):
        with self.lock:
            self.esp.hangup()
            self.ring_over()

    def ring_over(self):
        """The ringing ended without an answer: tell whoever asked for it (SIP: 480)."""
        r, self.ring_req = self.ring_req, None
        if r and r.get("on_end"):
            r["on_end"]()

    def repage(self, req):
        with self.lock:
            if self.ring_req is req and not req["rang"]:
                self.esp.ring(req["tpui"], req["ies"])

    def tick(self):
        """About once per frame (and when the ESP is quiet): ring timeout, standby text not sent yet."""
        if self.idle_name and self.idle_name != self.idle_name_sent and time.time() - self.link_t > 30:
            self.set_idle_name(self.idle_name)
        r = self.ring_req
        if r and r["rang"] and time.time() - r["t"] > RING_FOR:
            log("ring: no answer")
            self.note("no answer")
            self.missed.appendleft((r["shown"], time.localtime()))
            self.hangup()

    def event(self, text):
        with self.lock:
            self._event(text)

    def _event(self, text):
        log("esp event:", text)
        self.note(text)
        r = self.ring_req
        if text.startswith("nwk-rx 64"):  # CISS (connectionless): the handset's replies to Gigaset requests
            h = text[7:]
            log("  handset:", "Gigaset ack" if "590100" in h or "5901" in h else "CISS", h)
        elif text.startswith("nwk-rx "):
            log("  ** the handset sent a message the base does not handle:", text[7:])
        elif text.startswith("setup "):  # the handset's CC-SETUP: a service call?
            h = text[6:].split()[0]
            self.call_class = ies.call_class(bytes.fromhex(h[:len(h) // 2 * 2]))
        elif text == "ring failed" and r and not r["rang"] and time.time() - r["t"] < PAGE_FOR:
            log("ring: no page response yet, paging again")
            threading.Timer(2, self.repage, (r,)).start()
        elif text in ("ring failed", "released"):
            self.ring_over()
        elif text in ("page response", "located"):  # the handset has a link to us (page, or it found the base)
            self.push_idle_name(on_link=True)
        elif text == "ringing" and r:
            r["rang"], r["t"] = True, time.time()  # the no-answer timeout counts from the first ring
            self.esp.info(ies.time_date())
            self.gigaset_facility(gigaset.time_date)
            self.push_idle_name()
            if r.get("hangup_after") is not None:
                threading.Timer(r["hangup_after"], self.hangup_if_request, (r,)).start()
        elif text == "call up":
            self.call_up()
        elif text.startswith("keypad "):
            self.keys(text[7:])
        elif text == "call down":
            if self.svc:
                self.svc.stop()
            self.svc, self.call_t = None, None

    def call_up(self):
        self.enc, self.dec = G726(), G726()
        self.svc, self.number, self.call_t = None, "", time.time()
        for _ in range(3):  # prime the ESP's audio buffer: 30 ms
            self.esp.send(b"D", b"\xff" * 40)
        if self.call_class == 11:  # service call: the handset's base station menu
            self.call_class = 8
            self.number = "service"
            entry = dialplan.lookup("service") or {"type": "screen", "title": "esp-dect", "items": {}}
            if entry.get("type") == "screen":
                entry = dict(entry)
                entry["gigaset"] = False
                items = dict(entry["items"])
                calls = {str(i % 10): {"label": f"{name[:8]} {time.strftime('%H:%M', when)}",
                                      "type": "screen", "title": name, "items": {}}
                         for i, (name, when) in enumerate(self.missed, 1)}
                items["5"] = {"label": f"Missed {len(self.missed)}", "type": "screen",
                              "title": "Missed calls", "items": calls}
                entry["items"] = items
            self.start(entry, "base station menu")
        elif self.ring_req:  # the handset answered our call
            svc = self.ring_req["service"]
            self.ring_req = None
            self.start(svc or {"type": "assist"}, "answered")
            if hasattr(self.svc, "answer"):
                self.svc.answer()
        self.push_idle_name()

    def keys(self, d):
        if self.svc is None:  # still dialling
            self.number += d
            self.digit_t = time.time()
            self.dial_wait = self.wait_for(self.number)
        elif not any(self.svc.key(k) for k in d) and d.strip("*#"):
            self.number = d.strip("*#")
            self.start(self.number, f"number {self.number!r}")

    def wait_for(self, number):
        """How long to wait after the last digit before the number counts as dialled: 0 after #; 0.4 s for a dial
        plan number no longer one starts with, or a number dialled before the call (all digits at once); else 3 s
        when numbers can go out through SIP (typed in the call, one key after the other)."""
        if number.endswith("#"):
            return 0
        plan = dialplan.load()
        if number in plan and not any(k != number and k.startswith(number) for k in plan):
            return 0.4
        if self.call_t is not None and self.digit_t - self.call_t < 0.3:
            return 0.4
        return 3.0 if self.sip else 0.4

    def audio(self, payload):
        """One frame of the handset's audio ('U': flags, 40 octets); answers with one frame ('D')."""
        with self.lock:
            good, data = payload[0] & 1, payload[1:41]
            up = self.dec.decode(data) if self.dec and good else np.zeros(FRAME, np.int16)
            # no service yet: wait for the number up to 1.5 s after the call came up, then dial_wait after the last
            # digit
            now = time.time()
            if self.svc is None and self.call_t is not None and (
                    (self.number and now - self.digit_t > self.dial_wait) or
                    (not self.number and now - self.call_t > 1.5)):
                self.number = self.number.rstrip("#")
                self.start(self.number, f"number {self.number!r}")
            down = self.svc.frame(up) if self.svc else np.zeros(FRAME, np.int16)
            self.esp.send(b"D", (self.enc or G726()).encode(down))
            if self.svc and self.svc.done:
                log(f"call: {self.svc.name} done, hanging up")
                self.esp.hangup()
                self.svc, self.call_t = None, None
            self.tick()
