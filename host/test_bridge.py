#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Offline tests of the bridge: a fake ESP records what the bridge sends; Home Assistant is mocked."""
import json, os, sys, time, unittest, urllib.error, urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ["HANDSET_TPUI"] = "fadd"
import tempfile  # noqa: E402
os.environ["DECT_STATE"] = tempfile.mkdtemp()  # not your state/: defaults only
from dectbridge import bridge, clock, config, gigaset, hass, http_api, ies, link  # noqa: E402

config.log = lambda *a, **k: None
for m in (bridge, hass, http_api):
    m.log = config.log


class FakeEsp(link.Esp):
    def __init__(self):
        self.sent = []  # (type, payload)

    def send(self, typ, payload):
        self.sent.append((typ, payload))

    def cmds(self, prefix=b""):
        return [p for t, p in self.sent if t == b"C" and p.startswith(prefix)]

    def screens(self):
        """Display texts sent (from CC-INFO with <<MULTI-DISPLAY>>)."""
        out = []
        for p in self.cmds(b"info 28"):
            b = bytes.fromhex(p[5:].decode())
            out.append(b[2:2 + b[1]].decode())
        return out


class FakeHass:
    calls = []
    states = {"light.a": ("Lamp A", "off"), "light.b": ("Lamp B", "on"), "switch.x": ("X", "off")}

    def __init__(self):
        pass

    def call(self, service, data=None):
        FakeHass.calls.append((service, data))
        eid = (data or {}).get("entity_id")
        if eid in self.states:
            nm, st = self.states[eid]
            self.states[eid] = (nm, "off" if st == "on" else "on")

    def entities(self, domain):
        return sorted((e, nm, st) for e, (nm, st) in self.states.items() if e.startswith(domain + "."))

    def tts(self, text):
        import numpy as np
        return np.zeros(800, np.int16)


def patch_hass():
    from dectbridge import screen, services
    for m in (hass, screen, services):
        m.Hass = FakeHass
    services.configured = hass.configured = lambda: True


def frame(br, n=1):
    for _ in range(n):
        br.audio(b"\x01" + b"\x88" * 40)


def wait(cond, t=2.0):
    end = time.time() + t
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class TestIes(unittest.TestCase):
    def test_ring_ies(self):
        # as sent on air when the A415 showed "N1 Doorbell"
        self.assertEqual(ies.ring_ies("N1 Doorbell").hex(), "e4406c0d01804e3120446f6f7262656c6c")
        self.assertEqual(ies.ring_ies("").hex(), "e440")

    def test_call_class(self):
        # the A415's CC-SETUP from its base station menu, and a normal call
        self.assertEqual(ies.call_class(bytes.fromhex("0305050780a8034732fadd0607a0a501234567807b0681000218014" "2e0b0")), 11)
        self.assertEqual(ies.call_class(bytes.fromhex("030505078000e080")), 8)
        self.assertEqual(ies.call_class(bytes.fromhex("0305")), 8)

    def test_display_chunks(self):
        d = ies.display("x" * 100)
        self.assertEqual([len(x) for x in d], [72, 32])
        self.assertEqual(d[0][:2], b"\x28\x46")

    def test_gigaset_ies(self):
        self.assertEqual(gigaset.escape(b"\x18\x01\x02").hex(), "7b06810002180102")
        self.assertEqual(gigaset.handset_name("A415", sequence=7).hex(),
                         "7b0d810002540501413431355b0107")
        self.assertIn(b"\x03\x09\x0a", gigaset.vendor_display("X", next_row=True))
        self.assertEqual(gigaset.missed_calls(3).hex(), "7d03018183")
        self.assertEqual(gigaset.a140_status_notification(0xd7).hex(),
                         "7b10810002580802060200040005015b01d7")
        self.assertEqual(gigaset.missed_list_change(1, 2).hex(), "7d060181810381827e03000081")
        self.assertEqual(gigaset.software_update_notification().hex(), "7d03048180")
        self.assertEqual(gigaset.suota_probe().hex(), "7702c600")
        self.assertEqual(gigaset.phonebook_probe().hex(), "7704c3000500")


class TestCalls(unittest.TestCase):
    def setUp(self):
        patch_hass()
        self.esp = FakeEsp()
        self.br = bridge.Bridge(self.esp)

    def tearDown(self):
        if self.br.svc:
            self.br.svc.stop()

    def test_dialled_number(self):
        self.br.event("call up")
        self.assertEqual(len([1 for t, _ in self.esp.sent if t == b"D"]), 3)  # primed
        self.br.event("keypad 1")
        self.br.digit_t -= 1
        frame(self.br)
        self.assertEqual(self.br.svc.name, "echo")
        self.assertEqual(self.br.status()["state"], "call")
        self.br.event("keypad 2")  # echo does not use keys: switch to 2
        self.assertEqual(self.br.svc.name, "tone")
        self.br.event("call down")
        self.assertEqual(self.br.status()["state"], "idle")

    def test_no_number_waits(self):
        self.br.event("call up")
        frame(self.br)
        self.assertIsNone(self.br.svc)
        self.br.call_t -= 2
        frame(self.br)
        self.assertEqual(self.br.svc.name, "assist")

    def test_busy_hangs_up(self):
        self.br.event("call up")
        self.br.event("keypad 99999")
        self.br.digit_t -= 1
        frame(self.br)
        self.assertEqual(self.br.svc.name, "busy")
        frame(self.br, 500)
        self.assertIn(b"hangup", self.esp.cmds())
        self.assertIsNone(self.br.call_t)

    def test_ring(self):
        self.assertTrue(self.br.ring("0791234567", "Doorbell", {"type": "tone"}))
        self.assertEqual(self.esp.cmds(b"ring"), [b"ring fadd !" + ies.ring_ies("Doorbell").hex().encode()])
        self.assertEqual(self.br.state(), "paging")
        self.assertFalse(self.br.ring("1"))  # busy
        bridge.threading.Timer = lambda t, f, a: type("T", (), {"start": lambda s: f(*a)})()
        try:
            self.br.event("ring failed")  # not answered the page yet: again
        finally:
            import threading
            bridge.threading.Timer = threading.Timer
        self.assertEqual(len(self.esp.cmds(b"ring")), 2)
        self.br.event("ringing")
        self.assertEqual(self.br.state(), "ringing")
        self.br.event("call up")
        self.assertEqual(self.br.svc.name, "tone")

    def test_ring_timeout(self):
        self.br.ring("1", "")
        self.br.event("ringing")
        self.br.ring_req["t"] -= bridge.RING_FOR + 1
        self.br.tick()
        self.assertIn(b"hangup", self.esp.cmds())
        self.assertEqual(self.br.state(), "idle")

    def test_base_menu_screen(self):
        self.br.event("setup 0305e0b0")
        self.br.event("call up")
        self.assertEqual(self.br.svc.name, "screen")
        self.assertEqual(self.esp.screens()[-1], "\x0c1 Echo")
        self.br.event("keypad #")
        self.assertEqual(self.esp.screens()[-1], "\x0c2 Tone")

    def test_real_missed_call(self):
        timers = []
        old_timer = bridge.threading.Timer
        bridge.threading.Timer = lambda t, f, a: timers.append((t, f, a)) or type("T", (), {"start": lambda s: None})()
        try:
            self.assertTrue(self.br.ring("123", hangup_after=3))
            self.br.event("ringing")
            self.assertEqual(timers[-1][0], 3)
            timers[-1][1](*timers[-1][2])
            self.assertEqual(self.br.state(), "idle")
            self.assertEqual(self.br.missed[0][0], "123")
            self.br.event("setup 0305e0b0")
            self.br.event("call up")
            self.assertEqual(self.br.svc.items["5"]["label"], "Missed 1")
        finally:
            bridge.threading.Timer = old_timer

    def test_screen_entities(self):
        from dectbridge import dialplan
        FakeHass.calls.clear()
        build = dialplan.builder(self.esp)
        s = build({"type": "screen", "title": "t", "items": {
            "1": {"label": "Lights", "type": "entities", "domain": "light", "labels": {"light.b": "Bee", "light.a": "Ay"}}}})
        s.key("1")
        self.assertTrue(wait(lambda: self.esp.screens()[-1] == "\x0c1*Bee"))
        s.key("#")
        self.assertEqual(self.esp.screens()[-1], "\x0c2 Ay")
        s.key("2")  # toggles light.a, in the background
        self.assertTrue(wait(lambda: self.esp.screens()[-1] == "\x0c2*Ay"))
        self.assertEqual(FakeHass.calls, [("light.toggle", {"entity_id": "light.a"})])
        s.key("*")
        self.assertEqual(self.esp.screens()[-1], "\x0c1 Lights")
        self.assertFalse(s.key("*"))  # top: not used


class TestHttp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        patch_hass()
        os.environ.pop("BRIDGE_TOKEN", None)
        cls.esp = FakeEsp()
        cls.br = bridge.Bridge(cls.esp)
        cls.srv = http_api.start(cls.br, 0, "127.0.0.1")
        cls.url = f"http://127.0.0.1:{cls.srv.server_address[1]}"

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()

    def req(self, path, body=None):
        r = urllib.request.Request(self.url + path, data=None if body is None else json.dumps(body).encode(),
                                   method="GET" if body is None else "POST")
        try:
            with urllib.request.urlopen(r, timeout=5) as f:
                return f.status, json.loads(f.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_flow(self):
        self.assertEqual(self.req("/status"), (200, {"state": "idle", "number": None, "service": None,
                                                     "call_seconds": None, "handset_tpui": "fadd", "sip": None,
                                                     "ok": True}))
        self.assertEqual(self.req("/display", {"text": "hi"})[0], 409)
        self.assertEqual(self.req("/nope", {})[0], 404)
        self.assertEqual(self.req("/info", {"hex": "zz"})[0], 409)
        self.assertEqual(self.req("/ring", {"name": "Door", "service": {"type": "tone"}})[0], 200)
        self.assertEqual(self.req("/status")[1]["state"], "paging")
        self.assertEqual(self.req("/ring", {"name": "Again"})[0], 409)
        self.br.event("ringing")
        self.br.event("call up")
        self.assertEqual(self.req("/status")[1]["service"], "tone")
        self.assertEqual(self.req("/display", {"text": "\fHello"})[0], 200)
        self.assertEqual(self.esp.screens()[-1], "\x0cHello")
        self.assertEqual(self.req("/play", {"number": "1"})[0], 200)
        self.assertEqual(self.br.svc.name, "echo")
        self.assertEqual(self.req("/info", {"hex": "28 0g"})[0], 400)
        self.assertEqual(self.req("/info", {"hex": "28024142"})[0], 200)
        self.assertEqual(self.esp.cmds()[-1], b"info 28024142")
        self.assertEqual(self.req("/nwk", {"hex": "6462"})[0], 200)
        self.assertEqual(self.esp.cmds()[-1], b"send 6462")
        self.assertEqual(self.req("/gigaset/display", {"text": "Hello"})[0], 200)
        self.assertTrue(self.esp.cmds()[-1].startswith(b"send 64627b"))
        self.assertEqual(self.req("/gigaset/display-rows", {"rows": ["one", "two"]})[0], 200)
        self.assertTrue(self.esp.cmds()[-1].startswith(b"send 64627b"))
        self.assertEqual(self.req("/gigaset/name", {"name": "A415"})[0], 200)
        self.assertTrue(self.esp.cmds()[-1].startswith(b"send 64627b"))
        self.assertEqual(self.req("/gigaset/time", {})[0], 200)
        self.assertEqual(self.req("/gigaset/prefixes", {"area": "31", "country": "41"})[0], 200)
        self.assertEqual(self.req("/gigaset/missed-calls", {"count": 3})[0], 200)
        self.assertIn(b"send 64627d03018183", self.esp.cmds())
        self.assertEqual(self.req("/gigaset/phonebook-probe", {})[0], 200)
        self.assertEqual(self.esp.cmds()[-1], b"send 64627704c3000500")
        self.assertEqual(self.req("/gigaset/ringtone-probe", {})[0], 200)
        self.assertEqual(self.esp.cmds()[-2:], [b"send 64627d03048180", b"send 64627702c600"])
        ev = self.req("/events?since=0")[1]
        self.assertIn("call up", [e["text"] for e in ev["events"]])
        self.assertEqual(self.req(f"/events?since={ev['last']}")[1]["events"], [])
        self.br.event("call down")
        self.assertEqual(self.req("/hangup", {})[0], 200)

    def test_token(self):
        os.environ["BRIDGE_TOKEN"] = "s3cret"
        srv = http_api.start(self.br, 0, "127.0.0.1")
        try:
            u = f"http://127.0.0.1:{srv.server_address[1]}/status"
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(u, timeout=5)
            self.assertEqual(e.exception.code, 401)
            r = urllib.request.Request(u, headers={"Authorization": "Bearer s3cret"})
            self.assertEqual(urllib.request.urlopen(r, timeout=5).status, 200)
        finally:
            srv.shutdown()
            os.environ.pop("BRIDGE_TOKEN")

    def test_gigaset_menu(self):
        self.assertEqual(self.req("/gigaset/menu", {})[0], 200)
        self.assertEqual(self.br.state(), "paging")
        self.assertEqual(self.br.ring_req["service"]["type"], "screen")
        self.assertFalse(self.br.ring_req["service"]["gigaset"])
        self.br.hangup()

    def test_real_missed_call_http(self):
        self.assertEqual(self.req("/gigaset/missed-call", {"number": "123", "seconds": 2})[0], 200)
        self.assertEqual(self.br.ring_req["hangup_after"], 2)
        self.br.hangup()


class TestSip(unittest.TestCase):
    def test_g711(self):
        from dectbridge import sip
        import numpy as np
        z = np.zeros(1, np.int16)
        self.assertEqual(sip.g711_encode(8, z), b"\xd5")  # A-law silence
        self.assertEqual(sip.g711_encode(0, z), b"\xff")  # mu-law silence
        x = (np.sin(np.arange(800) / 8) * 20000).astype(np.int16)
        for pt in (0, 8):
            y = sip.g711_decode(pt, sip.g711_encode(pt, x)).astype(float)
            snr = 10 * np.log10(np.sum(x.astype(float) ** 2) / np.sum((x - y) ** 2))
            self.assertGreater(snr, 30, f"pt {pt}")

    def test_digest(self):
        from dectbridge import sip
        # RFC 2617 section 3.5, with qop=auth (fixed cnonce)
        chal = 'Digest realm="testrealm@host.com", qop="auth,auth-int", nonce="dcd98b7102dd2f0e8b11d0f600bfb0c093", ' \
               'opaque="5ccc069c403ebaf9f0171e9517f40e41"'
        sip.uuid.uuid4 = lambda: type("U", (), {"hex": "0a4f113b"})()
        try:
            h = sip.digest("GET", "/dir/index.html", "Mufasa", "Circle Of Life", chal)
        finally:
            import uuid
            sip.uuid.uuid4 = uuid.uuid4
        self.assertIn('response="6629fae49393a05397450978507c4ef1"', h)
        self.assertIn('opaque="5ccc069c403ebaf9f0171e9517f40e41"', h)

    def test_parse(self):
        from dectbridge import sip
        raw = (b"INVITE sip:1001@[2a02::1]:5060 SIP/2.0\r\nv: SIP/2.0/UDP [2a00::200]:5060;branch=z9hG4bKx\r\n"
               b'From: "Alice" <sip:1234@sip.example.org>;tag=abc\r\nt: <sip:1001@sip.example.org>\r\n'
               b"i: cid1\r\nCSeq: 7 INVITE\r\nContact: <sip:1234@[2a00::200]:5060>\r\nl: 4\r\n\r\nbodyEXTRA")
        m = sip.Msg.parse(raw)
        self.assertTrue(m.is_request)
        self.assertEqual((m.method, m.cseq(), m.get("call-id"), m.tag("from"), m.body), ("INVITE", (7, "INVITE"), "cid1",
                                                                                      "abc", b"body"))
        self.assertEqual(sip.caller_of(m.get("from")), ("Alice", "1234"))
        self.assertEqual(sip.uri_of(m.get("contact")), "sip:1234@[2a00::200]:5060")
        self.assertIn(b"Call-ID: cid1\r\n", m.build())
        sdp = b"v=0\r\nc=IN IP6 2a00::200\r\nm=audio 16808 RTP/AVP 9 8 0 101\r\na=rtpmap:101 telephone-event/8000\r\n"
        self.assertEqual(sip.parse_sdp(sdp), ("2a00::200", 16808, [9, 8, 0, 101], 101))
        ua = type("UA", (), {"family": sip.socket.AF_INET6, "media_ip": lambda s, f: "::1", "domain": "d",
                             "aor": lambda s: "sip:1001@d"})()
        inv = sip.Msg("INVITE sip:1001@x SIP/2.0", [("call-id", "c"), ("from", "<sip:1002@d>;tag=a"),
                                                     ("to", "<sip:1001@d>"), ("cseq", "1 INVITE")],
                      b"v=0\r\nc=IN IP6 ::2\r\nm=audio 4000 RTP/AVP 0 8 101\r\na=rtpmap:101 telephone-event/8000\r\n")
        c = sip.SipCall(ua, "in", invite=inv)
        self.assertEqual((c.rtp.pt, c.rtp.remote), (8, ("::2", 4000)))  # A-law although mu-law came first
        self.assertIn(b"m=audio %d RTP/AVP 8 101" % c.rtp.port, c.sdp())
        c.rtp.close()


from dectbridge import services  # noqa: E402


class FakeSipCall(services.Service):
    name = "sip"
    done = False

    def __init__(self, number="1234", display="Alice"):
        self.number, self.display, self.log = number, display, []

    def ringing(self):
        self.log.append("ringing")

    def answer(self):
        self.log.append("answer")

    def not_answered(self):
        self.log.append("not answered")

    def frame(self, up):
        return up

    def key(self, k):
        return True

    def stop(self):
        self.log.append("stop")


class TestBridgeSip(unittest.TestCase):
    def setUp(self):
        patch_hass()
        self.esp = FakeEsp()
        self.br = bridge.Bridge(self.esp)
        self.calls = []
        self.br.sip = type("UA", (), {"registered": True, "user": "1001",
                                      "call": lambda s, n: (self.calls.append(n), FakeSipCall(n))[1]})()

    def test_incoming_answered(self):
        c = FakeSipCall()
        self.assertTrue(self.br.incoming_sip(c))
        self.assertEqual(self.esp.cmds(b"ring"), [b"ring fadd !" + ies.ring_ies("Alice").hex().encode()])
        self.br.event("ringing")
        self.br.event("call up")
        self.assertIs(self.br.svc, c)
        self.assertEqual(c.log, ["ringing", "answer"])
        self.br.event("call down")
        self.assertEqual(c.log[-1], "stop")

    def test_incoming_cancelled_and_unanswered(self):
        c = FakeSipCall()
        self.br.incoming_sip(c)
        self.br.event("ringing")
        c.on_end()  # the caller gave up
        self.assertIn(b"hangup", self.esp.cmds())
        self.assertEqual(self.br.state(), "idle")
        self.assertNotIn("not answered", c.log)
        c2 = FakeSipCall()
        self.br.incoming_sip(c2)
        self.br.event("ringing")
        self.br.ring_req["t"] -= bridge.RING_FOR + 1
        self.br.tick()
        self.assertIn("not answered", c2.log)
        self.assertFalse(self.br.incoming_sip(FakeSipCall()) and self.br.incoming_sip(FakeSipCall()))  # busy

    def test_outgoing(self):
        self.br.event("call up")
        self.br.call_t -= 2
        self.br.event("keypad 5")  # typed in the call: wait 3 s for more digits
        self.br.digit_t -= 0.5
        self.br.event("keypad 432")
        self.assertEqual(self.br.dial_wait, 3.0)
        self.br.digit_t -= 1
        frame(self.br)
        self.assertIsNone(self.br.svc)
        self.br.digit_t -= 3
        frame(self.br)
        self.assertEqual(self.calls, ["5432"])
        self.assertEqual(self.br.svc.name, "sip")

    def test_outgoing_hash_and_block(self):
        self.br.event("call up")
        self.br.event("keypad 1234")
        self.assertEqual(self.br.dial_wait, 0.4)  # dialled before the call: all at once
        frame(self.br)
        self.br.digit_t -= 1
        frame(self.br)
        self.assertEqual(self.calls, ["1234"])
        self.br.event("call down")
        self.br.event("call up")
        self.br.call_t -= 1
        self.br.event("keypad 99#")
        self.assertEqual(self.br.dial_wait, 0)
        frame(self.br)
        self.assertEqual(self.calls, ["1234", "99"])

    def test_dialplan_number_not_sip(self):
        self.br.event("call up")
        self.br.call_t -= 1
        self.br.event("keypad 1")
        self.assertEqual(self.br.dial_wait, 0.4)  # "1" is echo and no other number starts with it
        self.br.digit_t -= 1
        frame(self.br)
        self.assertEqual(self.br.svc.name, "echo")
        self.assertEqual(self.calls, [])

    def test_idle_name_located(self):
        self.br.set_idle_name("1001")
        self.assertEqual(self.esp.cmds(b"page"), [])  # not right after start: the handset locates by itself
        self.br.event("located")
        from dectbridge import gigaset
        self.assertEqual(self.esp.cmds(b"send")[-1], b"send 6462" + gigaset.handset_name("1001").hex().encode())

    def test_idle_name(self):
        self.br.link_t -= 31
        self.br.set_idle_name("1001")
        self.assertEqual(self.esp.cmds(b"page"), [b"page fadd"])
        self.br.event("page response")
        from dectbridge import gigaset
        self.assertEqual(self.esp.cmds(b"send")[-1], b"send 6462" + gigaset.handset_name("1001").hex().encode())
        self.br.set_idle_name("1001")  # sent already
        self.assertEqual(len(self.esp.cmds(b"page")), 1)


class ClockTest(unittest.TestCase):
    """The crystal fit, on frames every 10 ms from a crystal fast by 3932 ppb, with USB and scheduler delays."""

    def frames(self, seconds, x_ppb, seed=1):
        import random
        rnd = random.Random(seed)
        for i in range(seconds * 100):
            true_s = i * 0.01
            esp_us = int(true_s * (1 + x_ppb * 1e-9) * 1e6 + 7e9)
            delay = 0.0002 + rnd.expovariate(1 / 0.002)  # mostly a few ms, never less than 0.2 ms
            if rnd.random() < 0.02:
                delay += 0.05  # a busy host now and then
            yield 1000.0 + true_s + delay, esp_us

    def test_garbled_frames_ignored(self):
        f = clock.ClockFit()
        for i in range(3000):
            t = i * 0.01
            f.add(1000.0 + t, int(t * (1 + 10e-6) * 1e6))  # a crystal 10 ppm fast
            if i % 100 == 50:
                f.add(1000.0 + t, 11889503016257 * 10**6)  # a garbled 'T' frame
        ppb, err, span = f.estimate()
        self.assertAlmostEqual(ppb, 10000, delta=200)

    def test_one_minute(self):
        fit = clock.ClockFit()
        for host_s, esp_us in self.frames(60, 3932):
            fit.add(host_s, esp_us)
        ppb, err, span = fit.estimate()
        self.assertAlmostEqual(ppb, 3932, delta=3 * err)
        self.assertLess(err, 300)
        self.assertGreater(span, 55)

    def test_slow_crystal_and_too_short(self):
        fit = clock.ClockFit()
        for host_s, esp_us in self.frames(5, -12000):
            fit.add(host_s, esp_us)
        self.assertIsNone(fit.estimate())  # under 10 s
        fit = clock.ClockFit()
        for host_s, esp_us in self.frames(120, -12000, seed=2):
            fit.add(host_s, esp_us)
        self.assertAlmostEqual(fit.estimate()[0], -12000, delta=200)

    def test_store(self):
        clock.save("02:00:00:00:00:01", 3932.4, 40, 60)
        self.assertEqual(clock.load("02:00:00:00:00:01")["ppb"], 3932)
        self.assertIsNone(clock.load("other"))


if __name__ == "__main__":
    unittest.main()
