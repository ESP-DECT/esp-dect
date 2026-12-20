# SPDX-License-Identifier: AGPL-3.0-or-later
"""SIP: one account, calls in both directions, G.711 (PCMA, PCMU) over RTP, RFC 4733 DTMF.

Settings (state/sip.env or the environment): SIP_SERVER (registrar and proxy), SIP_USER, SIP_PASSWORD, optional
SIP_AUTH_USER (default SIP_USER), SIP_DOMAIN (default SIP_SERVER), SIP_PORT (5060), SIP_FAMILY (6 or 4: which
address family to use; default IPv6 when the server has an IPv6 address and this host a route to it: no NAT),
SIP_IDLE_NAME (the handset's standby text; default SIP_USER), SIP_EXPIRES (300).

Calls to the account ring the handset (the caller's name or number on its screen); the handset's calls to numbers the
dial plan does not have go out through the account. UDP only; the server's received/rport tell the public address
behind a NAT (IPv4), and RTP is symmetric (sent to where the far end's packets come from)."""
import hashlib, os, random, re, socket, struct, threading, time, uuid

import numpy as np

from .audio import tone
from .config import FRAME, STATE, log
from .services import Service

T1, T2 = 0.5, 4.0


def load_env():
    """state/sip.env (KEY=value lines), unless already in the environment."""
    p = os.path.join(STATE, "sip.env")
    if os.path.exists(p):
        for line in open(p):
            k, _, v = line.strip().partition("=")
            if k and v and not k.startswith("#"):
                os.environ.setdefault(k.strip(), v.strip().strip('"'))


def configured():
    load_env()
    return all(os.environ.get(k) for k in ("SIP_SERVER", "SIP_USER", "SIP_PASSWORD"))


# ---------------------------------------------------------------- G.711 (ITU-T G.711, as in the Sun reference code)
def _alaw_decode(a):
    a ^= 0x55
    t = (a & 0x0f) << 4
    seg = (a & 0x70) >> 4
    t = t + 8 if seg == 0 else (t + 0x108) << max(seg - 1, 0)
    return t if a & 0x80 else -t


def _ulaw_decode(u):
    u = ~u & 0xff
    t = (((u & 0x0f) << 3) + 0x84) << ((u & 0x70) >> 4)
    return 0x84 - t if u & 0x80 else t - 0x84


def _alaw_encode(pcm):
    pcm >>= 3
    if pcm >= 0:
        mask = 0xd5
    else:
        mask, pcm = 0x55, -pcm - 1
    for seg, end in enumerate((0x1f, 0x3f, 0x7f, 0xff, 0x1ff, 0x3ff, 0x7ff, 0xfff)):
        if pcm <= end:
            a = seg << 4 | ((pcm >> 1) if seg < 2 else (pcm >> seg)) & 0x0f
            return a ^ mask
    return 0x7f ^ mask


def _ulaw_encode(pcm):
    pcm >>= 2
    if pcm < 0:
        pcm, mask = -pcm, 0x7f
    else:
        mask = 0xff
    pcm = min(pcm, 8159) + 0x21
    for seg, end in enumerate((0x3f, 0x7f, 0xff, 0x1ff, 0x3ff, 0x7ff, 0xfff, 0x1fff)):
        if pcm <= end:
            return (seg << 4 | (pcm >> (seg + 1)) & 0x0f) ^ mask
    return 0x7f ^ mask


_lin = range(-32768, 32768)
G711 = {  # payload type: (name, encode table indexed by int16 + 32768, decode table)
    8: ("PCMA", np.array([_alaw_encode(x) for x in _lin], np.uint8), np.array([_alaw_decode(i) for i in range(256)], np.int16)),
    0: ("PCMU", np.array([_ulaw_encode(x) for x in _lin], np.uint8), np.array([_ulaw_decode(i) for i in range(256)], np.int16)),
}


def g711_encode(pt, pcm):
    return G711[pt][1][pcm.astype(np.int32) + 32768].tobytes()


def g711_decode(pt, data):
    return G711[pt][2][np.frombuffer(data, np.uint8)]


# ---------------------------------------------------------------- SIP messages
COMPACT = {"v": "via", "f": "from", "t": "to", "i": "call-id", "m": "contact", "l": "content-length",
           "c": "content-type", "k": "supported", "s": "subject", "e": "content-encoding"}


class Msg:
    def __init__(self, first, headers=None, body=b""):
        self.first, self.headers, self.body = first, list(headers or []), body

    @classmethod
    def parse(cls, data):
        head, _, body = data.partition(b"\r\n\r\n")
        lines = head.decode(errors="replace").split("\r\n")
        hs = []
        for line in lines[1:]:
            if line[:1] in (" ", "\t") and hs:  # folded
                hs[-1] = (hs[-1][0], hs[-1][1] + " " + line.strip())
                continue
            k, _, v = line.partition(":")
            k = k.strip().lower()
            hs.append((COMPACT.get(k, k), v.strip()))
        m = cls(lines[0], hs, body)
        n = m.get("content-length")
        if n is not None and n.isdigit():
            m.body = body[:int(n)]
        return m

    @property
    def is_request(self):
        return not self.first.startswith("SIP/2.0")

    @property
    def method(self):
        return self.first.split()[0] if self.is_request else self.cseq()[1]

    @property
    def status(self):
        return 0 if self.is_request else int(self.first.split()[1])

    def get(self, name):
        for k, v in self.headers:
            if k == name:
                return v
        return None

    def getall(self, name):
        """All values, comma-separated lists split (not inside <> or quotes)."""
        out = []
        for k, v in self.headers:
            if k == name:
                out += [x.strip() for x in re.findall(r'(?:[^,"<]|"[^"]*"|<[^>]*>)+', v)]
        return out

    def cseq(self):
        n, _, m = (self.get("cseq") or "0 ?").partition(" ")
        return int(n), m.strip()

    def tag(self, name):
        m = re.search(r";\s*tag=([^;>\s]+)", self.get(name) or "")
        return m.group(1) if m else None

    def build(self):
        hs = [(k, v) for k, v in self.headers if k != "content-length"] + [("content-length", str(len(self.body)))]
        names = {"call-id": "Call-ID", "cseq": "CSeq", "www-authenticate": "WWW-Authenticate"}
        text = self.first + "\r\n" + "".join(
            f"{names.get(k, '-'.join(p.capitalize() for p in k.split('-')))}: {v}\r\n" for k, v in hs) + "\r\n"
        return text.encode() + self.body


def uri_of(v):
    """The URI in a From/To/Contact value."""
    m = re.search(r"<([^>]*)>", v)
    return m.group(1) if m else v.split(";")[0].strip()


def caller_of(v):
    """(display name, user part) of a From value."""
    name = re.match(r'\s*"?([^"<]*?)"?\s*<', v)
    user = re.search(r"sips?:([^@;>]+)", v)
    return (name.group(1).strip() if name else ""), (user.group(1) if user else "")


def params(v):
    return {k.lower(): (a if a else b) for k, a, b in re.findall(r'(\w+)\s*=\s*(?:"([^"]*)"|([^\s,]+))', v)}


def digest(method, uri, user, password, chal, nc=1):
    """Authorization header value for a WWW-/Proxy-Authenticate challenge (MD5, qop auth or none)."""
    p = params(chal)
    md5 = lambda s: hashlib.md5(s.encode()).hexdigest()
    ha1 = md5(f"{user}:{p.get('realm', '')}:{password}")
    ha2 = md5(f"{method}:{uri}")
    out = f'Digest username="{user}", realm="{p.get("realm", "")}", nonce="{p.get("nonce", "")}", uri="{uri}"'
    qop = [q.strip() for q in p.get("qop", "").split(",")]
    if "auth" in qop:
        cnonce = uuid.uuid4().hex[:16]
        out += (f', response="{md5(f"{ha1}:{p["nonce"]}:{nc:08x}:{cnonce}:auth:{ha2}")}", qop=auth, nc={nc:08x}, '
                f'cnonce="{cnonce}"')
    else:
        out += f', response="{md5(f"{ha1}:{p.get("nonce", "")}:{ha2}")}"'
    if "opaque" in p:
        out += f', opaque="{p["opaque"]}"'
    return out + ", algorithm=MD5"


# ---------------------------------------------------------------- SDP and RTP
def parse_sdp(body):
    """(address, port, [payload types], telephone-event payload type or None) of the first audio stream."""
    addr, port, pts, te = None, 0, [], None
    media = False
    for line in body.decode(errors="replace").splitlines():
        if line.startswith("c=") and (addr is None or media):
            addr = line.split()[-1].split("/")[0]
        elif line.startswith("m="):
            f = line[2:].split()
            media = f[0] == "audio" and not port
            if media:
                port, pts = int(f[1]), [int(x) for x in f[3:] if x.isdigit()]
        elif media and line.startswith("a=rtpmap:") and "telephone-event" in line.lower():
            te = int(line[9:].split()[0])
    return addr, port, pts, te


class Rtp:
    """One audio stream: 20 ms G.711 packets out, a small jitter buffer in (played 80 samples per DECT frame)."""
    START = 320  # samples buffered before playing (40 ms)
    MAX = 1600  # more than this (200 ms) is dropped down to START

    def __init__(self, family, bind_addr):
        self.sock = socket.socket(family, socket.SOCK_DGRAM)
        for _ in range(50):
            try:
                self.sock.bind((bind_addr, random.randrange(10000, 20000, 2)))
                break
            except OSError:
                continue
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.remote, self.pt, self.te = None, 8, None
        self.seq, self.ts, self.ssrc = random.getrandbits(16), random.getrandbits(32), random.getrandbits(32)
        self.out = np.zeros(0, np.int16)
        self.inbuf, self.playing, self.lock = np.zeros(0, np.int16), False, threading.Lock()
        self.running = True
        self.n_in = self.n_out = 0
        threading.Thread(target=self.rx, daemon=True).start()

    def set_remote(self, addr, port, pt, te):
        if addr and port:
            self.remote = (addr, port)
        self.pt, self.te = pt, te

    def packet(self, pt, payload, marker=False, ts=None):
        h = struct.pack("!BBHII", 0x80, (0x80 if marker else 0) | pt, self.seq, self.ts if ts is None else ts,
                        self.ssrc)
        self.seq = (self.seq + 1) & 0xffff
        if self.remote:
            try:
                self.sock.sendto(h + payload, self.remote)
                self.n_out += 1
            except OSError:
                pass

    def push(self, pcm):
        """One frame (80 samples) from the handset; a packet every 160."""
        self.out = np.concatenate([self.out, pcm])
        if len(self.out) >= 160:
            self.packet(self.pt, g711_encode(self.pt, self.out[:160]))
            self.out = self.out[160:]
            self.ts = (self.ts + 160) & 0xffffffff

    def pull(self):
        with self.lock:
            if not self.playing:
                self.playing = len(self.inbuf) >= self.START
            if not self.playing or len(self.inbuf) < FRAME:
                self.playing = False
                return np.zeros(FRAME, np.int16)
            out, self.inbuf = self.inbuf[:FRAME], self.inbuf[FRAME:]
            return out

    def rx(self):
        while self.running:
            try:
                d, src = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return
            if len(d) < 12 or d[0] >> 6 != 2:
                continue
            pt = d[1] & 0x7f
            if pt not in G711:
                continue
            if self.remote != src[:2]:  # symmetric RTP: answer where it comes from (NAT)
                self.remote = src[:2]
            off = 12 + 4 * (d[0] & 0x0f)
            if d[0] & 0x10 and len(d) >= off + 4:
                off += 4 + 4 * struct.unpack("!H", d[off + 2:off + 4])[0]
            self.n_in += 1
            pcm = g711_decode(pt, d[off:])
            with self.lock:
                self.inbuf = np.concatenate([self.inbuf, pcm])
                if len(self.inbuf) > self.MAX:
                    self.inbuf = self.inbuf[-self.START:]

    def dtmf(self, key):
        """RFC 4733 event for a key (0-9 * #), about 100 ms, in its own thread."""
        if self.te is None or key not in "0123456789*#":
            return
        ev = "0123456789*#".index(key)

        def go():
            ts = self.ts
            for i in range(5):
                end = i >= 3
                dur = 800 if end else 160 * (i + 1)
                self.packet(self.te, struct.pack("!BBH", ev, (0x80 if end else 0) | 10, dur), marker=i == 0, ts=ts)
                time.sleep(0.02)
        threading.Thread(target=go, daemon=True).start()

    def close(self):
        self.running = False
        self.sock.close()


# ---------------------------------------------------------------- the user agent
class ClientTx:
    """A request we sent: retransmitted over UDP until a (final, or for INVITE any) response or 32 s."""

    def __init__(self, ua, msg, on_response):
        self.ua, self.msg, self.on_response = ua, msg, on_response
        self.branch = re.search(r"branch=([^;,\s]+)", msg.get("via")).group(1)
        self.done = threading.Event()
        self.provisional = False
        ua.txs[self.branch] = self
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        t, start = T1, time.time()
        self.ua.send(self.msg)
        while not self.done.wait(t):
            if time.time() - start > 32:
                self.ua.txs.pop(self.branch, None)
                self.on_response(None)
                return
            if not self.provisional:
                self.ua.send(self.msg)
            t = min(2 * t, T2)

    def response(self, r):
        if r.status < 200:
            self.provisional = True
        else:
            self.done.set()
            self.ua.txs.pop(self.branch, None)
        self.on_response(r)


class SipUA:
    def __init__(self, on_invite, on_registered=None):
        load_env()
        e = os.environ
        self.server, self.user, self.password = e["SIP_SERVER"], e["SIP_USER"], e["SIP_PASSWORD"]
        self.auth_user = e.get("SIP_AUTH_USER", self.user)
        self.domain = e.get("SIP_DOMAIN", self.server)
        self.port = int(e.get("SIP_PORT", "5060"))
        self.expires = int(e.get("SIP_EXPIRES", "300"))
        self.idle_name = e.get("SIP_IDLE_NAME", self.user)
        self.on_invite, self.on_registered = on_invite, on_registered
        self.family, self.server_addr = self.resolve(e.get("SIP_FAMILY"))
        probe = socket.socket(self.family, socket.SOCK_DGRAM)
        probe.connect(self.server_addr)
        self.local_ip = probe.getsockname()[0]
        probe.close()
        self.sock = socket.socket(self.family, socket.SOCK_DGRAM)
        self.sock.bind(("::" if self.family == socket.AF_INET6 else "0.0.0.0", 0))
        self.local_port = self.sock.getsockname()[1]
        self.public = (self.local_ip, self.local_port)  # what the server sees (received/rport)
        self.txs, self.calls = {}, {}
        self.registered, self.reg_cseq, self.reg_callid = False, 0, uuid.uuid4().hex
        self.reg_tag = uuid.uuid4().hex[:10]
        self.running = True
        self.wlock = threading.Lock()
        threading.Thread(target=self.rx, daemon=True).start()
        threading.Thread(target=self.register_loop, daemon=True).start()

    def media_ip(self, fam):
        """Our address for media of this family: the public one the server sees (IPv4 behind a NAT)."""
        if fam == self.family:
            return self.public[0] if fam == socket.AF_INET else self.local_ip
        if fam == socket.AF_INET6:
            return self.local_ip
        if not hasattr(self, "_v4"):
            self._v4 = self.probe_v4()
        return self._v4

    def probe_v4(self):
        """Our public IPv4 address: an OPTIONS to the server over IPv4, its Via received= (or the local one)."""
        try:
            a = [i for i in socket.getaddrinfo(self.server, self.port, socket.AF_INET, socket.SOCK_DGRAM)][0][4][:2]
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.settimeout(3)
            s.connect(a)
            lip, lport = s.getsockname()[:2]
            m = Msg(f"OPTIONS sip:{self.domain} SIP/2.0",
                    [("via", f"SIP/2.0/UDP {lip}:{lport};branch=z9hG4bK{uuid.uuid4().hex[:16]};rport"),
                     ("max-forwards", "70"), ("from", f"<{self.aor()}>;tag={uuid.uuid4().hex[:8]}"),
                     ("to", f"<sip:{self.domain}>"), ("call-id", uuid.uuid4().hex), ("cseq", "1 OPTIONS")])
            s.send(m.build())
            r = Msg.parse(s.recv(4000))
            s.close()
            rec = re.search(r"received=([^;,\s]+)", r.get("via") or "")
            ip = rec.group(1) if rec else lip
            log(f"sip: public IPv4 {ip}")
            return ip
        except (OSError, IndexError) as e:
            log("sip: no IPv4:", e)
            return "0.0.0.0"

    def resolve(self, want):
        infos = socket.getaddrinfo(self.server, self.port, type=socket.SOCK_DGRAM)
        v6 = [i for i in infos if i[0] == socket.AF_INET6]
        v4 = [i for i in infos if i[0] == socket.AF_INET]
        if want != "4" and v6:
            try:
                s = socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)
                s.connect(v6[0][4])  # fails without an IPv6 route
                s.close()
                return socket.AF_INET6, v6[0][4][:2]
            except OSError:
                if want == "6":
                    raise
        if not v4:
            raise OSError("no address for " + self.server)
        return socket.AF_INET, v4[0][4][:2]

    # ---- transport
    def hostport(self, addr=None):
        ip, port = addr or self.public
        return (f"[{ip}]" if ":" in ip else ip) + f":{port}"

    def trace(self, d, data):
        """The SIP messages, to the log file only (credentials masked)."""
        t = data.decode(errors="replace")
        t = re.sub(r"(?im)^((?:proxy-)?authorization:).*$", r"\1 ...", t)
        log(f"sip {d}\n" + t.rstrip(), quiet=True)

    def send(self, msg, addr=None):
        self.trace(">>", msg.build())
        with self.wlock:
            try:
                self.sock.sendto(msg.build(), addr or self.server_addr)
            except OSError as e:
                log("sip: send:", e)

    def rx(self):
        while self.running:
            try:
                d, src = self.sock.recvfrom(65535)
            except OSError:
                return
            if not d.strip():
                continue  # keep-alive
            self.trace("<<", d)
            try:
                m = Msg.parse(d)
                if m.is_request:
                    self.request(m, src[:2])
                else:
                    br = re.search(r"branch=([^;,\s]+)", m.get("via") or "")
                    tx = self.txs.get(br.group(1)) if br else None
                    if tx:
                        tx.response(m)
                    elif m.method == "INVITE" and 200 <= m.status < 300:  # a retransmitted 2xx: ACK again
                        c = self.calls.get(m.get("call-id"))
                        if c:
                            c.ack(m)
            except Exception as e:
                log("sip: bad message:", e)

    def new_request(self, method, uri, from_, to, call_id, cseq, extra=(), body=b"", routes=()):
        h = [("via", f"SIP/2.0/UDP {self.hostport()};branch=z9hG4bK{uuid.uuid4().hex[:16]};rport"),
             ("max-forwards", "70")] + [("route", r) for r in routes] + [
                ("from", from_), ("to", to), ("call-id", call_id), ("cseq", f"{cseq} {method}"),
                ("user-agent", "esp-dect")] + list(extra)
        return Msg(f"{method} {uri} SIP/2.0", h, body)

    def response(self, req, code, reason, extra=(), body=b"", to_tag=None):
        h = [(k, v) for k, v in req.headers if k in ("via", "from", "call-id", "cseq", "record-route")]
        to = req.get("to") or ""
        if to_tag and ";tag=" not in to:
            to += ";tag=" + to_tag
        h.insert(2, ("to", to))
        return Msg(f"SIP/2.0 {code} {reason}", h + [("user-agent", "esp-dect")] + list(extra), body)

    def contact(self):
        return f"<sip:{self.user}@{self.hostport()};transport=udp>"

    def aor(self):
        return f"sip:{self.user}@{self.domain}"

    # ---- registration
    def register_loop(self):
        last_ka = 0
        while self.running:
            ok = self.register()
            wait = max(30, int(self.granted * 0.8)) if ok else 30
            end = time.time() + wait
            while self.running and time.time() < end:
                if time.time() - last_ka > 20 and self.family == socket.AF_INET:  # NAT keep-alive
                    with self.wlock:
                        self.sock.sendto(b"\r\n\r\n", self.server_addr)
                    last_ka = time.time()
                time.sleep(1)

    def register(self, expires=None):
        """One REGISTER (with a digest challenge round); True when the server accepted it."""
        expires = self.expires if expires is None else expires
        result, auth = {}, None
        for _ in range(3):
            self.reg_cseq += 1
            uri = f"sip:{self.domain}"
            m = self.new_request("REGISTER", uri, f"<{self.aor()}>;tag={self.reg_tag}", f"<{self.aor()}>",
                                 self.reg_callid, self.reg_cseq,
                                 [("contact", self.contact()), ("expires", str(expires))] + ([auth] if auth else []))
            done = threading.Event()

            def got(r):
                if r is None or r.status >= 200:
                    result["r"] = r
                    done.set()
            ClientTx(self, m, got)
            done.wait(40)
            r = result.get("r")
            if r is None:
                log("sip: no answer from", self.server)
                return self.set_registered(False)
            self.learn_public(r)
            if r.status in (401, 407):
                h = "www-authenticate" if r.status == 401 else "proxy-authenticate"
                auth = ("authorization" if r.status == 401 else "proxy-authorization",
                        digest("REGISTER", uri, self.auth_user, self.password, r.get(h)))
                continue
            if 200 <= r.status < 300:
                self.granted = expires
                for c in r.getall("contact"):
                    p = re.search(r"expires=(\d+)", c)
                    if p:
                        self.granted = int(p.group(1))
                if r.get("expires", ) and r.get("expires").isdigit() and not any("expires=" in c for c in r.getall("contact")):
                    self.granted = int(r.get("expires"))
                return self.set_registered(expires > 0)
            log("sip: registration failed:", r.first)
            return self.set_registered(False)
        return self.set_registered(False)

    granted = 300

    def learn_public(self, r):
        """received/rport of our Via: the address the server sees; used in Contact (behind a NAT)."""
        v = r.get("via") or ""
        rec, rp = re.search(r"received=([^;,\s]+)", v), re.search(r"rport=(\d+)", v)
        pub = (rec.group(1) if rec else self.public[0], int(rp.group(1)) if rp else self.public[1])
        if pub != self.public:
            log(f"sip: the server sees us as {self.hostport(pub)}")
            self.public = pub

    def set_registered(self, ok):
        if ok != self.registered:
            log(f"sip: {'registered as ' + self.user + ' at ' + self.server if ok else 'not registered'}")
        self.registered = ok
        if ok and self.on_registered:
            self.on_registered(self)
        return ok

    def stop(self):
        for c in list(self.calls.values()):
            c.stop()
        if self.registered:
            self.register(0)
        self.running = False

    # ---- requests from the server
    def request(self, m, src):
        meth = m.method
        cid = m.get("call-id")
        c = self.calls.get(cid)
        if meth == "INVITE":
            if c:  # a retransmission, or a re-INVITE in the call
                c.reinvite(m)
                return
            self.send(self.response(m, 100, "Trying"))
            c = SipCall(self, "in", invite=m)
            self.calls[cid] = c
            if not self.on_invite(c):
                c.reject(486, "Busy Here")
        elif meth == "ACK":
            if c:
                c.acked = True
                if m.body:  # the INVITE had no offer: our 200 OK was the offer, this the answer
                    c.offer(m.body)
        elif meth == "CANCEL":
            self.send(self.response(m, 200, "OK"))
            if c:
                c.cancelled()
        elif meth == "BYE":
            self.send(self.response(m, 200, "OK", to_tag=c.local_tag if c else None))
            if c:
                c.remote_hangup()
        elif meth in ("OPTIONS", "NOTIFY", "INFO", "MESSAGE", "UPDATE"):
            self.send(self.response(m, 200, "OK", [("allow", "INVITE, ACK, CANCEL, BYE, OPTIONS, INFO")]))
        else:
            self.send(self.response(m, 405, "Method Not Allowed"))

    def call(self, number):
        """An outgoing call; the SipCall service (it plays the ringback, then the far end)."""
        c = SipCall(self, "out", number=number)
        self.calls[c.call_id] = c
        c.invite()
        return c


class SipCall(Service):
    """A SIP call as the service of the handset's call. Incoming: answer() when the handset picks up."""
    name = "sip"

    def __init__(self, ua, direction, invite=None, number=""):
        self.ua, self.dir = ua, direction
        self.state = "new"  # new, ringing, early, up, ended
        self.local_tag = uuid.uuid4().hex[:10]
        fam = ua.family
        if invite and invite.body:  # the caller's media may be IPv4 even when we signal over IPv6
            a = parse_sdp(invite.body)[0]
            if a and ":" not in a:
                fam = socket.AF_INET
        self.media_ip = ua.media_ip(fam)
        self.rtp = Rtp(fam, "::" if fam == socket.AF_INET6 else "0.0.0.0")
        self.acked, self.done = False, False
        self.ringback, self.busy = None, None
        self.tx = None
        self.on_end = None  # set by the bridge: the far end went away before the handset answered
        if invite:
            self.invite_msg = invite
            self.call_id = invite.get("call-id")
            self.display, self.number = caller_of(invite.get("from") or "")
            self.remote_target = uri_of(invite.get("contact") or invite.get("from"))
            self.routes = invite.getall("record-route")
            self.local_uri = invite.get("to")
            self.remote_uri = invite.get("from")
            self.cseq = 1
            self.offer(invite.body)
        else:
            self.number, self.display = number, ""
            self.call_id = uuid.uuid4().hex
            self.remote_target = f"sip:{number}@{ua.domain}"
            self.routes = []
            self.local_uri = f"<{ua.aor()}>"
            self.remote_uri = f"<sip:{number}@{ua.domain}>"
            self.cseq = 0
        self.remote_tag = None

    # ---- SDP
    def sdp(self):
        ip = self.media_ip
        fam = "IP6" if ":" in ip else "IP4"
        sid = random.getrandbits(31)
        pts = [self.rtp.pt] if self.state != "new" or self.dir == "in" else [8, 0]
        body = (f"v=0\r\no=esp-dect {sid} {sid} IN {fam} {ip}\r\ns=esp-dect\r\nc=IN {fam} {ip}\r\nt=0 0\r\n"
                f"m=audio {self.rtp.port} RTP/AVP {' '.join(map(str, pts))} 101\r\n" +
                "".join(f"a=rtpmap:{p} {G711[p][0]}/8000\r\n" for p in pts) +
                "a=rtpmap:101 telephone-event/8000\r\na=fmtp:101 0-15\r\na=ptime:20\r\na=sendrecv\r\n")
        return body.encode()

    def offer(self, body):
        """Take the far end's SDP (offer or answer); False if it has no codec of ours."""
        if not body:
            return True
        addr, port, pts, te = parse_sdp(body)
        # A-law first when offered: a European far end is A-law, and a server that does not transcode passes no
        # audio between an A-law and a mu-law leg (Yate offered "0 8", the bridge took mu-law: silence)
        pt = 8 if 8 in pts else next((p for p in pts if p in G711), None)
        log(f"sip: media {addr} port {port} {G711[pt][0] if pt is not None else 'no common codec'}"
            f"{' dtmf' if te is not None else ''}; ours {self.media_ip} port {self.rtp.port}")
        if pt is None:
            return False
        self.rtp.set_remote(addr, port, pt, te)
        return True

    # ---- incoming
    def resp(self, code, reason, sdp=False):
        extra = [("contact", self.ua.contact())]
        if sdp:
            extra.append(("content-type", "application/sdp"))
        return self.ua.response(self.invite_msg, code, reason, extra, self.sdp() if sdp else b"",
                                to_tag=self.local_tag)

    def ringing(self):
        if self.state == "new":
            self.state = "ringing"
            self.ua.send(self.resp(180, "Ringing"))

    def reject(self, code, reason):
        if self.state in ("new", "ringing"):
            self.ua.send(self.resp(code, reason))
        self.end()

    def answer(self):
        """The handset picked up: 200 OK with our SDP, resent until the ACK."""
        if self.state not in ("new", "ringing"):
            self.done = True  # the caller gave up just now: the bridge hangs up
            return
        if not self.offer(self.invite_msg.body):
            return self.reject(488, "Not Acceptable Here")
        self.state = "up"
        ok = self.resp(200, "OK", sdp=True)

        def resend():
            t, start = T1, time.time()
            while not self.acked and self.state == "up" and time.time() - start < 32:
                self.ua.send(ok)
                time.sleep(t)
                t = min(2 * t, T2)
            if not self.acked and self.state == "up":
                log("sip: no ACK for our 200 OK")
                self.bye()
        threading.Thread(target=resend, daemon=True).start()
        log(f"sip: answered {self.number}")

    def reinvite(self, m):
        if m.cseq()[0] == self.invite_msg.cseq()[0]:  # retransmission of the first INVITE
            if self.state == "ringing":
                self.ua.send(self.resp(180, "Ringing"))
            return
        self.offer(m.body)
        self.ua.send(self.ua.response(m, 200, "OK", [("contact", self.ua.contact()),
                                                     ("content-type", "application/sdp")], self.sdp(),
                                      to_tag=self.local_tag))

    def cancelled(self):
        if self.state in ("new", "ringing"):
            self.ua.send(self.resp(487, "Request Terminated"))
            log(f"sip: {self.number} gave up")
            self.end()
            if self.on_end:
                self.on_end()

    def not_answered(self):
        """The handset did not pick up (or could not be reached)."""
        if self.state in ("new", "ringing"):
            self.reject(480, "Temporarily Unavailable")

    # ---- outgoing
    def invite(self, auth=None):
        self.cseq += 1
        m = self.ua.new_request("INVITE", self.remote_target, f"{self.local_uri};tag={self.local_tag}",
                                self.remote_uri, self.call_id, self.cseq,
                                [("contact", self.ua.contact()), ("content-type", "application/sdp"),
                                 ("allow", "INVITE, ACK, CANCEL, BYE, OPTIONS, INFO")] + ([auth] if auth else []),
                                self.sdp())
        self.invite_req = m
        self.authed = auth is not None
        self.tx = ClientTx(self.ua, m, self.invite_response)
        self.ringback = tone([425], 5.0, on=1.0, off=4.0)
        self.rb_pos = 0
        log(f"sip: calling {self.number}")

    def invite_response(self, r):
        if r is None:
            log("sip: no answer to INVITE")
            return self.failed()
        if r.status < 200:
            self.remote_tag = r.tag("to") or self.remote_tag
            if r.body and self.offer(r.body):
                self.state = "early"  # early media: the far end's ringback or announcement
                self.ringback = None
            elif r.status == 180 and self.state == "new":
                self.state = "ringing"
            return
        self.ack(r)
        if r.status in (401, 407) and not self.authed:
            h = "www-authenticate" if r.status == 401 else "proxy-authenticate"
            return self.invite(("authorization" if r.status == 401 else "proxy-authorization",
                                digest("INVITE", self.remote_target, self.ua.auth_user, self.ua.password, r.get(h))))
        if 200 <= r.status < 300:
            if self.state == "ended":  # it was cancelled but answered anyway
                return self.bye()
            self.remote_tag = r.tag("to")
            self.remote_target = uri_of(r.get("contact") or self.remote_target)
            self.routes = list(reversed(r.getall("record-route")))
            self.offer(r.body)
            self.state, self.ringback = "up", None
            log(f"sip: {self.number} answered")
            return
        log(f"sip: call to {self.number}: {r.first[8:]}")
        self.failed()

    def failed(self):
        if self.state != "ended":
            self.state = "ended"
            self.ringback = None
            self.busy = tone([425], 4.8, on=0.48, off=0.48)
            self.busy_pos = 0

    def ack(self, r):
        """ACK a final response to our INVITE (2xx: in the dialog; else: the same transaction)."""
        if self.dir != "out":
            return
        if 200 <= r.status < 300:
            routes = list(reversed(r.getall("record-route")))
            target = uri_of(r.get("contact") or self.remote_target)
            m = self.ua.new_request("ACK", target, f"{self.local_uri};tag={self.local_tag}", r.get("to"),
                                    self.call_id, self.cseq, routes=routes)
        else:
            m = Msg(f"ACK {self.remote_target} SIP/2.0",
                    [("via", self.invite_req.get("via")), ("max-forwards", "70"),
                     ("from", self.invite_req.get("from")), ("to", r.get("to")), ("call-id", self.call_id),
                     ("cseq", f"{self.cseq} ACK")])
        self.ua.send(m)

    # ---- both
    def bye(self, auth=None):
        self.cseq += 1
        to = self.remote_uri + (f";tag={self.remote_tag}" if self.remote_tag and "tag=" not in self.remote_uri else "")
        m = self.ua.new_request("BYE", self.remote_target, f"{self.local_uri};tag={self.local_tag}", to,
                                self.call_id, self.cseq, [auth] if auth else [], routes=self.routes)

        def got(r):
            if r is None:
                log("sip: no answer to BYE")
            elif r.status in (401, 407) and not auth:  # the proxy wants our credentials for this too
                h = "www-authenticate" if r.status == 401 else "proxy-authenticate"
                self.bye(("authorization" if r.status == 401 else "proxy-authorization",
                          digest("BYE", self.remote_target, self.ua.auth_user, self.ua.password, r.get(h))))
            elif r.status >= 300:
                log("sip: BYE:", r.first[8:])
        ClientTx(self.ua, m, got)
        self.end()

    def cancel(self):
        m = Msg(f"CANCEL {self.remote_target} SIP/2.0",
                [("via", self.invite_req.get("via")), ("max-forwards", "70"), ("from", self.invite_req.get("from")),
                 ("to", self.invite_req.get("to")), ("call-id", self.call_id), ("cseq", f"{self.cseq} CANCEL")])
        ClientTx(self.ua, m, lambda r: None)
        self.end()

    def remote_hangup(self):
        log(f"sip: {self.number} hung up")
        self.end()
        self.done = True

    def end(self):
        if self.rtp.running:
            log(f"sip: call {self.number}: rtp sent {self.rtp.n_out}, received {self.rtp.n_in}")
        if self.state != "ended" or self.rtp.running:
            self.state = "ended"
            self.rtp.close()
            self.ua.calls.pop(self.call_id, None)

    # ---- Service: the handset's side
    def frame(self, up):
        if self.busy is not None:
            out = self.busy[self.busy_pos:self.busy_pos + FRAME]
            self.busy_pos += FRAME
            if len(out) < FRAME:
                self.done = True
                return np.zeros(FRAME, np.int16)
            return out
        if self.state in ("up", "early"):
            self.rtp.push(up)
            return self.rtp.pull()
        if self.ringback is not None:
            out = self.ringback[self.rb_pos:self.rb_pos + FRAME]
            self.rb_pos = (self.rb_pos + FRAME) % len(self.ringback)
            return out if len(out) == FRAME else np.zeros(FRAME, np.int16)
        return np.zeros(FRAME, np.int16)

    def key(self, k):
        if self.state == "up":
            self.rtp.dtmf(k)
        return True

    def stop(self):
        """The handset hung up."""
        if self.state == "up":
            self.bye()
        elif self.dir == "out" and self.state in ("new", "ringing", "early"):
            self.cancel()
        elif self.dir == "in" and self.state in ("new", "ringing"):
            self.reject(480, "Temporarily Unavailable")
        else:
            self.end()
