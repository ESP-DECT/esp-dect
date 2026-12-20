# SPDX-License-Identifier: AGPL-3.0-or-later
"""HTTP control of the base station and the handset (JSON in and out; e.g. Home Assistant rest_command).

    GET  /status                       {"state": idle|paging|ringing|call, "number", "service", "call_seconds", ...}
    GET  /events?since=ID              what happened (keys, calls, handset messages): {"events": [...], "last": ID}
    POST /ring    {"number", "name", "service", "ies"}   ring the handset; it shows name (or number); when answered
                                       service runs (dial plan number or entry; default Assist). ies: hex, the raw
                                       CC-SETUP IEs after <<BASIC-SERVICE>> (experiments)
    POST /hangup
    POST /play    {"number"} or {"entry"}   run this in the current call (e.g. {"number": "666"}, or
                                       {"entry": {"type": "say", "text": "Someone is at the door"}})
    POST /say     {"text"}              speak in the current call
    POST /display {"text"}              text on the handset's screen in the current call ("\\f" clears; the A415
                                       shows one line of 12 characters)
    POST /info    {"hex"}               raw CC-INFO IEs in the current call
    POST /nwk     {"hex"}               a raw NWK message to the handset (protocol discriminator/TI, type, IEs)
    POST /standby {"text"}              the Gigaset handset's standby text (it keeps it; 12 characters); sent at
                                       once if the handset has a link, else over a page without ringing
    POST /gigaset/display {"text"}      Siemens/Gigaset vendor-display request in the current call
    POST /gigaset/name {"name"}         proprietary handset-name request
    POST /gigaset/time                  proprietary time/date request
    POST /gigaset/prefixes {...}        proprietary dialing-prefix settings
    POST /gigaset/missed-calls {"count"} standard and proprietary missed-call notifications
    POST /gigaset/missed-call {...}     short unanswered call experiment
    POST /gigaset/menu                  ring and open the configured screen service when answered
    POST /gigaset/phonebook-probe       contacts List Access capability probe
    POST /gigaset/ringtone-probe        LDS/SUOTA capability probe; transfers no file

With BRIDGE_TOKEN set (state/bridge.env), every request needs "Authorization: Bearer <token>"."""
import datetime, json, os, threading, urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import dialplan, gigaset, ies
from .config import log


class ApiError(Exception):
    def __init__(self, code, msg):
        super().__init__(msg)
        self.code = code


def routes(br):
    def need_call():
        if br.state() != "call":
            raise ApiError(409, "no call")

    def need_call_link():
        if br.state() not in ("ringing", "call"):
            raise ApiError(409, "no call")

    def hexarg(q, key="hex"):
        try:
            return bytes.fromhex(str(q.get(key, "")))
        except ValueError:
            raise ApiError(400, f"{key}: not hex")

    def ring(q):
        raw = hexarg(q, "ies") if q.get("ies") else None
        if not br.ring(str(q.get("number", "")), str(q.get("name", "")), q.get("service"), raw):
            raise ApiError(409, f"cannot ring now ({br.state()})")

    def play(q):
        need_call()
        entry = q.get("entry") or q.get("number")
        if not entry:
            raise ApiError(400, "number or entry")
        with br.lock:
            br.start(entry, "api")

    def say(q):
        play({"entry": {"type": "say", "text": str(q.get("text", ""))}})

    def display(q):
        need_call()
        br.esp.display(str(q.get("text", "")))

    def info(q):
        need_call()
        br.esp.info(hexarg(q))

    def nwk(q):
        br.esp.nwk(hexarg(q))

    def gigaset_display(q):
        need_call_link()
        if not br.gigaset_facility(gigaset.vendor_display, str(q.get("text", "")),
                                   clear=bool(q.get("clear", True)), next_row=bool(q.get("next_row", False))):
            raise ApiError(409, "no call")

    def gigaset_display_rows(q):
        need_call_link()
        rows = q.get("rows")
        if not isinstance(rows, list) or not rows:
            raise ApiError(400, "rows must be a non-empty array")
        if not br.gigaset_facility(gigaset.vendor_display_rows, rows):
            raise ApiError(409, "no call")

    def gigaset_menu(q):
        entry = q.get("entry") or dialplan.lookup("service")
        if not isinstance(entry, dict) or entry.get("type") != "screen":
            raise ApiError(400, "entry must be a screen service")
        entry = dict(entry)
        # The A415's vendor display command changes its stored idle text. Keep
        # this menu on the call-associated MULTI-DISPLAY path so it clears on exit.
        entry["gigaset"] = False
        if not br.ring(str(q.get("number", "Menu")), str(q.get("name", "")), entry):
            raise ApiError(409, f"cannot ring now ({br.state()})")

    def gigaset_name(q):
        need_call_link()
        if not br.gigaset_facility(gigaset.handset_name, str(q.get("name", ""))):
            raise ApiError(409, "no call")

    def gigaset_time(q):
        need_call_link()
        when = None
        if "time" in q:
            try:
                hour, minute = map(int, str(q["time"]).split(":"))
                when = datetime.datetime.now().replace(hour=hour, minute=minute, second=0, microsecond=0)
            except (TypeError, ValueError):
                raise ApiError(400, "time must be HH:MM")
        if not br.gigaset_facility(gigaset.time_date, when):
            raise ApiError(409, "no call")

    def gigaset_prefixes(q):
        need_call_link()
        try:
            ok = br.gigaset_facility(gigaset.prefixes, q.get("national", "0"), q.get("international", "00"),
                                 q.get("area", ""), q.get("country", ""))
        except (UnicodeError, ValueError) as e:
            raise ApiError(400, str(e))
        if not ok:
            raise ApiError(409, "no call")

    def missed_calls(q):
        need_call_link()
        try:
            count = int(q.get("count", 1))
            if not br.notify_missed_calls(count, bool(q.get("new", True))):
                raise ApiError(409, "no call")
        except ValueError as e:
            raise ApiError(400, str(e))

    def missed_list_probe(q):
        need_call_link()
        try:
            unread = int(q.get("unread", 1))
            total = int(q.get("total", unread))
            br.esp.ciss_facility(gigaset.missed_list_change(unread, total))
        except (TypeError, ValueError) as e:
            raise ApiError(400, str(e))

    def missed_call(q):
        """Place a bounded unanswered call; handset list behavior is model-specific."""
        try:
            seconds = float(q.get("seconds", 3))
        except (TypeError, ValueError):
            raise ApiError(400, "seconds must be a number")
        if not 1 <= seconds <= 15:
            raise ApiError(400, "seconds must be between 1 and 15")
        if not br.ring(str(q.get("number", "Unknown")), str(q.get("name", "")),
                       hangup_after=seconds):
            raise ApiError(409, f"cannot ring now ({br.state()})")

    def ringtone_probe(q):
        need_call_link()
        # An availability notification and an empty LDS/SUOTA query are enough
        # to distinguish rejection/ignore/response without transferring data.
        br.esp.ciss_facility(gigaset.software_update_notification())
        br.esp.ciss_facility(gigaset.suota_probe())
        br.note("gigaset ringtone/SUOTA capability probe sent")

    def phonebook_probe(q):
        need_call_link()
        br.esp.ciss_facility(gigaset.phonebook_probe())
        br.note("gigaset phonebook/List Access capability probe sent")

    def standby(q):
        text = str(q.get("text", ""))[:12]
        if not text:
            raise ApiError(400, "text")
        with br.lock:
            br.idle_name_sent = None if text != br.idle_name_sent else text
            br.link_t = 0
            br.set_idle_name(text)

    def events(q):
        since = int(q.get("since", 0) or 0)
        ev = [{"id": i, "t": round(t, 2), "text": x} for i, t, x in list(br.events) if i > since]
        return {"events": ev, "last": br.event_id}

    return {
        ("GET", "/status"): lambda q: br.status(),
        ("GET", "/events"): events,
        ("POST", "/ring"): ring,
        ("POST", "/hangup"): lambda q: br.hangup(),
        ("POST", "/play"): play,
        ("POST", "/say"): say,
        ("POST", "/display"): display,
        ("POST", "/info"): info,
        ("POST", "/nwk"): nwk,
        ("POST", "/standby"): standby,
        ("POST", "/gigaset/display"): gigaset_display,
        ("POST", "/gigaset/display-rows"): gigaset_display_rows,
        ("POST", "/gigaset/menu"): gigaset_menu,
        ("POST", "/gigaset/name"): gigaset_name,
        ("POST", "/gigaset/time"): gigaset_time,
        ("POST", "/gigaset/prefixes"): gigaset_prefixes,
        ("POST", "/gigaset/missed-calls"): missed_calls,
        ("POST", "/gigaset/missed-list-probe"): missed_list_probe,
        ("POST", "/gigaset/missed-call"): missed_call,
        ("POST", "/gigaset/ringtone-probe"): ringtone_probe,
        ("POST", "/gigaset/phonebook-probe"): phonebook_probe,
    }


def start(br, port, bind="127.0.0.1"):
    token = os.environ.get("BRIDGE_TOKEN")
    table = routes(br)

    class H(BaseHTTPRequestHandler):
        def handle_one(self, method):
            url = urllib.parse.urlsplit(self.path)
            q = dict(urllib.parse.parse_qsl(url.query))
            try:
                if token and self.headers.get("Authorization") != "Bearer " + token:
                    raise ApiError(401, "token")
                fn = table.get((method, url.path))
                if not fn:
                    raise ApiError(404, "no such endpoint")
                if method == "POST":
                    body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
                    try:
                        q.update(json.loads(body or b"{}"))
                    except ValueError:
                        raise ApiError(400, "body: not JSON")
                out, code = fn(q) or {}, 200
                out.setdefault("ok", True)
            except ApiError as e:
                out, code = {"ok": False, "error": str(e)}, e.code
            except Exception as e:
                log("http:", e)
                out, code = {"ok": False, "error": str(e)}, 500
            b = json.dumps(out).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            self.handle_one("GET")

        def do_POST(self):
            self.handle_one("POST")

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer((bind, port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log(f"http control on {bind}:{port}" + ("" if token or bind.startswith("127.") else " (no BRIDGE_TOKEN: anyone on the network may use it)"))
    return srv
