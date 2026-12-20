# SPDX-License-Identifier: AGPL-3.0-or-later
"""What a call runs: gets the handset's audio (80 samples per 10 ms frame), returns the audio to send."""
import math, queue, subprocess, threading, time, urllib.request

import numpy as np

from .audio import tone
from .config import FRAME, log
from .hass import Hass, configured


def background(fn, *a):
    threading.Thread(target=fn, args=a, daemon=True).start()


class Service:
    name = "?"
    done = False  # True: the bridge hangs up

    def frame(self, up):
        return np.zeros(FRAME, np.int16)

    def key(self, k):
        """A keypad key during the call; True if the service used it (else digits switch to that number)."""
        return False

    def stop(self):
        pass


class Player(Service):
    """Plays queued PCM; silence when empty."""

    def __init__(self):
        self.buf = np.zeros(0, np.int16)
        self.lock = threading.Lock()

    def play(self, pcm):
        with self.lock:
            self.buf = np.concatenate([self.buf, pcm.astype(np.int16)])

    def clear(self):
        with self.lock:
            self.buf = np.zeros(0, np.int16)

    def playing(self):
        return len(self.buf) > 0

    def frame(self, up):
        with self.lock:
            out, self.buf = self.buf[:FRAME], self.buf[FRAME:]
        if len(out) < FRAME:
            out = np.concatenate([out, np.zeros(FRAME - len(out), np.int16)])
        return out


class Echo(Service):
    name = "echo"

    def __init__(self, delay=0.3):
        self.q = [np.zeros(FRAME, np.int16)] * int(delay * 100)

    def frame(self, up):
        self.q.append(up)
        return self.q.pop(0)


class Tone(Player):
    name = "tone"

    def frame(self, up):
        if not self.playing():
            self.play(np.concatenate([tone([440], 0.5), tone([660], 0.5)]))
        return super().frame(up)


class Busy(Player):
    """Busy tone (425 Hz, 0.48 s on/off), then the bridge hangs up."""
    name = "busy"

    def __init__(self):
        super().__init__()
        self.play(tone([425], 4.8, on=0.48, off=0.48))

    def frame(self, up):
        out = super().frame(up)
        self.done = not self.playing()
        return out


# ---------------------------------------------------------------- speech
_tts_cache = {}


def say_pcm(text):
    """Piper (via Home Assistant) for a prompt, cached; a beep when Home Assistant is not set up or fails."""
    if text in _tts_cache:
        return _tts_cache[text]
    if configured():
        try:
            _tts_cache[text] = Hass().tts(text)
            return _tts_cache[text]
        except Exception as e:
            log("tts failed:", e)
    return tone([660], 0.2)


class Say(Player):
    """Speaks a text (then stays silent)."""
    name = "say"

    def __init__(self, text):
        super().__init__()
        self.started = False
        background(self.run, text)

    def run(self, text):
        self.play(say_pcm(text))
        self.started = True

    def over(self):
        return self.started and not self.playing()


class HaCall(Say):
    """A Home Assistant service call, then a spoken confirmation."""
    name = "ha-service"

    def __init__(self, service, data=None, say="Done."):
        self.service, self.data = service, data
        super().__init__(say)

    def run(self, text):
        try:
            Hass().call(self.service, self.data)
        except Exception as e:
            log("ha service failed:", e)
            text = "That did not work."
        super().run(text)


class Assist(Player):
    """Conversation with Home Assistant, turn after turn while the call lasts: beep, speak, it answers.
    # sends the request at once, * skips the answer."""
    name = "assist"

    def __init__(self):
        super().__init__()
        self.ha = Hass()
        self.mic = queue.Queue()
        self.running = True
        background(self.run)

    def frame(self, up):
        out = super().frame(up)
        if not self.playing():  # no listening to our own answer
            self.mic.put(up)
        return out

    def key(self, k):
        if k == "#":
            self.mic.put("end")
            return True
        if k == "*":
            self.clear()
            self.mic.put("skip")
            return True
        return False

    def stop(self):
        self.running = False
        self.mic.put(None)

    def listen(self):
        """One utterance (8 kHz PCM) by level: starts above the noise floor, ends after 0.8 s quiet, 12 s, or #."""
        floor, got, speech, quiet = 200.0, [], False, 0
        while True:
            up = self.mic.get()
            if up is None:
                return None
            if isinstance(up, str):
                if up == "end" and got:  # # (also before the level said "speech": take what there is)
                    return np.concatenate(got)
                continue
            rms = math.sqrt(float(np.mean(up.astype(np.float32) ** 2)))
            if not speech:
                floor = 0.95 * floor + 0.05 * rms if rms < 3 * floor else floor
                got = (got + [up])[-30:]  # keep 0.3 s before the start
                speech = rms > max(400.0, 4 * floor)
                continue
            got.append(up)
            quiet = quiet + 1 if rms < max(300.0, 2.5 * floor) else 0
            if quiet > 80 or len(got) > 1200:
                return np.concatenate(got)

    def run(self):
        conv = None
        self.play(np.concatenate([tone([660], 0.1), np.zeros(400, np.int16), tone([880], 0.12)]))
        while self.running:
            utt = self.listen()
            if utt is None:
                return
            try:
                t0 = time.time()
                text = self.ha.stt(utt)
                log(f"assist: heard {text!r} ({len(utt) / 8000:.1f} s, stt {time.time() - t0:.1f} s)")
                if not text:
                    self.play(tone([300], 0.25))
                    continue
                reply, conv = self.ha.converse(text, conv)
                log("assist: answer", repr(reply))
                self.play(self.ha.tts(reply))
            except Exception as e:
                log("assist: error:", e)
                self.play(tone([300, 200], 0.6))
            while self.playing() and self.running:
                time.sleep(0.05)
            while not self.mic.empty():  # what came in while it spoke
                if self.mic.get_nowait() is None:
                    return
            self.play(tone([880], 0.12))


# ---------------------------------------------------------------- web radio
def resolve_playlist(url):
    """.m3u / .pls: the first stream URL in it; anything else as it is."""
    if not url.lower().split("?")[0].endswith((".m3u", ".pls")):
        return url
    req = urllib.request.Request(url, headers={"User-Agent": "dect-bridge"})
    text = urllib.request.urlopen(req, timeout=10).read().decode(errors="replace")
    for line in text.splitlines():
        line = line.strip()
        if line.lower().startswith("file") and "=" in line:
            line = line.split("=", 1)[1].strip()
        if line.startswith(("http://", "https://")):
            return line
    raise ValueError("no stream URL in playlist " + url)


class Stream(Player):
    """Internet radio / audio URL through ffmpeg at 8 kHz; the title is announced first."""
    name = "stream"

    def __init__(self, url, title=None, level=0.6):
        super().__init__()
        self.url, self.title, self.level = url, title, level
        self.proc = None
        self.running = True
        background(self.run)

    def run(self):
        if self.title:
            self.play(say_pcm(self.title))
        try:
            url = resolve_playlist(self.url)
        except Exception as e:
            log("stream:", e)
            self.play(tone([300, 200], 0.6))
            return
        log("stream:", url)
        self.proc = subprocess.Popen(["ffmpeg", "-hide_banner", "-loglevel", "error", "-reconnect", "1",
                                      "-reconnect_streamed", "1", "-i", url, "-f", "s16le", "-ac", "1", "-ar", "8000",
                                      "-af", "highpass=f=200,lowpass=f=3400", "pipe:1"], stdout=subprocess.PIPE)
        while self.running:
            if len(self.buf) > 8000 * 2:  # keep at most 2 s queued: ffmpeg waits on the pipe
                time.sleep(0.05)
                continue
            d = self.proc.stdout.read(1600)
            if not d:
                break
            self.play((np.frombuffer(d[:len(d) // 2 * 2], np.int16) * self.level).astype(np.int16))
        self.proc.kill()

    def stop(self):
        self.running = False
        if self.proc:
            self.proc.kill()


# ---------------------------------------------------------------- spoken menus (IVR)
class Menu(Player):
    """Spoken menu: a key picks an option (any dial plan entry); * goes back from the option, 0 repeats.
    options: {"1": entry, ...}; build makes the options' services."""
    name = "menu"

    def __init__(self, prompt, options, build):
        super().__init__()
        self.prompt, self.options, self.build = prompt, options, build
        self.child = None
        self.announce()

    def announce(self):
        self.clear()
        background(lambda: self.play(say_pcm(self.prompt)))

    def frame(self, up):
        if self.child:
            out = self.child.frame(up)
            if isinstance(self.child, Say) and self.child.over():
                self.child = None  # a spoken confirmation is over: the menu takes keys again
            return out
        return super().frame(up)

    def key(self, k):
        if isinstance(self.child, Say):  # a key during a confirmation: the key is for the menu
            self.child.stop()
            self.child = None
        if self.child:
            if self.child.key(k):
                return True
            if k == "*":
                self.child.stop()
                self.child = None
                self.announce()
            return True
        if k == "0" and "0" not in self.options:
            self.announce()
        elif k in self.options:
            self.clear()
            self.child = self.build(self.options[k])
        return True

    def stop(self):
        if self.child:
            self.child.stop()


class Entities(Menu):
    """Spoken menu of Home Assistant entities of one domain: 1-8 toggle (or service), 9 next page, 0 repeat."""
    name = "entities"
    PAGE = 8

    def __init__(self, domain, title=None, service="toggle"):
        self.domain, self.service, self.title, self.page = domain, service, title or domain, 0
        try:
            self.ents = [list(e) for e in Hass().entities(domain)]
        except Exception as e:
            log("entities:", e)
            self.ents = []
        super().__init__(self.make_prompt(), {}, None)

    def page_ents(self):
        return self.ents[self.page * self.PAGE:(self.page + 1) * self.PAGE]

    def make_prompt(self):
        parts = [f"{self.title}." if self.page == 0 else "Next page."]
        parts += [f"{n}: {nm}, {st}." for n, (_, nm, st) in enumerate(self.page_ents(), 1)]
        if len(self.ents) > (self.page + 1) * self.PAGE:
            parts.append("9: more.")
        if not self.ents:
            parts.append("Nothing found.")
        return " ".join(parts)

    def key(self, k):
        if isinstance(self.child, Say):
            self.child.stop()
            self.child = None
        if k == "9" and len(self.ents) > (self.page + 1) * self.PAGE:
            self.page += 1
        elif k == "*":
            if not self.page:
                return False  # first page: back to the menu above
            self.page -= 1
        elif k.isdigit() and 1 <= int(k) <= len(self.page_ents()):
            e = self.page_ents()[int(k) - 1]
            self.clear()
            self.child = HaCall(f"{self.domain}.{self.service}", {"entity_id": e[0]}, f"{e[1]}: done.")
            e[2] = {"on": "off", "off": "on"}.get(e[2], e[2])
            return True
        elif k != "0":
            return True
        self.prompt = self.make_prompt()
        self.announce()
        return True
