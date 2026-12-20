# SPDX-License-Identifier: AGPL-3.0-or-later
"""Menus on the handset's display (<<MULTI-DISPLAY>> in CC-INFO), driven by its keys.

The Gigaset A415 shows one line of 12 characters: no line feed, no wrap (past the end the last column is
overwritten); its TERMINAL-CAPABILITY says the same (1 line, 12 stored characters). So a screen shows one item:
# steps to the next, a digit picks an item, * goes back."""
import numpy as np

from . import gigaset
from .config import FRAME, log
from .hass import Hass
from .ies import CLEAR
from .services import Service, background


class Screen(Service):
    """items: {"1": {"label": "...", <dial plan entry>}, ...}. Items: screen (submenu), entities, service (a Home
    Assistant service call; the line shows the result), or any audio entry (radio, assist, ...), which then plays."""
    name = "screen"

    def __init__(self, esp, build, title, items, width=12, rich=False):
        self.esp, self.build, self.title, self.items, self.width, self.rich = esp, build, title, items, width, rich
        self.gigaset_sequence = 0
        self.pos, self.child, self.audio = 0, None, None
        self.draw()

    def lines(self):
        """[(key, text)] in the order # steps through."""
        return [(k, f"{k} {v.get('label', k)}") for k, v in sorted(self.items.items())]

    def show(self, text):
        shown = text[:self.width]
        if self.rich:
            # Do not also send <<MULTI-DISPLAY>> here: it would conceal whether
            # this handset accepted the vendor-specific display command.
            self.esp.ciss_facility(gigaset.vendor_display(shown, self.gigaset_sequence))
            self.gigaset_sequence = (self.gigaset_sequence + 1) & 0xff
        else:
            self.esp.display(CLEAR + shown)

    def draw(self):
        ls = self.lines()
        if not ls:
            return self.show(self.title + ": empty")
        self.pos %= len(ls)
        self.show(ls[self.pos][1])

    def frame(self, up):
        live = self.child or self.audio
        return live.frame(up) if live else np.zeros(FRAME, np.int16)

    def key(self, k):
        if self.child:
            if not self.child.key(k) and k == "*":
                self.child.stop()
                self.child = None
                self.draw()
            return True
        if k == "*":
            if not self.audio:
                return False  # top: the screen above (or the bridge) takes it
            self.audio.stop()
            self.audio = None
            self.draw()
        elif k == "#":
            self.pos += 1
            self.draw()
        else:
            keys = [x for x, _ in self.lines()]
            if k in keys:
                self.pos = keys.index(k)
                self.pick(k)
        return True

    def pick(self, k):
        e = self.items[k]
        t = e.get("type")
        if t in ("screen", "entities"):
            self.child = self.build(e, width=self.width, rich=self.rich)
        elif t == "service":
            def go():
                try:
                    Hass().call(e["service"], e.get("data"))
                    self.show("ok " + e.get("label", ""))
                except Exception as ex:
                    log("screen service:", ex)
                    self.show("failed")
            background(go)
        else:  # audio: radio, assist, echo, tone, say
            if self.audio:
                self.audio.stop()
            self.audio = self.build(e)
            self.show("> " + e.get("label", t))

    def stop(self):
        for c in (self.child, self.audio):
            if c:
                c.stop()


class ScreenEntities(Screen):
    """Home Assistant entities of a domain, one per line: "1*Kitchen" (* = on). # next, a digit toggles that entity
    (or runs service on it), * back. labels {"light.x": "Short"}: names that fit, and only those entities, in order."""
    name = "screen-entities"

    def __init__(self, esp, build, domain, title, service="toggle", width=12, labels=None, rich=False):
        self.domain, self.service, self.labels = domain, service, labels or {}
        self.ents = []
        super().__init__(esp, build, title, {}, width, rich)
        self.show(title + " ...")
        background(self.refresh)

    def refresh(self):
        try:
            ents = Hass().entities(self.domain)
        except Exception as e:
            log("screen entities:", e)
            return self.show("HA failed")
        if self.labels:
            by = {e[0]: e for e in ents}
            ents = [by[k] for k in self.labels if k in by]
        self.ents = ents[:10]  # keys 1-9, 0
        self.draw()

    def lines(self):
        return [(str(n % 10), f"{n % 10}{'*' if st == 'on' else ' '}{self.labels.get(eid, nm)}")
                for n, (eid, nm, st) in enumerate(self.ents, 1)]

    def key(self, k):
        if not k.isdigit():
            return super().key(k)
        i = (int(k) or 10) - 1
        if i < len(self.ents):
            self.pos = i
            eid = self.ents[i][0]

            def go():
                try:
                    Hass().call(f"{self.domain}.{self.service}", {"entity_id": eid})
                except Exception as e:
                    log("screen entities:", e)
                self.refresh()
            background(go)
        return True
