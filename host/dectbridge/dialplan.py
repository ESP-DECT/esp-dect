# SPDX-License-Identifier: AGPL-3.0-or-later
"""The dial plan: host/dialplan.json, then state/dialplan.json on top (your numbers; not in git), re-read per call.

Entries ({"type": ...}):
    assist                         Home Assistant Assist, turn after turn (# sends the request now, * skips the answer)
    echo [delay]                   you hear yourself
    tone                           test tone
    stream url [name] [level]      internet radio / audio URL (.m3u/.pls resolved), the name is announced first
    say text                       speaks the text
    menu prompt options            spoken menu: options {"1": entry, ...}; * back, 0 repeats
    entities domain [name]         spoken menu of Home Assistant entities (1-8 toggle, 9 more, 0 repeat)
    service service [data] [say]   a Home Assistant service call, e.g. "light.toggle", {"entity_id": "light.x"}
    screen title items [width] [gigaset] menu on the handset's display (see screen.py); `gigaset` uses the
                                     Siemens/Gigaset vendor display transport
    sip number                     a call through the SIP account (numbers not in the plan go there anyway)
The key "service" is what the handset's base station menu opens (a service call), normally a screen."""
import json, os

from . import hass
from .config import HOST, STATE, log
from .screen import Screen, ScreenEntities
from .services import Assist, Busy, Echo, Entities, HaCall, Menu, Say, Service, Stream, Tone


def load():
    plan = {}
    for p in (os.path.join(HOST, "dialplan.json"), os.path.join(STATE, "dialplan.json")):
        if os.path.exists(p):
            with open(p) as f:
                plan.update({k: v for k, v in json.load(f).items() if not k.startswith("_")})
    return plan


def lookup(number):
    """The entry for a number, or None."""
    return load().get(number)


def builder(esp, sip_call=None):
    """build(entry) -> service, for calls on this ESP (screens talk to the handset through it). sip_call(number):
    an outgoing SIP call, or None (not registered); numbers the plan does not have go there."""

    def build(entry, width=None, rich=None):
        if isinstance(entry, str):  # a number
            entry = lookup(entry) or ({"type": "sip", "number": entry} if sip_call and entry else {"type": "busy"})
        t = entry.get("type")
        w = width or entry.get("width", 12)
        if t == "assist":
            if hass.configured():
                return Assist()
            log("no HASS_URL/HASS_TOKEN set: echo instead of Home Assistant")
            return Echo()
        if t == "echo":
            return Echo(entry.get("delay", 0.3))
        if t == "tone":
            return Tone()
        if t == "stream":
            return Stream(entry["url"], entry.get("name"), entry.get("level", 0.6))
        if t == "say":
            return Say(entry["text"])
        if t == "menu":
            return Menu(entry["prompt"], entry["options"], build)
        if t == "service":
            return HaCall(entry["service"], entry.get("data"), entry.get("say", "Done."))
        if t == "screen":
            use_rich = entry.get("gigaset", False) if rich is None else rich
            return Screen(esp, build, entry.get("title", entry.get("label", "")), entry["items"], w, use_rich)
        if t == "entities":
            if width:  # inside a screen: on the display
                return ScreenEntities(esp, build, entry["domain"], entry.get("label", entry["domain"]),
                                      entry.get("service", "toggle"), w, entry.get("labels"), bool(rich))
            return Entities(entry["domain"], entry.get("name"), entry.get("service", "toggle"))
        if t == "sip":
            call = sip_call(str(entry["number"])) if sip_call else None
            if call:
                return call
            log("no SIP account registered: busy")
        return Busy()

    return build
