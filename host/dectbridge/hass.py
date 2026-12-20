# SPDX-License-Identifier: AGPL-3.0-or-later
"""Home Assistant REST API: speech to text, conversation, text to speech, states, service calls.
Settings: HASS_URL, HASS_TOKEN, HASS_STT (stt.faster_whisper), HASS_TTS (tts.piper), HASS_AGENTS (comma list, tried in
order while no intent matches; default conversation.home_assistant), HASS_LANG (en)."""
import json, os, urllib.request

import numpy as np

from .audio import to_pcm8k


def configured():
    return bool(os.environ.get("HASS_URL") and os.environ.get("HASS_TOKEN"))


class Hass:
    def __init__(self):
        e = os.environ
        self.url, self.token = e["HASS_URL"].rstrip("/"), e["HASS_TOKEN"]
        self.stt_engine = e.get("HASS_STT", "stt.faster_whisper")
        self.tts_engine = e.get("HASS_TTS", "tts.piper")
        self.agents = [a for a in e.get("HASS_AGENTS", "conversation.home_assistant").split(",") if a]
        self.lang = e.get("HASS_LANG", "en")

    def req(self, path, body=None, ctype="application/json", extra=None, timeout=30):
        """GET (body None) or POST; bytes back. A dict or list body is sent as JSON."""
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        h = {"Authorization": "Bearer " + self.token, "Content-Type": ctype}
        h.update(extra or {})
        r = urllib.request.Request(self.url + path, data=body, headers=h, method="GET" if body is None else "POST")
        return urllib.request.urlopen(r, timeout=timeout).read()

    def stt(self, pcm8k):
        x = pcm8k.astype(np.float32)
        pcm16k = np.interp(np.arange(2 * len(x)) / 2, np.arange(len(x)), x).astype(np.int16).tobytes()
        wav = (b"RIFF" + (36 + len(pcm16k)).to_bytes(4, "little") + b"WAVEfmt " + (16).to_bytes(4, "little") +
               (1).to_bytes(2, "little") + (1).to_bytes(2, "little") + (16000).to_bytes(4, "little") +
               (32000).to_bytes(4, "little") + (2).to_bytes(2, "little") + (16).to_bytes(2, "little") + b"data" +
               len(pcm16k).to_bytes(4, "little") + pcm16k)
        r = json.loads(self.req(f"/api/stt/{self.stt_engine}", wav, "audio/wav", {
            "X-Speech-Content": f"format=wav; codec=pcm; sample_rate=16000; bit_rate=16; channel=1; language={self.lang}"}))
        return (r.get("text") or "").strip()

    def converse(self, text, conv_id=None):
        """(reply, conversation id): the agents in order, the next while one finds no intent."""
        reply = "No answer"
        for a in self.agents:
            q = {"text": text, "language": self.lang, "agent_id": a}
            if conv_id:
                q["conversation_id"] = conv_id
            d = json.loads(self.req("/api/conversation/process", q))
            r = d.get("response", {})
            reply = r.get("speech", {}).get("plain", {}).get("speech") or reply
            conv_id = d.get("conversation_id", conv_id)
            if r.get("data", {}).get("code") not in ("no_intent_match", "no_valid_targets"):
                break
        return reply, conv_id

    def tts(self, text):
        """8 kHz PCM. (No "language": Piper answers HTTP 500 to it.)"""
        q = {"engine_id": self.tts_engine, "message": text[:600], "cache": False,
             "options": {"preferred_format": "wav", "preferred_sample_rate": 16000, "preferred_sample_channels": 1}}
        path = json.loads(self.req("/api/tts_get_url", q)).get("path") or ""
        return to_pcm8k(self.req(path))

    def call(self, service, data=None):
        """A service call, "domain.service"."""
        domain, svc = service.split(".", 1)
        self.req(f"/api/services/{domain}/{svc}", data or {})

    def entities(self, domain):
        """[(entity_id, friendly name, state)] of a domain, available ones, sorted by name."""
        st = json.loads(self.req("/api/states", timeout=10))
        out = [(e["entity_id"], e["attributes"].get("friendly_name", e["entity_id"]), e["state"]) for e in st
               if e["entity_id"].startswith(domain + ".") and e["state"] != "unavailable"]
        return sorted(out, key=lambda x: x[1].lower())
