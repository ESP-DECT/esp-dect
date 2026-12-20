# SPDX-License-Identifier: AGPL-3.0-or-later
"""NWK information elements the bridge builds or reads (EN 300 175-5 clause 7.7)."""
import time

MULTI_DISPLAY = 0x28
TIME_DATE = 0x23
CALLING_NUMBER = 0x6c
SIGNAL = 0xe4
BASIC_SERVICE = 0xe0
CLEAR = "\x0c"  # display control: clear the screen (and home)


def var(ie, body):
    return bytes([ie, len(body)]) + body


def display(text):
    """<<MULTI-DISPLAY>> IEs for text (DECT characters ~ ASCII; 0CH clears, 0DH line start), 70 octets each."""
    b = text.encode("ascii", "replace")
    return [var(MULTI_DISPLAY, b[i:i + 70]) for i in range(0, len(b), 70)] or [var(MULTI_DISPLAY, b"")]


def ring_ies(shown):
    """CC-SETUP IEs after <<BASIC-SERVICE>> for a call to the handset: <<SIGNAL>> alerting on, then the caller.
    The Gigaset A415 ignores <<CALLING-PARTY-NAME>> but shows <<CALLING-PARTY-NUMBER>> as text (letters too), so
    the bridge puts the name there. The number must follow <<SIGNAL>>, or the A415 does not ring."""
    ies = bytes([SIGNAL, 0x40])
    b = shown[:20].encode("ascii", "replace")
    if b:
        ies += var(CALLING_NUMBER, bytes([0x01, 0x80]) + b)  # E.164 / unknown type, presentation allowed
    return ies


def time_date():
    """<<TIME-DATE>> with the local time and date (the A415 ignores it, others may not)."""
    t = time.localtime()
    bcd = lambda v: (v // 10) << 4 | v % 10
    q = (-time.altzone if t.tm_isdst > 0 else -time.timezone) // 900
    tz = bcd(abs(q)) | (0x80 if q < 0 else 0)
    return var(TIME_DATE, bytes([0xc0, bcd(t.tm_year % 100), bcd(t.tm_mon), bcd(t.tm_mday), bcd(t.tm_hour),
                                 bcd(t.tm_min), bcd(t.tm_sec), tz]))


def call_class(msg):
    """Call class from <<BASIC-SERVICE>> of a CC-SETUP (whole message, from protocol discriminator on): 8 normal,
    11 service call (the handset's base station menu); 8 if not found."""
    i = 2
    while i < len(msg):
        c = msg[i]
        if c & 0x80:  # fixed length: one octet, or two for 1110xxxx
            if (c & 0xf0) == 0xe0:
                if c == BASIC_SERVICE and i + 1 < len(msg):
                    return msg[i + 1] >> 4
                i += 2
            else:
                i += 1
        else:
            i += 2 + (msg[i + 1] if i + 1 < len(msg) else 0)
    return 8
