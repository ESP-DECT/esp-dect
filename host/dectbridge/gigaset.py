# SPDX-License-Identifier: AGPL-3.0-or-later
"""Siemens/Gigaset proprietary information elements seen on EMC 0x0002 handsets.

The encodings come from the libdect fp-siemens-proprietary example and are kept
separate from the standardized DECT information elements in :mod:`ies`.
"""
import datetime

from .ies import CLEAR, var


EMC = 0x0002
ESCAPE_TO_PROPRIETARY = 0x7b
EVENTS_NOTIFICATION = 0x7d
IWU_TO_IWU = 0x77


def escape(content):
    """Wrap Siemens/Gigaset proprietary content in an EMC 0x0002 IE."""
    return var(ESCAPE_TO_PROPRIETARY, b"\x81" + EMC.to_bytes(2, "big") + bytes(content))


def request(content, sequence=0):
    """A sequenced Gigaset request for a connectionless CISS FACILITY."""
    return escape(bytes(content) + bytes([0x5b, 0x01, sequence & 0xff]))


def vendor_display(text, sequence=0, clear=True, next_row=False):
    """Build the experimental Siemens vendor-display request.

    The A415 has a 12-column display. Longer input is intentionally clipped so
    a probe cannot overwrite status areas outside the text row.
    """
    encoded = str(text).encode("latin-1", "replace")[:12]
    control = b"\x0a" if next_row else (CLEAR.encode("latin-1") if clear else b"")
    display = control + b"\x91\x02\x02\x0e\x1b\x2d\x41" + encoded
    command = bytes([0x58, len(display) + 2, 0x03, len(display)]) + display
    return request(command, sequence)


def vendor_display_rows(rows, sequence=0):
    """Build a multi-row probe; the handset may expose only one physical row."""
    encoded = [str(row).encode("latin-1", "replace") for row in rows]
    display = (b"\x0c" + b"\x0a".join(encoded))[:70]
    command = bytes([0x58, len(display) + 2, 0x03, len(display)]) + display
    return request(command, sequence)


# Compatibility for callers of the original, over-optimistic name.
rich_display = vendor_display


def handset_name(name, sequence=0):
    """Build the proprietary handset-name request from the libdect example."""
    encoded = str(name).encode("latin-1", "replace")[:12]
    return request(bytes([0x54, len(encoded) + 1, 0x01]) + encoded, sequence)


def time_date(when=None, sequence=0):
    """Build the proprietary time/date request used by older Gigaset bases."""
    when = when or datetime.datetime.now()
    bcd = lambda value: (value // 10) << 4 | value % 10
    body = bytes([0x03, bcd(when.year % 100), bcd(when.month), bcd(when.day),
                  0x00, 0x04, bcd(when.hour), bcd(when.minute), bcd(when.second)])
    return request(bytes([0x3b, len(body)]) + body, sequence)


def prefixes(national="0", international="00", area="", country="", sequence=0):
    """Build the Gigaset national/international dialing-prefix request."""
    fields = bytearray()
    for subtype, value in ((0x09, national), (0x0a, international), (0x0b, area), (0x0c, country)):
        encoded = str(value).encode("ascii", "strict")
        if len(encoded) > 15 or not encoded.isdigit() and encoded:
            raise ValueError("prefixes must contain at most 15 digits")
        fields += bytes([subtype, len(encoded)]) + encoded
    return request(bytes([0x58, len(fields)]) + fields, sequence)


def proprietary_events(missed=False, voicemail=False, sequence=0):
    """Build the older Siemens event bitmap, including missed-call indication."""
    events = bytes([0x01, int(bool(voicemail)), 0x04, int(bool(missed)),
                    0x09, 0x00, 0x0a, 0x00, 0x0b, 0x01, 0x0c, 0x00])
    return request(bytes([0x58, len(events) + 2, 0x02, len(events)]) + events, sequence)


def a140_status_notification(sequence=0):
    """A140 baseline notification seen at registration and after missed calls.

    Its unchanged fields cannot encode a newly missed call by themselves.
    """
    return request(bytes.fromhex("58 08 02 06 02 00 04 00 05 01"), sequence)


def standard_event(event_type, subtype, count):
    """Build a standardized EVENTS-NOTIFICATION IE with one event."""
    if not 0 <= count <= 127:
        raise ValueError("event count must be between 0 and 127")
    return var(EVENTS_NOTIFICATION, bytes([event_type & 0x3f, 0x80 | (subtype & 0x7f), 0x80 | count]))


def missed_calls(count=1, new=True):
    return standard_event(0x01, 0x01 if new else 0x02, count)


def missed_list_change(unread=1, total=1, new=True, line=1):
    """Part 3 missed-call and list-change notice for one external line."""
    if not 0 <= unread <= 127 or not 0 <= total <= 127 or not 1 <= line <= 126:
        raise ValueError("list counts or line out of range")
    events = bytes([0x01, 0x81 if new else 0x82, 0x80 | unread,
                    0x03, 0x81, 0x80 | total])
    return var(EVENTS_NOTIFICATION, events) + var(0x7e, bytes([0x00, 0x00, 0x80 | line]))


def software_update_notification():
    """Advertise firmware availability without starting a data transfer."""
    return standard_event(0x04, 0x01, 0)


def suota_probe(command=b"\x00"):
    """Build a C-plane LDS/SUOTA probe in an IWU-TO-IWU IE.

    This only asks whether protocol discriminator 6 is accepted. Firmware data
    transfer needs a separate light-data-service bearer and is not attempted.
    """
    return var(IWU_TO_IWU, b"\xc6" + bytes(command))


def phonebook_probe():
    """Start a standardized List Access session for the contacts list."""
    # S/R=transmission, PD=List Access; start-session, contacts, session 0.
    return var(IWU_TO_IWU, b"\xc3\x00\x05\x00")
