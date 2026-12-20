# Siemens/Gigaset handset experiments

The Gigaset A415 uses the DECT `ESCAPE-TO-PROPRIETARY` information element with equipment manufacturer code
`0x0002`. The host bridge has experimental builders and HTTP endpoints for commands that are documented by public
captures or the vendored libdect Siemens example. All endpoints in this document require an active call or a ringing
incoming call. This keeps the experiment on an existing DECT link and lets `/events` record any handset reply.

## Observed A415 frames

The A415 has emitted these frames on this project:

| Context | Information element | Current interpretation |
|---|---|---|
| `CC-ALERTING`, normal incoming call | `7b 06 81 00 02 18 01 02` | Gigaset call/session capability marker |
| `CC-SETUP`, base-menu service call | `7b 06 81 00 02 18 01 42` | Service-call variant of the marker |
| `CC-INFO`, after service-call keypad input | `7b 05 81 00 02 30 00` | Gigaset service-session marker |

The first octet is the IE identifier, the second is its length, `81 00 02` selects the EMC form and manufacturer code,
and the remaining octets are proprietary content.

## Implemented commands

`host/dectbridge/gigaset.py` implements the following encodings from
libdect's `example/fp-siemens-proprietary.c`:

| HTTP endpoint | Gigaset command | Status |
|---|---|---|
| `POST /gigaset/display` | `58 03 ...` vendor display in connectionless CISS `FACILITY` | Confirmed: A415 acknowledges and displays text |
| `POST /gigaset/name` | `54` handset idle name | Confirmed: A415 stored and showed `TEST54` after the call |
| `POST /gigaset/time` | `3b` time and date | Confirmed: A415 stores and shows the clock after leaving call UI; `{"time":"13:37"}` was visibly verified |
| `POST /gigaset/prefixes` | `58 09/0a/0b/0c` dialing prefixes | Implemented, A415 response pending |
| `POST /gigaset/missed-calls` | standardized event plus experimental Gigaset `58 02` event bitmap, both over CISS | Confirmed: proprietary request acknowledged; list still unavailable |

Every proprietary request carries the `5b 01 <sequence>` trailer used by Siemens bases. The bridge increments that
sequence for each call-time command.

Example requests:

```sh
curl -X POST http://127.0.0.1:8765/gigaset/display \
  -H 'Content-Type: application/json' -d '{"text":"1 Lights"}'

curl -X POST http://127.0.0.1:8765/gigaset/time -d '{}'

curl -X POST http://127.0.0.1:8765/gigaset/missed-calls \
  -H 'Content-Type: application/json' -d '{"count":3,"new":true}'
```

The A415 advertises one display row and 12 stored characters, so the vendor-display builder clips text to 12 Latin-1
characters. This is a vendor transport, not a hidden graphical or multi-line UI: the A415 still renders its physical
one-line display. The handset returned proprietary `59 01 <sequence>` acknowledgements and rendered `> Vendor UI`
when tested with only the CISS path enabled. `/gigaset/display-rows` is available to probe handsets with more rows.

These commands must be carried by a connectionless CISS `FACILITY` (`64 62 ...`). Sending the same IE as a
call-control `FACILITY` was an earlier implementation error; negative results collected through that path are not
capability evidence and must be repeated.

`POST /gigaset/display` updates an existing call and does not start a menu session. `POST /gigaset/menu` rings the
handset with the configured `service` screen. Answering that call opens the interactive menu. An optional `entry`
object can supply another `screen` service.

## Phonebook and call lists

The A415 user guide confirms handset-to-handset transfer of single directory entries and the complete 100-entry
directory. That older Gigaset transfer protocol has not been decoded yet. The handset has also identified itself as GAP
only, so standardized CAT-iq List Access is not advertised.

`POST /gigaset/phonebook-probe` sends a List Access start-session command for the contacts list. A reply in `/events`
would justify implementing the standardized read/edit/save commands. Silence or rejection means the next path is to
emulate a second internal Gigaset handset and capture the proprietary transfer.

The A415 returned no List Access response when this probe was repeated through the corrected CISS transport on
2026-12-19. This agrees with its earlier GAP-only capability indication. Standardized remote contact editing remains
unsupported by the evidence on this model.

The A415 product data says it stores its last 25 calls. `POST /gigaset/missed-call` places an unanswered call and hangs
up 1 to 15 seconds after ringing begins. On the tested A415 this did not produce a readable list entry. The
`/gigaset/missed-calls` endpoint only tests notification and unread-count behavior. It does not fabricate list records.

The notification-only experiment was confirmed on the A415 on 2026-12-19: its message key started blinking after a
notification with count 2, while pressing the key did nothing. After correcting both notifications to connectionless
CISS, a timed ringing-call probe produced `59 01 01` and `59 01 02` acknowledgements followed by CISS releases.
Those replies acknowledge delivery only; no list-access request or record exchange followed. The endpoint does not
create a usable missed-call list.

The [Osmocom A140 missed-call trace](https://osmocom.org/projects/dect/wiki/Trace_missed_call_siemens_gigaset_a140)
shows `58 08 02 06 02 00 04 00 05 01` twice around call release, with sequenced acknowledgements. But the
[A140 access-rights trace](https://osmocom.org/projects/dect/wiki/Trace_access_rights_gigaseta140) shows the
*identical* notification during initial registration, before any missed call. It is therefore a baseline status
message, not evidence that field `05 01` means one missed call. We tested this exact frame once on the A415 during a
timed unanswered call and received an acknowledgement; that confirms transport only. The bridge again sends its
experimental nonzero event bitmap for missed-call probes.

The missed-call trace also shows proprietary `26` and `32` IEs during ringing, a `28` caller-ID IE, and `02 01 01`
after release. It does not show a press of the message key or any list-record transfer, so it does not yet identify
the transaction that opens the native missed-call list.
Its `missed_call4.pcap` attachment is a 3,300-frame, 23-second over-the-air capture from 2011-08-16. The capture
ends shortly after the missed call, so it cannot contain a later message-key press or list navigation. Current
TShark recognizes its DECT Ethernet framing but marks many frames malformed; the wiki's decoded NWK sequence is
the reliable reference for the implemented notification. The [Osmocom Siemens protocol page](https://osmocom.org/projects/dect/wiki/Siemens)
confirms the nested TLV format and that CISS requests require a matching sequence acknowledgement.
The A140 registration trace additionally shows `58 02 03 00` (empty display subtype), `54` for idle name, and a
time-only `3b 04 04 13 20 01` command. These explain startup behavior but supply no list-opening exchange.

The result indicates that the stock Gigaset base supplies list records through another proprietary exchange. Supporting
an actual missed-call list requires decoding that exchange or implementing CAT-iq List Access on a handset that supports
it.

### Cross-model comparison (2026-12-19)

The openDECTcell project serves a Gigaset A540's missed-call list through a handset-originated call of class `2`
(LiA), followed by `CC-IWU-INFO` requests for stored records. Its A540 is an NG-DECT Part 3 handset. Its C430A
(Part 1) keeps its own internal message-key list instead. The A415's observed Base station service call is class
`11`; pressing its message/left display key has not initiated a class `2` call or any CISS list request here.
The LiA responder for the A540 therefore cannot be transplanted as evidence of A415 support.

This base initially omitted the broadcast CISS-service capability bit (ETSI EN 300 175-5 Annex F a41) despite
successfully using CISS for vendor display, name and clock. The bit is now advertised. On the tested A415, this did
not make the message or left display key start a list transaction. A zero-count notification stopped the flashing
indicator. The native call-list exchange remains unidentified.

With the CISS bit enabled, a fresh unanswered call with CLIP `0791234567` rang for 10 seconds and was recorded by
the bridge without any artificial event notification. Pressing the A415's message/left display key afterwards did
nothing, and `/events` recorded no DECT request. The handset is not entering a list transaction with this base profile.

A follow-up test sent an ETSI Part 3 notice containing both a missed-call event and a Missed Calls List change,
with line id 1 (`7d060181810381817e03000081`) through CISS. The A415 showed no visible change and still sent no
list request. This suggests the newer A540/CAT-iq notification route is not the A415's list trigger.

An [indexed repair archive](https://remont-aud.net/dump/phones/43) lists a dump labelled `gigaset A415 base`
(SC1444-series controller, 25Q80BV SPI flash). The archive blocked automated access to the actual image, so its
contents have not been inspected. This is a concrete lead for decoding the older base protocol, not a verified
source of menu or list opcodes.

As a usable bridge-side fallback, unanswered incoming calls are now kept in a 25-entry in-memory list. Open the
handset's **Base station** menu and choose **5 Missed**; `#` scrolls, a digit selects, and `*` goes back. This is
served by the existing one-line service menu. It does not make the handset's blinking message key open its native
CallsList, and entries are lost when the bridge restarts.

## Ringtone provisioning probe

The A415 product data says it has 20 built-in melodies and does not support downloadable ringtones. Newer Gigaset Pro
handsets accept G.722-derived `.722`, `.L22`, and `.L33` media resources through handset provisioning. That mechanism
depends on a light-data/provisioning session supported by those handsets and bases.

`POST /gigaset/ringtone-probe` sends a standardized software-upgrade availability event followed by an empty
LDS/SUOTA C-plane query. It transfers no firmware or media and cannot alter flash. A protocol response would show that
the A415 recognizes the underlying data service. It would not by itself prove support for Gigaset media resources.

The A415 returned no protocol response to the notification and empty LDS/SUOTA information element on a ringing
call on 2026-12-19. Delivery on a DECT link alone does not demonstrate that the handset parsed or accepted SUOTA.
Combined with the product specification's explicit `downloadable ringtones: no`, there is no evidence of a ringtone
file upload path on this model. The endpoint remains useful when testing newer handsets.

### Menu and ringtone boundaries on the A415

The [A415 user manual](https://gse.gigaset.com/fileadmin/legacy-assets/CustomerCare/Manuals/A4x/A415_A415A/A31008-M2501-L101-3-7619_13-06-2016_en_UK-IE.pdf)
describes its native menus as showing one selectable entry at a time. The base's class-11 service call gives this
project an interactive call, but no observed A415 frame requests remote menu metadata, and the current standard
`MULTI-DISPLAY` and proprietary `58 03` commands each control a single text area during that call. The full idle
screen layout does not imply that the base can draw a multi-item menu. ETSI EN 300 175-5 section 7.7.26 defines
`MULTI-DISPLAY` as a list of characters for display, not a structured menu with items and softkeys.

The same manual provides only a local selector for the handset's built-in external, internal, and alarm melodies.
The [A415 specification](https://www.bedienungsanleitu.ng/gigaset/a415/anleitung?p=15&page=34) says downloadable
ringtones are unavailable. The manual's separate **base** ringer setting applies to the A415A/AS405A base's own
speaker and does not upload sound to the handset. A custom audio file would require an undiscovered handset-specific
transfer or modification of the handset's firmware/storage; neither is demonstrated by the current captures.

The proprietary plus standardized missed-call notification was confirmed on the A415 on 2026-12-19: its message key
started blinking after a notification with count 2.

## Sources

- ETSI EN 300 175-5 (not included here) covers `ESCAPE-TO-PROPRIETARY`, `EVENTS-NOTIFICATION`,
  `IWU-TO-IWU`, List Access, and the LDS/SUOTA discriminator.
- libdect contains the Siemens command builders in
  libdect's `example/fp-siemens-proprietary.c`, missed-call notification in `example/ss.c`, and List Access in
  `example/pp-list-access.c`.
- openDECTcell's [A540 list result](https://github.com/openDECTcell/opendectcell/blob/main/docs/journals/bench-7412.md)
  and [list-call handling](https://github.com/openDECTcell/opendectcell/blob/main/src/libopendectcell/dect_cc.c)
  distinguish Part 3 LiA from older Gigaset behavior.
- Public over-the-air captures with the same `0x0002` frames appear in *Security of DECT devices for residential use*,
  https://repository.root-me.org/R%C3%A9seau/EN%20-%20DECT%20Security.pdf
- Gigaset documents ringtone resource provisioning for newer Pro handsets at
  https://teamwork.gigaset.com/gigawiki/spaces/flyingpdf/pdfpageexport.action?pageId=1302792038
- The A415 manual documents directory transfer and its product data documents the local call list and built-in melodies.
