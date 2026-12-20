/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host link: binary frames on the USB console while fp runs (text log lines pass through unchanged).
 *   frame: A5 5A type len payload[len]
 *   ESP -> host  'U' 41: status (bit 0: B-field received, X-CRC good), 40 octets G.726 from the PP (one per TDMA frame
 *                        while a call is up: the host answers each with one 'D', which paces it)
 *                'T' 12: time: u32 sequence (the TDMA frame number in fp), u64 esp_timer microseconds when it was
 *                        sent, both little-endian; every 2nd frame in fp, and every 10 ms in the 'clock' command.
 *                        The host fits them against its NTP-disciplined clock to measure the crystal (dectbridge/clock.py)
 *                'E' n:  event text: "call up", "call down", "keypad <digits>", "fp end", "paging", "ringing",
 *                        "ring failed", "released", "setup <hex>" (the PT's CC-SETUP), "nwk-rx <hex>" (a NWK
 *                        message the FT does not handle), "located" (location registration), "page response"
 *   host -> ESP  'D' 40: 40 octets G.726 for the PP
 *                'C' n:  command text: "hangup", "quit", "ping" (keep-alive: fp stops after 10 s without host data),
 *                        "ring <tpui hex> [!<hex>]" (page the PT and ring it; hex: the CC-SETUP IEs after
 *                        <<BASIC-SERVICE>>, e.g. <<SIGNAL>> and the caller; none: signal only),
 *                        "send <hex>" (a raw NWK message to the PT, while a link is up),
 *                        "info <hex>" (a CC-INFO with these IEs in the current call),
 *                        "facility <hex>" (a call-associated FACILITY with these IEs),
 *                        "page <tpui hex>" (page the PT for a link only, no call: event "page response")
 * G.726 octets: first codeword in time in the high nibble, MSB first (the B-field order). */
#ifndef HLINK_H_
#define HLINK_H_
#include <stdbool.h>
#include <stdint.h>

#define HL_AUDIO 40
#define HL_RING  8 /* downlink frames buffered: 80 ms */

struct hlink {
	uint8_t ring[HL_RING][HL_AUDIO];
	unsigned rd, wr;
	/* parser */
	uint8_t st, type, len, pos, buf[160];
	/* commands seen, cleared by the reader */
	bool hangup, quit;
	char cmd[161]; /* another command ("ring ...", "send ..."), "" when none */
	/* incoming call being paged (fp_mac keeps it here: heap, not static RAM) */
	bool ring_on, ring_link_only; /* link only: "page <tpui>" */
	uint32_t ring_bs, ring_until;
	uint8_t ring_raw[64]; /* "ring <tpui> !<hex>": the CC-SETUP IEs after <<BASIC-SERVICE>>, from the host */
	unsigned ring_raw_len;
	uint32_t n_rx; /* bytes received: the host pings ('C' "ping") at least every second */
	uint32_t max_wait_us;
	uint32_t n_up, n_up_short, n_down, n_under, n_over, n_ev;
};

void hl_init(struct hlink *h);
void hl_poll(struct hlink *h);                 /* take what the host sent, without waiting */
bool hl_pop(struct hlink *h, uint8_t *out40);   /* next downlink frame; false if none */
void hl_up(struct hlink *h, uint8_t status, const uint8_t *g726_40);
void hl_time(struct hlink *h, uint32_t seq);   /* a 'T' frame, stamped now */
void hl_event(struct hlink *h, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#endif
