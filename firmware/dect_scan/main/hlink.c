/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "hlink.h"
#include "sdr_os.h"

enum { S_SYNC0, S_SYNC1, S_TYPE, S_LEN, S_DATA };

void hl_init(struct hlink *h)
{
	memset(h, 0, sizeof(*h));
}

static void frame_in(struct hlink *h)
{
	if (h->type == 'D' && h->len == HL_AUDIO) {
		if (h->wr - h->rd >= HL_RING) {
			h->n_over++;
			return;
		}
		memcpy(h->ring[h->wr % HL_RING], h->buf, HL_AUDIO);
		h->wr++;
		h->n_down++;
	} else if (h->type == 'C') {
		if (h->len == 6 && !memcmp(h->buf, "hangup", 6)) h->hangup = true;
		else if (h->len == 4 && !memcmp(h->buf, "quit", 4)) h->quit = true;
		else if (h->len < sizeof h->cmd && !(h->len == 4 && !memcmp(h->buf, "ping", 4))) {
			/* any other command (ring, page, send, info, facility, ...): fp_mac's host_command reads it */
			memcpy(h->cmd, h->buf, h->len);
			h->cmd[h->len] = 0;
		}
	}
}

void hl_poll(struct hlink *h)
{
	uint8_t in[64];
	const size_t n = sdr_console_read(in, sizeof in);
	h->n_rx += (uint32_t)n;
	for (size_t i = 0; i < n; i++) {
		const uint8_t c = in[i];
		switch (h->st) {
		case S_SYNC0:
			if (c == 0xa5) h->st = S_SYNC1;
			break;
		case S_SYNC1:
			h->st = c == 0x5a ? S_TYPE : c == 0xa5 ? S_SYNC1 : S_SYNC0;
			break;
		case S_TYPE:
			h->type = c;
			h->st = S_LEN;
			break;
		case S_LEN:
			h->len = c;
			h->pos = 0;
			if (c > sizeof h->buf) h->st = S_SYNC0;
			else if (c == 0) frame_in(h), h->st = S_SYNC0;
			else h->st = S_DATA;
			break;
		default:
			h->buf[h->pos++] = c;
			if (h->pos == h->len) {
				frame_in(h);
				h->st = S_SYNC0;
			}
			break;
		}
	}
}

bool hl_pop(struct hlink *h, uint8_t *out40)
{
	if (h->rd == h->wr) {
		h->n_under++;
		return false;
	}
	memcpy(out40, h->ring[h->rd % HL_RING], HL_AUDIO);
	h->rd++;
	return true;
}

static void send_frame(struct hlink *h, uint8_t type, const uint8_t *p, unsigned len)
{
	uint8_t f[4 + 64];
	if (len > 64) len = 64;
	f[0] = 0xa5;
	f[1] = 0x5a;
	f[2] = type;
	f[3] = (uint8_t)len;
	memcpy(f + 4, p, len);
	size_t done = sdr_console_write_raw(f, 4 + len);
	/* audio never waits (the host resyncs on a cut frame); an event waits up to 2 ms for the FIFO to drain */
	const int64_t t0 = esp_timer_get_time();
	const int64_t lim = type == 'U' ? 500 : 2000;
	int64_t dt = 0;
	while (done < 4 + len && (dt = esp_timer_get_time() - t0) < lim) done += sdr_console_write_raw(f + done, 4 + len - done);
	if (dt > h->max_wait_us) h->max_wait_us = (uint32_t)dt;
	if (done != 4 + len && type == 'U') h->n_up_short++;
}

void hl_up(struct hlink *h, uint8_t status, const uint8_t *g726_40)
{
	uint8_t p[1 + HL_AUDIO];
	p[0] = status;
	memcpy(p + 1, g726_40, HL_AUDIO);
	send_frame(h, 'U', p, sizeof p);
	h->n_up++;
}

void hl_time(struct hlink *h, uint32_t seq)
{
	uint8_t p[12];
	const uint64_t us = (uint64_t)esp_timer_get_time(); /* the systimer: the crystal, not the ppb correction */
	for (int i = 0; i < 4; i++) p[i] = (uint8_t)(seq >> (8 * i));
	for (int i = 0; i < 8; i++) p[4 + i] = (uint8_t)(us >> (8 * i));
	send_frame(h, 'T', p, sizeof p);
}

void hl_event(struct hlink *h, const char *fmt, ...)
{
	char t[64];
	va_list ap;
	va_start(ap, fmt);
	const int n = vsnprintf(t, sizeof t, fmt, ap);
	va_end(ap);
	send_frame(h, 'E', (const uint8_t *)t, n < 0 ? 0 : n >= (int)sizeof t ? sizeof t - 1 : (unsigned)n);
	h->n_ev++;
}
