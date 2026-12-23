/* SPDX-License-Identifier: GPL-3.0-or-later */
/* A minimal DECT FP MAC: dummy bearer (beacon) + answering a PP's access_request with bearer_confirm, then holding
 * the duplex bearer and logging what the PP sends on it. TRANSMITS.
 *
 * Frame plan (slot = 416.67 us, FP slots 0-11, PP slots 12-23):
 *   idle:   beacon in FP slot 10; listen to PP slots 16..21 (one 2.5 ms span), energy-gate each slot, demodulate.
 *   bearer: access_request in PP slot k -> next frame FP slot k-12 carries bearer_confirm; then every frame
 *           TX FP slot k-12 (Mt wait / Nt / Qt) and RX PP slot k. The dummy bearer stops meanwhile. */
#include <errno.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>

#include "dect_dlc.h"
#include "dect_nwk.h"
#include <esp_random.h>
#include "dect_phy.h"
#include "fp_mac.h"
#include "radio_tx.h"
#include "tone_g726.h"
#include "hlink.h"
#include "sdr_os.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

#define FS         16000000.0
#define CYC_PER_SAMPLE 15u          /* 240 MHz / 16 MS/s */
#define FRAME_CYC  2400000.0
#define SLOT_CYC   100000u
#define US(x)      ((uint64_t)(x) * 240u)
#define BEACON_SLOT 10

/* receive diagnostics: slots whose power passed the gate (or came close) */
struct gatelog {
	uint32_t frame;
	uint8_t slot, np, ok;
	int16_t ratio10; /* power / noise, x10 */
	int16_t off;
};
#define GLOG_MAX 16
static struct gatelog glog[GLOG_MAX];
static int nglog;

#define RX_FIRST   18               /* lower PP slots: the reply would be due before we finish decoding */
#define RX_LAST    23               /* PP slots listened to for access requests (one span, <= 2.88 ms) */
/* The PP also sends access requests in slots 0-4 (the "reverse" half: it then expects our reply 12 slots later,
 * in the same frame). Odd idle frames listen to slots RV_FIRST..RV_LAST before the beacon; slots 0-1 would need
 * the reply before we can build it. */
#define RV_FIRST   2
#define RV_LAST    4
#define PRE_US     12               /* capture this early before a slot */
#define WIN_P00    (PRE_US * 16 + 96 * 14 + 200)   /* samples: margin + 96 bits (13.9 samples/bit) + slack */
#define WIN_P32    (PRE_US * 16 + 420 * 14 + 400)
#define MISS_MAX   50               /* frames without a good PP packet: bearer lost */
#define LOG_MAX    300

/* Mt basic connection control (EN 300 175-3 7.2.5.2) */
#define MT_ACCESS_REQUEST 0
#define MT_BEARER_CONFIRM 4
#define MT_WAIT           5
#define MT_RELEASE        15

struct logent {
	uint32_t frame;
	uint8_t slot, ta, ba, crc, fp_tail;   /* fp_tail: what we sent that frame (0 none, 'N','Q','C','W') */
	uint64_t tail;
	int8_t pwr;
	int16_t cfo_k;
	int16_t off;        /* packet start - slot boundary, in 16 MS/s samples */
};

static uint32_t *w_nt, *w_qt, *w_mt, *w_b; /* w_b: in DAC bank 1 */
static size_t n_nt, n_qt, n_b, n_pt; /* w_mt holds the PT (paging) tail */
static void *rxwork;
static struct dect_pkt pk[4];
static struct logent *lg;
static int nlg;

static unsigned tb(uint64_t t, int from, int n) { return (unsigned)((t >> (40 - from - n)) & ((1ull << n) - 1)); }

static uint64_t mt_tail(unsigned cmd, unsigned fmid, uint32_t pmid)
{
	return ((uint64_t)(cmd & 15) << 32) | ((uint64_t)(fmid & 0xfff) << 20) | (pmid & 0xfffff);
}

static void wait_until(uint64_t t, uint32_t lead_us)
{
	while ((int64_t)(t - sdr_cycles64()) > (int64_t)US(lead_us + 1500)) vTaskDelay(1);
	while ((int64_t)(t - sdr_cycles64()) > (int64_t)US(lead_us)) {
	}
}

/* Pt zero-length page (EN 300 175-3 7.2.4.1.3/7.2.4.3): header 0000, 20 LSBs of the RFPI, information type, data */
static uint64_t pt_zero_page(uint64_t rfpi, unsigned type, unsigned data)
{
	return ((rfpi & 0xfffff) << 16) | ((uint64_t)(type & 15) << 12) | (data & 0xfff);
}

static uint64_t qt_tail(const struct fp_cfg *c, uint32_t m)
{
	switch (m % 6) {
	case 1:
		return dect_qt_fpcaps_build(0x85110, DECT_HLC_ADPCM | DECT_HLC_GAP | DECT_HLC_AUTH | DECT_HLC_LOCREG |
							 DECT_HLC_CLMS | DECT_HLC_COMS |
							 (c->open ? DECT_HLC_ACCESS_RIGHTS : 0));
	case 3:
		return 0x4000000000ull;
	case 5:
		return dect_qt_mfn_build(m);
	default: {
		const struct dect_qt_ssi s = {.sn = (uint8_t)c->slot_now, .cn = (uint8_t)c->carrier,
					      .pscn = (uint8_t)c->carrier, .rfcars = 0x3fe};
		return dect_qt_ssi_build(&s);
	}
	}
}

/* Qt on the traffic bearer: no static system info (the PT has it from the dummy bearer, and in the logs the PT
 * released the bearer each time right after the first SSI that came on it) */
static uint64_t qt_tail_bearer(const struct fp_cfg *c, uint32_t m)
{
	switch (m % 3) {
	case 0:
		return qt_tail(c, 1);
	case 1:
		return qt_tail(c, 3);
	default:
		return dect_qt_mfn_build(m);
	}
}

/* Full-slot bearer packet for TDMA frame number frame: BA 0 (U-type), B all ones, scrambled, X-CRC. */
/* U-plane: while a call is up, the B-field carries the test tone (G.726, 80 codewords per frame) */
static bool g_audio;
static unsigned g_audio_pos, g_audio_mode;
static struct hlink *g_hl; /* host link (fp ... host): the U-plane goes to and from the host */
static uint8_t g_up[HL_AUDIO], g_up_st; /* this frame's PP B-field (descrambled), status bit 0 = good */
static uint32_t n_b_ok, n_b_bad, n_b_none;

static void audio_next(uint8_t out[40])
{
	for (int i = 0; i < 40; i++) {
		uint8_t v = tone_g726[g_audio_pos++];
		if (g_audio_mode & 1) v = (uint8_t)(v << 4 | v >> 4); /* first codeword in the low nibble */
		if (g_audio_mode & 2) {
			/* each codeword LSB first */
			uint8_t r = 0;
			for (int k = 0; k < 4; k++) r |= (uint8_t)(((v >> k) & 1) << (3 - k)) | (uint8_t)(((v >> (4 + k)) & 1) << (7 - k));
			v = r;
		}
		out[i] = v;
	}
	if (g_audio_pos >= TONE_G726_LEN) g_audio_pos = 0;
}

static void make32q(uint8_t ta, bool q2, uint64_t tail, unsigned frame)
{
	uint8_t a[8], b[41], u[40];
	const struct dect_ahdr h = {ta, 0, 0, q2 ? 1 : 0};
	a[0] = dect_ahdr_build(&h);
	dect_atail_set(a, tail);
	dect_afield_seal(a);
	if (g_audio) {
		if (!g_hl) audio_next(u);
		else if (!hl_pop(g_hl, u)) memset(u, 0xff, sizeof u); /* G.726 code 15 pairs: silence */
	}
	dect_bfield_make(b, g_audio ? u : NULL, frame);
	n_b = rtx_make32(a, b, w_b);
}

static void make32(uint8_t ta, uint64_t tail, unsigned frame)
{
	make32q(ta, false, tail, frame);
}

/* ---- DLC: one link, events logged for the end-of-run dump */
#define DLOG_MAX 96
struct dlog {
	uint32_t frame;
	uint8_t type, len;
	uint8_t data[DLC_FRAME_MAX];
};
static struct dlc *g_dlcp;  /* heap while fp runs: static RAM is short */
#define g_dlc (*g_dlcp)
static struct dlog *dlg;
static int ndlg;
static uint32_t dlc_frame_now;
static uint32_t dlc_frame_now_get(void) { return dlc_frame_now; }

/* ---- NWK: one PT */
#define NLOG_MAX 48
#define NLOG_LEN 150
static struct nwk_ft *g_nwkp;
#define g_nwk (*g_nwkp)
static char (*nwl)[NLOG_LEN];
static int nnwl;

static void nwk_log(void *ctx, const char *line)
{
	(void)ctx;
	if (!nwl || nnwl >= NLOG_MAX) return;
	snprintf(nwl[nnwl++], NLOG_LEN, "f%lu %s", (unsigned long)dlc_frame_now_get(), line);
}

static void nwk_send(void *ctx, const uint8_t *m, unsigned len)
{
	(void)ctx;
	if (!dlc_send_msg(&g_dlc, m, len)) nwk_log(NULL, "dlc: send queue full, message dropped");
}

static void nwk_rand(void *ctx, uint8_t *b, unsigned n)
{
	(void)ctx;
	esp_fill_random(b, n);
}

static void nwk_call(void *ctx, bool on)
{
	(void)ctx;
	g_audio = on;
	g_audio_pos = 0;
	nwk_log(NULL, on ? "fp: call up, U-plane on" : "fp: call down, U-plane off");
	if (g_hl) {
		if (on) g_hl->rd = g_hl->wr; /* drop audio left from before */
		hl_event(g_hl, on ? "call up" : "call down");
	}
}

static struct fp_cfg *g_c;

static void nwk_event(void *ctx, const char *text)
{
	(void)ctx;
	if (g_hl) hl_event(g_hl, "%s", text);
}

/* PT tail with a short page (EN 300 175-3 7.2.4): extend 0, length "short", 20 bits BS data, info type 0 with the fill
 * bits 1111 0000 1111 */
static uint64_t pt_short_page(uint32_t bs20)
{
	return (uint64_t)1 << 36 | (uint64_t)(bs20 & 0xfffff) << 16 | 0xf0f;
}

static int hexval(char c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static size_t g_dial_sent;

/* new keypad digits (CC-INFO) to the host */
static void keypad_report(void)
{
	const size_t l = strlen(g_nwk.dialled);
	if (l < g_dial_sent) g_dial_sent = 0; /* new call */
	if (l > g_dial_sent && g_hl) hl_event(g_hl, "keypad %s", g_nwk.dialled + g_dial_sent);
	g_dial_sent = l;
}

/* the PP's burst of this frame: keep its B-field for the host (frame: TDMA frame number) */
static void pp_bfield(const struct dect_pkt *p, uint32_t frame)
{
	if (!g_audio) return;
	if (!p->has_b) {
		n_b_none++;
		return;
	}
	if (!dect_xcrc_ok(p->b)) {
		n_b_bad++;
		return;
	}
	uint8_t b[41];
	memcpy(b, p->b, sizeof b);
	dect_scramble(b, frame);
	memcpy(g_up, b, HL_AUDIO);
	g_up_st = 1;
	n_b_ok++;
}

/* keep what a registration produced (the NWK state is reset on every new bearer) */
static void nwk_keep(void)
{
	if (!g_nwkp || !g_nwk.have_uak || !g_c) return;
	g_c->reg_ok = true;
	g_c->ipui_len = (uint8_t)(g_nwk.ipui_len > sizeof g_c->ipui ? sizeof g_c->ipui : g_nwk.ipui_len);
	memcpy(g_c->ipui, g_nwk.ipui_ie, g_c->ipui_len);
	memcpy(g_c->uak, g_nwk.uak, 16);
}

static void nwk_start(const struct fp_cfg *c)
{
	nwk_keep();
	g_dial_sent = 0;
	g_audio = g_c && g_c->test;
	struct nwk_ft_cfg nc = {.rfpi = c->rfpi, .key_allocation = !c->no_key_alloc, .open = c->open, .send = nwk_send,
				.rand = nwk_rand, .log = nwk_log, .call = nwk_call, .event = nwk_event};
	memcpy(nc.pin, c->pin, sizeof nc.pin);
	nwk_ft_init(&g_nwk, &nc);
	/* paging for an incoming call: the PT that comes now is (most likely) the paged one */
	if (g_hl && g_hl->ring_on) {
		g_hl->ring_on = false;
		if (g_hl->ring_link_only) nwk_ft_page_link(&g_nwk);
		else nwk_ft_incoming_raw(&g_nwk, g_hl->ring_raw, g_hl->ring_raw_len);
	}
}

static void dlc_log(void *ctx, const struct dlc_event *e)
{
	(void)ctx;
	if (e->type == DLC_EV_MSG) {
		nwk_ft_rx(&g_nwk, e->data, e->len);
		nwk_keep();
		keypad_report();
	}
	if (!dlg || ndlg >= DLOG_MAX) return;
	struct dlog *l = &dlg[ndlg++];
	l->frame = dlc_frame_now;
	l->type = (uint8_t)e->type;
	l->len = e->len > DLC_FRAME_MAX ? DLC_FRAME_MAX : e->len;
	memcpy(l->data, e->data, l->len);
}

static void dlc_dump(void)
{
	static const char *const tn[] = {"in ", "BAD", "MSG", "out"};
	P("fp: dlc segments in %lu (dup %lu) out %lu, frames in %lu, bad %lu; events %d:\n", (unsigned long)g_dlc.n_seg_in,
	  (unsigned long)g_dlc.n_seg_dup, (unsigned long)g_dlc.n_seg_out, (unsigned long)g_dlc.n_frames_in,
	  (unsigned long)g_dlc.n_bad, ndlg);
	for (int i = 0; i < ndlg; i++) {
		P("  dlc f%5lu %s", (unsigned long)dlg[i].frame, tn[dlg[i].type & 3]);
		for (int j = 0; j < dlg[i].len; j++) P(" %02x", dlg[i].data[j]);
		P("\n");
		if ((i & 7) == 7) vTaskDelay(1);
	}
	P("fp: rx gate log %d (np 255: below gate, 254: slot skipped, span late):\n", nglog);
	for (int i = 0; i < nglog; i++) {
		P("  g f%lu s%u np %u ok %u pw/noise %d.%d off %d\n", (unsigned long)glog[i].frame, glog[i].slot, glog[i].np,
		  glog[i].ok, glog[i].ratio10 / 10, glog[i].ratio10 % 10, glog[i].off);
		if ((i & 7) == 7) vTaskDelay(1);
	}
	P("fp: nwk rx %lu tx %lu unknown %lu, state %d; log %d:\n", (unsigned long)g_nwk.n_rx, (unsigned long)g_nwk.n_tx,
	  (unsigned long)g_nwk.n_unknown, (int)g_nwk.state, nnwl);
	for (int i = 0; nwl && i < nnwl; i++) {
		P("  %s\n", nwl[i]);
		if ((i & 7) == 7) vTaskDelay(1);
	}
}

static void make(uint32_t *w, size_t *n, uint8_t ta, uint64_t tail)
{
	uint8_t a[8];
	dect_afield_make(a, ta, DECT_BA_NONE, tail);
	*n = rtx_make(a, w);
}

/* Sub-window [from, from+n) of a span as segments. */
static int subsegs(const struct esp_sdr_rx_span *sp, uint32_t from, uint32_t n, struct dect_seg *out)
{
	int k = 0;
	uint32_t pos = 0;
	for (unsigned i = 0; i < sp->segs && n; i++) {
		const uint32_t c = sp->seg[i].count;
		if (from < pos + c) {
			const uint32_t off = from > pos ? from - pos : 0;
			const uint32_t take = c - off < n ? c - off : n;
			out[k].words = sp->seg[i].words + off;
			out[k].count = take;
			k++;
			n -= take;
			from += take;
		}
		pos += c;
	}
	return k;
}

/* Mean |x - dc|^2 over n samples starting at from (span). */
static float seg_power(const struct esp_sdr_rx_span *sp, uint32_t from, uint32_t n, float dci, float dcq)
{
	struct dect_seg s[6];
	const int k = subsegs(sp, from, n, s);
	float acc = 0;
	uint32_t m = 0;
	for (int i = 0; i < k; i++)
		for (uint32_t j = 0; j < s[i].count; j += 2, m++) {
			const float a = (float)esp_sdr_rx_i(s[i].words[j]) - dci, b = (float)esp_sdr_rx_q(s[i].words[j]) - dcq;
			acc += a * a + b * b;
		}
	return m ? acc / (float)m : 0;
}

/* A packet that starts at the slot boundary, PRE_US into the window; PPs land ~2-3 us late (round trip + their
 * timing), so search -3..+7 us around it. */
static int decode(const struct dect_seg *s, int k)
{
	struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ, .corr_min = 0.7f, .polarity = 1,
				  .search_lo = (PRE_US - 3) * 16, .search_hi = (PRE_US + 7) * 16,
				  .decim = 4 /* strong, nearby PP: half the receiver work */};
	return dect_rx_process(&cfg, s, k, rxwork, pk, 4);
}

static void log_pkt(uint32_t frame, int slot, const struct dect_pkt *p, char sent)
{
	if (nlg >= LOG_MAX) return;
	struct logent *e = &lg[nlg++];
	struct dect_ahdr h;
	dect_ahdr_parse(p->a, &h);
	e->frame = frame;
	e->slot = (uint8_t)slot;
	e->ta = h.ta;
	e->ba = h.ba;
	e->crc = p->a_crc_ok;
	e->tail = dect_atail(p->a);
	e->pwr = (int8_t)p->power_db;
	e->cfo_k = (int16_t)(p->cfo_hz / 1000);
	e->fp_tail = (uint8_t)sent;
	e->off = (int16_t)((int32_t)p->pos - PRE_US * 16);
}

static void log_dump(void)
{
	static const char *const ta_name[8] = {"Ct0", "Ct1", "NtCL", "Nt", "Qt", "Esc", "Mt", "MtF"};
	for (int i = 0; i < nlg; i++) {
		const struct logent *e = &lg[i];
		P("  f%5lu s%2u we:%c  PP %s%-4s ba=%u %010llx", (unsigned long)e->frame, e->slot, e->fp_tail ? e->fp_tail : '-',
		  e->crc ? "" : "x", ta_name[e->ta], e->ba, (unsigned long long)e->tail);
		if (e->ta >= 6 && tb(e->tail, 0, 4) == 0)
			P("  [bcc cmd %u fmid %03x pmid %05x]", tb(e->tail, 4, 4), tb(e->tail, 8, 12), tb(e->tail, 20, 20));
		P("  %ddB %+dk off %+d\n", e->pwr, e->cfo_k, e->off);
		if ((i & 15) == 15) vTaskDelay(1);
	}
}

/* ---- this run's state: the bearer (one PP at a time) and counters for the end-of-run report */
enum fp_state { IDLE, BEARER };
static struct {
	enum fp_state st;
	int slot;          /* the PP's slot (0-23) */
	bool rev;          /* reverse half: the PP in slot 0-11, we in slot + 12 of the same frame; else we in slot - 12 */
	uint32_t conf_frame; /* frame of our bearer confirm */
	bool q2_next;      /* our next header acknowledges the PP's last burst (its A-field CRC passed) */
	uint32_t ct_frame; /* frame whose packet carries one of our CS segments */
	bool ct_sent;      /* ... and it went out */
	int miss;          /* frames without a good PP burst */
} B;
static struct {
	uint32_t conf_sent, ar, ar_late, bearers, rev, rv_skip, late, rxerr, pp_ok, gate;
	uint32_t max_proc, max_dec, max_gate; /* cycles */
} S;
static uint32_t quiet_until[24]; /* slot k carried someone else's bursts: skip it until this frame */
static unsigned g_fmid;
static uint32_t hl_rx_seen, hl_rx_frame;

static void max_cyc(uint32_t *m, uint32_t since)
{
	const uint32_t d = sdr_cycles32() - since;
	if (d > *m) *m = d;
}

/* Fire a prepared wave (w_b: the bearer packet in DAC bank 1) at t; false if too late or the TX failed. */
static bool fire_at(const uint32_t *w, size_t n, uint64_t t)
{
	if ((int64_t)(t - sdr_cycles64()) < (int64_t)US(1400)) {
		S.late++;
		return false;
	}
	wait_until(t, 1300);
	if ((w == w_b ? rtx_fire_b1(n, (uint32_t)t) : rtx_fire(w, n, (uint32_t)t, NULL)) != 0) {
		S.late++;
		return false;
	}
	return true;
}

/* Energy-gate and decode PP slots k0..k1 of a span taken in the frame starting at F; returns true with the slot and
 * A-field tail of the first access request found. */
static bool scan_span(const struct esp_sdr_rx_span *sp, uint64_t F, int k0, int k1, uint32_t f, int *kout, uint64_t *tout)
{
	/* DC and noise from the first PRE_US of the span (before the first slot) */
	float dci = 0, dcq = 0;
	for (int i = 0; i < 256; i++) {
		dci += esp_sdr_rx_i(sp->seg[0].words[i]);
		dcq += esp_sdr_rx_q(sp->seg[0].words[i]);
	}
	dci /= 256;
	dcq /= 256;
	const float noise = seg_power(sp, 0, 256, dci, dcq) + 4.0f;
	for (int k = k0; k <= k1; k++) {
		const uint64_t ts = F + (uint64_t)k * SLOT_CYC;
		const int64_t off = (int64_t)(ts - sp->t0) / CYC_PER_SAMPLE;
		if (off < PRE_US * 16) {
			if (nglog < GLOG_MAX) glog[nglog++] = (struct gatelog){f, (uint8_t)k, 254, 0, 0, (int16_t)off};
			continue;
		}
		const uint32_t g0 = sdr_cycles32();
		const float pw = seg_power(sp, (uint32_t)off, 640, dci, dcq);
		max_cyc(&S.max_gate, g0);
		if (pw > 3.0f * noise && pw < 8.0f * noise && nglog < GLOG_MAX)
			glog[nglog++] = (struct gatelog){f, (uint8_t)k, 255, 0, (int16_t)(10.0f * pw / noise), 0};
		if (pw < 8.0f * noise || f < quiet_until[k]) continue;
		S.gate++;
		struct dect_seg sg[6];
		const int ns = subsegs(sp, (uint32_t)(off - PRE_US * 16), WIN_P00, sg);
		const uint32_t d0 = sdr_cycles32();
		const int np = decode(sg, ns);
		max_cyc(&S.max_dec, d0);
		if (nglog < GLOG_MAX) {
			int nok = 0;
			for (int i = 0; i < np; i++) nok += pk[i].a_crc_ok;
			const float r = 10.0f * pw / noise;
			glog[nglog++] = (struct gatelog){f, (uint8_t)k, (uint8_t)np, (uint8_t)nok, (int16_t)(r > 32000 ? 32000 : r),
							 np ? (int16_t)((int32_t)pk[0].pos - PRE_US * 16) : 0};
		}
		/* power but no PP packet (often the neighbouring base drifting through our slots): look less often */
		bool pp = false;
		for (int i = 0; i < np; i++) pp |= pk[i].a_crc_ok && !pk[i].fp;
		if (!pp) {
			quiet_until[k] = f + 4;
			continue;
		}
		for (int i = 0; i < np; i++) {
			const struct dect_pkt *p = &pk[i];
			if (!p->a_crc_ok || p->fp) continue;
			const uint64_t t = dect_atail(p->a);
			struct dect_ahdr h;
			dect_ahdr_parse(p->a, &h);
			/* MT, first PP transmission: access request */
			const bool ar = h.ta == DECT_TA_PT && tb(t, 0, 4) == 0 && tb(t, 4, 4) == MT_ACCESS_REQUEST;
			if (nlg < 40 || ar) log_pkt(f, k, p, 0);
			if (!ar) {
				/* not an access request (e.g. the PP's IPEI bursts): ignore this slot for a while */
				quiet_until[k] = f + 10;
				continue;
			}
			*kout = k;
			*tout = t;
			return true;
		}
	}
	return false;
}

static void bearer_begin(struct fp_cfg *c, int k, bool rev, uint32_t conf_frame)
{
	B.st = BEARER;
	B.slot = k;
	B.rev = rev;
	B.conf_frame = conf_frame;
	B.q2_next = false;
	B.ct_frame = UINT32_MAX;
	B.ct_sent = false;
	B.miss = 0;
	S.bearers++;
	if (rev) S.rev++;
	dlc_init(&g_dlc, 0 /* LSIG: no assigned PMID yet */, dlc_log, NULL);
	nwk_start(c);
}

/* IDLE: listen to PP slots k0..k1 for an access request to us and answer it with a bearer confirm.
 * rev (slots 0-11): the confirm goes out at once, slot + 12 of this frame; else (slots 12-23) from the TX part of
 * the next frame, slot - 12. True if a bearer started. */
static bool idle_rx(struct fp_cfg *c, uint64_t F, uint32_t f, double frame_cyc, int k0, int k1, bool rev)
{
	/* 4 us more than the lead a slot needs: the capture starts a few us after trx */
	const uint64_t trx = F + (uint64_t)k0 * SLOT_CYC - US(PRE_US + 4);
	if (rev && (int64_t)(trx - sdr_cycles64()) < (int64_t)US(1050)) {
		S.rv_skip++;
		return false;
	}
	const uint32_t n = (uint32_t)(k1 - k0 + 1) * (SLOT_CYC / CYC_PER_SAMPLE) + 2 * PRE_US * 16 + 4 * 16;
	struct esp_sdr_rx_span sp;
	/* the span set-up (marking the whole sample ring, gain refresh) runs before it waits for trx and takes ~0.6 ms:
	 * with less lead the span started ~400 us late and the first slots were never heard */
	wait_until(trx, 1000);
	if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, n, trx, 2000, NULL, NULL, &sp) != 0) {
		S.rxerr++;
		return false;
	}
	const uint32_t p0 = sdr_cycles32();
	int k = -1;
	uint64_t t = 0;
	const bool ar = scan_span(&sp, F, k0, k1, f, &k, &t);
	max_cyc(&S.max_proc, p0);
	if (!ar || tb(t, 8, 12) != g_fmid) return false;
	S.ar++;
	/* make the reply first, then check it can still go out (~1.4 ms of TX session set-up before it) */
	const uint32_t cf = rev ? f : f + 1;
	make32(DECT_TA_MT, mt_tail(MT_BEARER_CONFIRM, g_fmid, tb(t, 20, 20)), cf & 15);
	const uint64_t due = rev ? F + (uint64_t)(k + 12) * SLOT_CYC
				 : F + (uint64_t)llround(frame_cyc) + (uint64_t)(k - 12) * SLOT_CYC;
	if ((int64_t)(due - sdr_cycles64()) < (int64_t)US(1450)) {
		S.ar_late++;
		return false;
	}
	bearer_begin(c, k, rev, cf);
	if (rev && fire_at(w_b, n_b, due)) S.conf_sent++;
	return true;
}

/* BEARER: the PP's burst of this frame: B-field to the host, A-field to the DLC, the ack for our next header, and
 * whether the bearer is lost or released. ct_now: this burst acknowledges our last CS segment; logc: what we sent. */
static void bearer_rx(const struct fp_cfg *c, uint64_t F, uint32_t f, bool ct_now, char logc)
{
	const uint64_t trx = F + (uint64_t)B.slot * SLOT_CYC - US(PRE_US);
	struct esp_sdr_rx_burst b;
	uint64_t t0;
	bool good = false;
	wait_until(trx, 200);
	/* during a call the whole P32 (B-field: the PP's voice), else the A-field only */
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, g_audio ? WIN_P32 : WIN_P00, &b, trx, 1000, &t0) != 0) {
		S.rxerr++;
	} else {
		const uint32_t p0 = sdr_cycles32();
		struct dect_seg sg = {b.words, (uint32_t)b.count};
		const int np = decode(&sg, 1);
		for (int i = 0; i < np && !good; i++) {
			const struct dect_pkt *p = &pk[i];
			if (p->fp) continue;
			log_pkt(f, B.slot, p, logc);
			if (!p->a_crc_ok) continue;
			good = true;
			S.pp_ok++;
			pp_bfield(p, f);
			struct dect_ahdr h;
			dect_ahdr_parse(p->a, &h);
			const uint64_t t = dect_atail(p->a);
			dlc_frame_now = f;
			if (ct_now) dlc_tx_result(&g_dlc, B.ct_sent && h.q2), ct_now = false; /* the PP's Q2 acks it */
			if (h.ta <= 1) dlc_rx_segment(&g_dlc, h.ta, p->a + 1);                /* Ct0 / Ct1 */
			if (h.ta >= 6 && tb(t, 0, 4) == 0 && tb(t, 4, 4) == MT_RELEASE) B.st = IDLE;
		}
		if (!good && np == 0) log_pkt(f, B.slot, &(struct dect_pkt){0}, logc), lg[nlg - 1].crc = 0, lg[nlg - 1].ta = 0;
		max_cyc(&S.max_proc, p0);
	}
	if (ct_now) dlc_tx_result(&g_dlc, false);
	B.q2_next = good;
	B.miss = good ? 0 : B.miss + 1;
	if (B.miss > MISS_MAX && !c->test) B.st = IDLE;
}

/* BEARER: our packet for frame pf into w_b (made in frame f): Qt in frame 8, a CS segment in odd frames if the DLC
 * has one (T-MUX: MT, CT, NT priority), else Nt. Returns 'Q', 'c' or 'N'. */
static char bearer_next(const struct fp_cfg *c, uint32_t f, uint32_t pf, uint32_t mf)
{
	const unsigned nf = pf & 15;
	unsigned num;
	uint8_t seg[DLC_SEG];
	dlc_tick(&g_dlc, f);
	B.ct_sent = false;
	if (nf == 8) {
		make32q(DECT_TA_QT, B.q2_next, qt_tail_bearer(c, mf), nf);
		return 'Q';
	}
	if ((nf & 1) && dlc_tx_segment(&g_dlc, &num, seg)) {
		uint64_t tl = 0;
		for (int i = 0; i < DLC_SEG; i++) tl = tl << 8 | seg[i];
		make32q((uint8_t)num, B.q2_next, tl, nf);
		B.ct_frame = pf;
		return 'c';
	}
	make32q(DECT_TA_NT, B.q2_next, c->rfpi, nf);
	return 'N';
}

static unsigned parse_hex(const char *p, uint8_t *out, unsigned max)
{
	unsigned n = 0;
	for (; hexval(p[0]) >= 0 && hexval(p[1]) >= 0 && n < max; p += 2) out[n++] = (uint8_t)(hexval(p[0]) << 4 | hexval(p[1]));
	return n;
}

/* A host command (hlink.h) other than hangup / quit / ping. */
static void host_command(const char *cmd, uint32_t f)
{
	if (!strncmp(cmd, "ring ", 5) || !strncmp(cmd, "page ", 5)) {
		if (B.st != IDLE) {
			hl_event(g_hl, "ring failed"); /* busy: a bearer is up */
			return;
		}
		/* ring <tpui16 hex> [!<CC-SETUP IEs after basic service>]: short page, W 0 (default individual TPUI), LCE
		 * header 100 (voice) */
		char *e = NULL;
		const unsigned long tpui = strtoul(cmd + 5, &e, 16);
		g_hl->ring_raw_len = e && e[0] == ' ' && e[1] == '!' ? parse_hex(e + 2, g_hl->ring_raw, sizeof g_hl->ring_raw) : 0;
		g_hl->ring_link_only = cmd[0] == 'p';
		g_hl->ring_bs = 0x40000u | (uint32_t)(tpui & 0xffff);
		g_hl->ring_until = f + 1000;
		g_hl->ring_on = true;
		make(w_mt, &n_pt, DECT_TA_PT, pt_short_page(g_hl->ring_bs));
		hl_event(g_hl, "paging");
	} else if ((!strncmp(cmd, "send ", 5) || !strncmp(cmd, "info ", 5) || !strncmp(cmd, "facility ", 9)) &&
	           B.st == BEARER && g_nwkp) {
		uint8_t m[NWK_MSG_MAX - 2];
		const unsigned off = cmd[0] == 'f' ? 9 : 5;
		const unsigned n = parse_hex(cmd + off, m, sizeof m);
		if (cmd[0] == 'i') nwk_ft_cc_info(&g_nwk, m, n);
		else if (cmd[0] == 'f') nwk_ft_cc_facility(&g_nwk, m, n);
		else if (n >= 2) nwk_ft_send_raw(&g_nwk, m, n);
	}
}

/* Once per frame: what the host sent. False: stop (quit, or the host is gone). */
static bool host_link(uint32_t f)
{
	hl_poll(g_hl);
	if (g_hl->quit) return false;
	if (!(f & 1)) hl_time(g_hl, f); /* the host measures the crystal against NTP */
	/* the bridge is gone (no data for 10 s): stop transmitting */
	if (g_hl->n_rx != hl_rx_seen) hl_rx_seen = g_hl->n_rx, hl_rx_frame = f;
	else if (f - hl_rx_frame > 1000) {
		P("fp: host link silent for 10 s, stopping\n");
		return false;
	}
	if (g_hl->hangup) {
		g_hl->hangup = false;
		if (g_nwkp && B.st == BEARER) nwk_ft_release(&g_nwk);
		if (g_hl->ring_on) g_hl->ring_on = false, hl_event(g_hl, "ring failed");
	}
	if (g_hl->cmd[0]) {
		host_command(g_hl->cmd, f);
		g_hl->cmd[0] = 0;
	}
	if (g_hl->ring_on && (int32_t)(f - g_hl->ring_until) > 0) {
		g_hl->ring_on = false;
		hl_event(g_hl, "ring failed");
	}
	return true;
}

static void free_run_buffers(void)
{
	free(dlg);
	free(nwl);
	free(g_dlcp);
	free(g_nwkp);
	free(g_hl);
	free(lg);
	dlg = NULL;
	nwl = NULL;
	g_dlcp = NULL;
	g_nwkp = NULL;
	g_hl = NULL;
	lg = NULL;
}

int fp_run(struct fp_cfg *c, void *scratch, size_t scratch_len)
{
	const size_t wave_b = RTX_MAX * sizeof(uint32_t);
	if (scratch_len < 3 * wave_b + dect_rx_work_bytes(WIN_P32)) return -ENOMEM;
	w_nt = (uint32_t *)scratch;
	w_qt = w_nt + RTX_MAX;
	w_mt = w_qt + RTX_MAX;
	rxwork = w_mt + RTX_MAX;
	w_b = rtx_bank1();
	const size_t heap0 = heap_caps_get_free_size(MALLOC_CAP_8BIT), big0 = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
	g_dlcp = calloc(1, sizeof(*g_dlcp));
	g_nwkp = calloc(1, sizeof(*g_nwkp));
	dlg = malloc(DLOG_MAX * sizeof(*dlg));
	nwl = malloc(NLOG_MAX * sizeof(*nwl));
	lg = malloc(LOG_MAX * sizeof(*lg));
	g_hl = c->host_link ? malloc(sizeof(*g_hl)) : NULL;
	if (!g_dlcp || !g_nwkp || !dlg || !nwl || !lg || (c->host_link && !g_hl)) {
		P("fp: out of memory (free %u, largest block %u)\n", (unsigned)heap0, (unsigned)big0);
		free_run_buffers();
		return -ENOMEM;
	}
	ndlg = nnwl = nglog = nlg = 0;
	memset(&B, 0, sizeof B);
	memset(&S, 0, sizeof S);
	memset(quiet_until, 0, sizeof quiet_until);
	B.st = IDLE;
	B.ct_frame = UINT32_MAX;
	n_b_ok = n_b_bad = n_b_none = 0;
	hl_rx_seen = hl_rx_frame = 0;
	g_c = c;
	if (g_hl) hl_init(g_hl);
	dlc_init(&g_dlc, 0, dlc_log, NULL);
	nwk_start(c);
	rtx_init(NULL);
	rtx_set_carrier(c->carrier_khz);
	esp_sdr_tx_set_gain(c->tx_gain);
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(150);

	g_fmid = (unsigned)(c->rfpi & 0xfff);
	g_audio_mode = (unsigned)c->audio_mode & 3;
	g_audio = c->test; /* bench: the bearer carries the tone */
	c->slot_now = BEACON_SLOT;
	make(w_nt, &n_nt, DECT_TA_NT, c->rfpi);
	uint32_t g0 = sdr_cycles32();
	make(w_qt, &n_qt, DECT_TA_QT, qt_tail(c, 0));
	const uint32_t gen_us = sdr_cycles_to_us(sdr_cycles32() - g0);
	make32(DECT_TA_NT, c->rfpi, 0); /* first call fills tables */
	g0 = sdr_cycles32();
	make32(DECT_TA_MT, mt_tail(MT_BEARER_CONFIRM, g_fmid, 0xe1234), 1);
	const uint32_t gen32_us = sdr_cycles_to_us(sdr_cycles32() - g0);

	const double frame_cyc = FRAME_CYC * (1.0 + esp_sdr_get_freq_corr_ppb() * 1e-9);
	const uint64_t T0 = sdr_cycles64() + US(30000);
	const uint32_t frames = (uint32_t)c->seconds * 100u;
	uint32_t mf = 0; /* multiframe number */

	if (c->test) {
		/* bench test: pretend a PP asked in slot 20 (testrev: slot 3, reverse half), so the bearer TX can be
		 * checked with an SDR */
		B.st = BEARER;
		B.slot = c->test_rev ? 3 : 20;
		B.rev = c->test_rev;
		B.conf_frame = 0;
		make32(DECT_TA_MT, mt_tail(MT_BEARER_CONFIRM, g_fmid, 0xe1234), 0);
	}
	P("fp: P32 wave %u us, heap free %u (largest %u) before alloc\n", (unsigned)gen32_us, (unsigned)heap0, (unsigned)big0);
	P("fp: RFPI %010llx FMID %03x carrier %d, %d s, tx gain %d, %s, %s pin %s; wave %u us\n",
	  (unsigned long long)c->rfpi, g_fmid, c->carrier, c->seconds, c->tx_gain, c->open ? "registration OPEN" : "closed",
	  c->no_key_alloc ? "no key allocation" : "DSAA key allocation", c->pin, (unsigned)gen_us);

	for (uint32_t f = 0; f < frames; f++) {
		const uint64_t F = T0 + (uint64_t)llround(f * frame_cyc);
		const uint32_t fn = f & 15;
		g_up_st = 0;
		if (g_hl && !host_link(f)) break;

		if (B.st == BEARER && B.rev) {
			/* reverse half: the PP's slot 0-11 comes before our reply in slot + 12, in the same frame */
			bearer_rx(c, F, f, f - 1 == B.ct_frame, f - 1 == B.conf_frame ? 'C' : f - 1 == B.ct_frame ? 'c' : '-');
			if (B.st == BEARER) {
				const char sent = bearer_next(c, f, f, mf); /* this frame's packet, then it goes out */
				if (fire_at(w_b, n_b, F + (uint64_t)(B.slot + 12) * SLOT_CYC) && sent == 'c') B.ct_sent = true;
			}
		} else if (!(B.st == IDLE && (f & 1) && !c->test && idle_rx(c, F, f, frame_cyc, RV_FIRST, RV_LAST, true))) {
			/* ---- TX: beacon (Nt, Qt in frame 8, paging in frame 0), or our bearer packet in slot - 12 */
			const uint32_t *w = w_b;
			size_t wn = n_b;
			int txslot = B.slot - 12;
			char sent;
			if (B.st == IDLE) {
				txslot = BEACON_SLOT;
				if (fn == 8) w = w_qt, wn = n_qt, sent = 'Q';
				else if (fn == 0 && g_hl && g_hl->ring_on) w = w_mt, wn = n_pt, sent = 'P';
				else if (fn == 2 || fn == 4 || fn == 12) {
					/* Pt zero-length pages: RFP status, blind-slot mask and the dummy bearer position;
					 * some handsets wait for these before sending an access request. The mask bits of the
					 * pairs we listen on (6..9 = slots 18..21) are 0: one handset took a 1 bit as blind
					 * (it sent its access requests in pairs 11 and 1 while the mask had 6..9 set) */
					const unsigned mask = ~((1u << (11 - 6)) | (1u << (11 - 7)) | (1u << (11 - 8)) |
								(1u << (11 - 9))) & 0xfff;
					const uint64_t tl = fn == 2 ? pt_zero_page(c->rfpi, 0xa, 0x00f)
							    : fn == 4 ? pt_zero_page(c->rfpi, 1, mask)
								      : pt_zero_page(c->rfpi, 5, (BEACON_SLOT << 8) | (unsigned)c->carrier);
					make(w_mt, &n_pt, DECT_TA_PT, tl);
					w = w_mt, wn = n_pt, sent = 'P';
				} else w = w_nt, wn = n_nt, sent = 'N';
			} else {
				/* w_b was made for this frame (after the last RX, or on the access request) */
				sent = f == B.conf_frame ? 'C' : fn == 8 ? 'Q' : f == B.ct_frame ? 'c' : 'N';
				/* bench test: odd frames send the P00 Nt from bank 0 in the same slot, to compare the timing */
				if (c->test && (f & 1) && f != B.conf_frame) w = w_nt, wn = n_nt, sent = 'n';
			}
			if (fire_at(w, wn, F + (uint64_t)txslot * SLOT_CYC)) {
				if (sent == 'C') S.conf_sent++;
				else if (sent == 'c') B.ct_sent = true;
			}
			/* ---- RX: access requests in PP slots RX_FIRST..RX_LAST, or the PP's burst */
			if (B.st == IDLE) idle_rx(c, F, f, frame_cyc, RX_FIRST, RX_LAST, false);
			else bearer_rx(c, F, f, f == B.ct_frame, sent);
		}

		/* ---- end of frame: audio to the host, next bearer packet, multiframe */
		if (g_audio && g_hl) {
			if (!g_up_st) memset(g_up, 0xff, sizeof g_up);
			hl_up(g_hl, g_up_st, g_up);
			hl_poll(g_hl);
		}
		if (B.st == IDLE && !c->test && g_audio) {
			g_audio = false;
			if (g_hl) hl_event(g_hl, "call down");
		}
		c->slot_now = B.st == IDLE ? BEACON_SLOT : B.rev ? B.slot + 12 : B.slot - 12;
		if (B.st == BEARER && !B.rev && f + 1 != B.conf_frame) bearer_next(c, f, f + 1, mf);
		if (fn == 15) {
			mf++;
			make(w_qt, &n_qt, DECT_TA_QT, qt_tail(c, mf));
		}
		if (B.st == IDLE && f % 500 == 499)
			P("fp: %lus access_requests %lu bearers %lu pp_ok %lu late %lu rxerr %lu proc max %lu us, gate %lu (max %lu us), "
			  "decode max %lu us\n",
			  (unsigned long)(f + 1) / 100, (unsigned long)S.ar, (unsigned long)S.bearers, (unsigned long)S.pp_ok,
			  (unsigned long)S.late, (unsigned long)S.rxerr, (unsigned long)sdr_cycles_to_us(S.max_proc),
			  (unsigned long)S.gate, (unsigned long)sdr_cycles_to_us(S.max_gate), (unsigned long)sdr_cycles_to_us(S.max_dec));
	}
	esp_sdr_fastlock_enable(0);
	if (g_hl) {
		hl_event(g_hl, "fp end");
		P("fp: host link: up %lu (cut %lu, max wait %lu us) down %lu, underruns %lu overruns %lu, events %lu\n",
		  (unsigned long)g_hl->n_up, (unsigned long)g_hl->n_up_short, (unsigned long)g_hl->max_wait_us,
		  (unsigned long)g_hl->n_down, (unsigned long)g_hl->n_under, (unsigned long)g_hl->n_over,
		  (unsigned long)g_hl->n_ev);
	}
	P("fp: PP B-fields: good %lu, X-CRC bad %lu, none %lu\n", (unsigned long)n_b_ok, (unsigned long)n_b_bad,
	  (unsigned long)n_b_none);
	P("fp: confirms sent %lu; reverse half: bearers %lu, spans skipped (no time) %lu\n", (unsigned long)S.conf_sent,
	  (unsigned long)S.rev, (unsigned long)S.rv_skip);
	nwk_keep();
	dlc_dump();
	P("fp: done. access_requests %lu (too late to answer %lu) bearers %lu pp_ok %lu late %lu rxerr %lu proc max %lu us; log %d:\n",
	  (unsigned long)S.ar, (unsigned long)S.ar_late, (unsigned long)S.bearers, (unsigned long)S.pp_ok,
	  (unsigned long)S.late, (unsigned long)S.rxerr, (unsigned long)sdr_cycles_to_us(S.max_proc), nlg);
	log_dump();
	free_run_buffers();
	return 0;
}
