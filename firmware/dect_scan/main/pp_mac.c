/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A DECT handset (PP MAC + a small PT NWK layer). TRANSMITS once it has a base.
 *
 * Frame plan (slot = 416.67 us, FP slots 0-11, PP slots 12-23):
 *   lock:   gapless spans until the base's Qt (static system info: its slot) arrives in frame 8; from then the
 *           base's frame start and period are followed on every beacon we receive.
 *   idle:   RX the beacon slot every frame.
 *   access: an access request (Mt, first PP transmission) in PP slot PP_SLOT of an even frame; the base answers with
 *           a bearer confirm in FP slot PP_SLOT - 12 of the next frame.
 *   bearer: every frame RX FP slot PP_SLOT - 12 (A-field: Q2, Ct segments, Mt release; B-field: the base's voice),
 *           then TX PP slot PP_SLOT (Ct segment if the DLC has one, else Nt; our voice: the test tone).
 * The NWK side (pt_* below): access rights with DSAA key allocation, location registration, authentication of
 * the PT, an outgoing call with its digits in CC-INFO, release. */
#include <errno.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_random.h>
#include <esp_sdr/esp_sdr.h>

#include "dect_auth.h"
#include "dect_dlc.h"
#include "dect_nwk.h"
#include "dect_phy.h"
#include "pp_mac.h"
#include "radio_tx.h"
#include "sdr_os.h"
#include "tone_g726.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

#define FS             16000000.0
#define CYC_PER_SAMPLE 15u
#define FRAME_CYC      2400000.0
#define SLOT_CYC       100000u
#define US(x)          ((uint64_t)(x) * 240u)
#define PRE_US         20
#define WIN_A          (PRE_US * 2 * 16 + 96 * 14 + 200)  /* samples for an A-field */
#define WIN_B          (PRE_US * 2 * 16 + 420 * 14 + 400) /* a full slot */
#define PP_SLOT        20
#define MISS_MAX       50
#define LOST_MAX       300 /* idle frames without a beacon: lost the base */
#define NLOG_MAX       64
#define NLOG_LEN       150

#define MT_ACCESS_REQUEST 0
#define MT_BEARER_CONFIRM 4
#define MT_RELEASE        15

static uint32_t *w_a, *w_b; /* access request (P00), bearer packet (bank 1) */
static size_t n_a, n_b;
static void *rxwork;
static struct dect_pkt pk[4];

/* ---- timing: the base's frame start fref (our cycles) at frame number fnum, and its frame length */
static struct {
	uint64_t fref;
	uint32_t fnum;  /* our frame counter at fref; (counter & 15) is the base's frame number */
	double period;
	int fp_slot;    /* the base's beacon (dummy bearer) slot */
	uint64_t rfpi;
	uint32_t hits, misses, errs;
	double err_abs; /* cycles */
} T;

static uint64_t frame_start(uint32_t f)
{
	return T.fref + (uint64_t)llround((double)(int32_t)(f - T.fnum) * T.period);
}

/* A packet of the base at cycle t in slot k of frame f: phase to it, period a little towards it. */
static void track(uint64_t t, int k, uint32_t f)
{
	const uint64_t pred = frame_start(f) + (uint64_t)k * SLOT_CYC;
	const double e = (double)(int64_t)(t - pred);
	const int32_t df = (int32_t)(f - T.fnum);
	if (df > 0) T.period += 0.05 * e / df;
	T.fref = t - (uint64_t)k * SLOT_CYC;
	T.fnum = f;
	T.hits++;
	T.err_abs += fabs(e);
}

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

static bool fire(const uint32_t *w, size_t n, uint64_t t)
{
	if ((int64_t)(t - sdr_cycles64()) < (int64_t)US(1400)) return false;
	wait_until(t, 1300);
	return (w == w_b ? rtx_fire_b1(n, (uint32_t)t) : rtx_fire(w, n, (uint32_t)t, NULL)) == 0;
}

/* The base's packets in a window that starts PRE_US before slot k of frame f. */
static int rx_slot(uint32_t f, int k, bool full, uint64_t *t0)
{
	const uint64_t at = frame_start(f) + (uint64_t)k * SLOT_CYC - US(PRE_US);
	struct esp_sdr_rx_burst b;
	if ((int64_t)(at - sdr_cycles64()) < (int64_t)US(300)) return -1;
	wait_until(at, 200);
	if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, full ? WIN_B : WIN_A, &b, at, 1000, t0) != 0) return -1;
	struct dect_seg sg = {b.words, (uint32_t)b.count};
	struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ, .corr_min = 0.7f, .polarity = 1,
				  .search_lo = 0, .search_hi = 2 * PRE_US * 16,
				  .decim = full ? 4 : 0 /* the base is strong: half the work, so the B-field fits before our slot */};
	return dect_rx_process(&cfg, &sg, 1, rxwork, pk, 4);
}

static const struct dect_pkt *fp_pkt(int n)
{
	for (int i = 0; i < n; i++)
		if (pk[i].fp && pk[i].a_crc_ok) return &pk[i];
	return NULL;
}

/* ---- log for the end of the run */
static char (*nwl)[NLOG_LEN];
static int nnwl;
static uint32_t g_f;

static void plog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void plog(const char *fmt, ...)
{
	if (!nwl || nnwl >= NLOG_MAX) return;
	int o = snprintf(nwl[nnwl], NLOG_LEN, "f%lu ", (unsigned long)g_f);
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(nwl[nnwl] + o, NLOG_LEN - o, fmt, ap);
	va_end(ap);
	nnwl++;
}

static void hexs(char *out, size_t cap, const uint8_t *v, unsigned len)
{
	size_t o = 0;
	out[0] = 0;
	for (unsigned i = 0; i < len && o + 3 < cap; i++) o += (size_t)snprintf(out + o, cap - o, "%02x", v[i]);
}

/* ---- PT NWK */
static struct dlc *g_dlcp;
#define g_dlc (*g_dlcp)
static struct pt_cfg *g_c;

static struct {
	enum pt_state st;
	uint8_t rand_p[8], ks2[16];
	uint32_t call_at, call_until;
	bool digits_sent;
	uint32_t n_rx, n_tx, n_b_ok, n_b_bad;
	bool audio;
	unsigned tone_pos;
} N;

static void nsend(const uint8_t *m, unsigned len, const char *what)
{
	char h[2 * NWK_MSG_MAX + 1];
	hexs(h, sizeof h, m, len);
	plog("nwk -> %s %s", what, h);
	N.n_tx++;
	if (!dlc_send_msg(&g_dlc, m, len)) plog("dlc: queue full");
}

static unsigned put_pi(uint8_t *m)
{
	/* <<PORTABLE-IDENTITY>>: IPUI, type N, 40 bits */
	m[0] = IE_PORTABLE_IDENTITY;
	m[1] = 7;
	m[2] = 0x80;
	m[3] = 0x80 | 40;
	memcpy(m + 4, g_c->ipui, 5);
	return 9;
}

static unsigned put_park(uint8_t *m)
{
	/* <<FIXED-IDENTITY>> ARI + RPN, as our base's handsets send it */
	m[0] = IE_FIXED_IDENTITY;
	m[1] = 7;
	m[2] = 0x80 | 0x20;
	m[3] = 0x80 | 37;
	for (int i = 0; i < 5; i++) m[4 + i] = (uint8_t)(T.rfpi >> (32 - 8 * i));
	return 9;
}

static void pt_access_rights(void)
{
	uint8_t m[NWK_MSG_MAX];
	unsigned n = 0;
	m[n++] = NWK_PD_MM; /* TI 0, from the originator */
	m[n++] = MM_ACCESS_RIGHTS_REQ;
	n += put_pi(m + n);
	const uint8_t at[] = {IE_AUTH_TYPE, 3, 0x01 /* DSAA */, 0x08 /* UAK 8 */, 0x08};
	memcpy(m + n, at, sizeof at);
	n += sizeof at;
	nsend(m, n, "ACCESS-RIGHTS-REQUEST");
	N.st = PT_AR_SENT;
}

static void pt_locate(void)
{
	uint8_t m[NWK_MSG_MAX];
	unsigned n = 0;
	m[n++] = 0x10 | NWK_PD_MM; /* TI 1 */
	m[n++] = MM_LOCATE_REQUEST;
	n += put_pi(m + n);
	nsend(m, n, "LOCATE-REQUEST");
	N.st = PT_LOC_SENT;
}

static void pt_setup(void)
{
	uint8_t m[NWK_MSG_MAX];
	unsigned n = 0;
	m[n++] = NWK_PD_CC; /* TI 0 */
	m[n++] = CC_SETUP;
	n += put_pi(m + n);
	n += put_park(m + n);
	m[n++] = IE_BASIC_SERVICE;
	m[n++] = 0x80; /* normal setup, basic speech */
	nsend(m, n, "CC-SETUP");
	N.st = PT_SETUP_SENT;
	N.digits_sent = false;
}

static void pt_digits(void)
{
	uint8_t m[NWK_MSG_MAX];
	const unsigned l = (unsigned)strlen(g_c->call);
	unsigned n = 0;
	m[n++] = NWK_PD_CC;
	m[n++] = CC_INFO;
	m[n++] = IE_MULTI_KEYPAD;
	m[n++] = (uint8_t)l;
	memcpy(m + n, g_c->call, l);
	n += l;
	nsend(m, n, "CC-INFO keypad");
	N.digits_sent = true;
}

static void pt_release(void)
{
	const uint8_t m[] = {NWK_PD_CC, CC_RELEASE, 0xe2, 0x00};
	nsend(m, sizeof m, "CC-RELEASE");
	N.st = PT_REL_SENT;
	N.audio = false;
}

/* What to do next on the link, once it is up (and after each step) */
static void pt_next(void)
{
	if (N.st == PT_NONE) {
		if (g_c->reg && !g_c->reg_ok) pt_access_rights();
		else pt_locate();
	} else if (N.st == PT_REGISTERED) {
		pt_locate();
	} else if (N.st == PT_LOCATED) {
		if (g_c->call[0]) pt_setup();
		else N.st = PT_DONE;
	}
}

static void rx_mm(const uint8_t *msg, unsigned len, uint8_t ti, bool to_orig)
{
	unsigned l1, l2;
	const uint8_t type = msg[1];
	uint8_t m[NWK_MSG_MAX];
	unsigned n = 0;
	switch (type) {
	case MM_KEY_ALLOCATE: {
		const uint8_t *rand_f = nwk_ie(msg, len, IE_RAND, &l1), *rs = nwk_ie(msg, len, IE_RS, &l2);
		if (!rand_f || l1 != 8 || !rs || l2 != 8) break;
		uint8_t ac[4], k[16], ks[16], res1[4];
		dect_pin_to_ac(g_c->pin, ac);
		dect_auth_b1(ac, 4, k);
		dect_auth_a11(k, rs, ks);
		dect_auth_a12(ks, rand_f, NULL, res1);
		dect_auth_a21(k, rs, N.ks2);
		esp_fill_random(N.rand_p, 8);
		m[n++] = (uint8_t)(0x80 | (ti & 7u) << 4 | NWK_PD_MM); /* in the base's transaction */
		m[n++] = MM_AUTH_REQUEST;
		const uint8_t at[] = {IE_AUTH_TYPE, 2, 0x01, 0x08};
		memcpy(m + n, at, sizeof at);
		n += sizeof at;
		m[n++] = IE_RAND, m[n++] = 8;
		memcpy(m + n, N.rand_p, 8), n += 8;
		m[n++] = IE_RES, m[n++] = 4;
		memcpy(m + n, res1, 4), n += 4;
		plog("nwk <- KEY-ALLOCATE");
		nsend(m, n, "AUTHENTICATION-REQUEST");
		N.st = PT_AUTH_SENT;
		return;
	}
	case MM_AUTH_REPLY: {
		const uint8_t *res2 = nwk_ie(msg, len, IE_RES, &l1);
		uint8_t x[4];
		dect_auth_a22(N.ks2, N.rand_p, x);
		const bool ok = res2 && l1 == 4 && !memcmp(res2, x, 4);
		plog("nwk <- AUTHENTICATION-REPLY res2 %s", ok ? "MATCHES" : "WRONG");
		if (ok) {
			memcpy(g_c->uak, N.ks2, 16);
			g_c->have_uak = true;
		}
		return;
	}
	case MM_ACCESS_RIGHTS_ACCEPT:
		plog("nwk <- ACCESS-RIGHTS-ACCEPT%s", g_c->have_uak ? " (UAK kept)" : " (no UAK!)");
		g_c->reg_ok = g_c->have_uak;
		N.st = PT_REGISTERED;
		pt_next();
		return;
	case MM_ACCESS_RIGHTS_REJECT:
		plog("nwk <- ACCESS-RIGHTS-REJECT");
		N.st = PT_DONE;
		return;
	case MM_AUTH_REQUEST: {
		/* the base authenticates us: RES1 = A12(A11(K(UAK), RS), RAND_F) */
		const uint8_t *rand_f = nwk_ie(msg, len, IE_RAND, &l1), *rs = nwk_ie(msg, len, IE_RS, &l2);
		if (!rand_f || l1 != 8 || !rs || l2 != 8 || !g_c->have_uak) {
			plog("nwk <- AUTHENTICATION-REQUEST: cannot answer (uak %d)", g_c->have_uak);
			m[n++] = (uint8_t)((to_orig ? 0 : 0x80) | (ti & 7u) << 4 | NWK_PD_MM);
			m[n++] = MM_AUTH_REJECT;
			nsend(m, n, "AUTHENTICATION-REJECT");
			return;
		}
		uint8_t k[16], ks[16], res[4], dck[8];
		dect_auth_b1(g_c->uak, 16, k);
		dect_auth_a11(k, rs, ks);
		dect_auth_a12(ks, rand_f, dck, res);
		m[n++] = (uint8_t)((to_orig ? 0 : 0x80) | (ti & 7u) << 4 | NWK_PD_MM);
		m[n++] = MM_AUTH_REPLY;
		m[n++] = IE_RES, m[n++] = 4;
		memcpy(m + n, res, 4), n += 4;
		plog("nwk <- AUTHENTICATION-REQUEST");
		nsend(m, n, "AUTHENTICATION-REPLY");
		return;
	}
	case MM_LOCATE_ACCEPT: {
		plog("nwk <- LOCATE-ACCEPT");
		const uint8_t *pi = nwk_ie(msg, len, IE_PORTABLE_IDENTITY, &l1);
		if (pi && l1) {
			const uint8_t a[] = {(uint8_t)(0x80 | (ti & 7u) << 4 | NWK_PD_MM), MM_TEMP_ID_ASSIGN_ACK};
			nsend(a, sizeof a, "TEMPORARY-IDENTITY-ASSIGN-ACK");
		}
		N.st = PT_LOCATED;
		pt_next();
		return;
	}
	case 0x56: /* LOCATE-REJECT */
		plog("nwk <- LOCATE-REJECT");
		N.st = PT_DONE;
		return;
	default:
		break;
	}
	char h[2 * NWK_MSG_MAX + 1];
	hexs(h, sizeof h, msg, len);
	plog("nwk <- MM %02x (not handled) %s", type, h);
}

static void rx_cc(const uint8_t *msg, unsigned len)
{
	const uint8_t type = msg[1];
	switch (type) {
	case CC_SETUP_ACK:
	case CC_CALL_PROC:
	case CC_ALERTING:
	case CC_CONNECT:
		plog("nwk <- CC %02x", type);
		if (type == CC_CONNECT) {
			const uint8_t a[] = {NWK_PD_CC, CC_CONNECT_ACK};
			(void)a; /* GAP: the PT does not acknowledge a CONNECT */
		}
		if (!N.digits_sent && g_c->call[0]) pt_digits();
		if (N.st != PT_CALL) {
			N.st = PT_CALL;
			N.audio = true;
			N.tone_pos = 0;
			N.call_until = g_f + (uint32_t)g_c->call_s * 100u;
		}
		return;
	case CC_INFO:
		plog("nwk <- CC-INFO (%u octets)", len);
		return;
	case CC_RELEASE: {
		plog("nwk <- CC-RELEASE");
		const uint8_t a[] = {0x80 | NWK_PD_CC, CC_RELEASE_COM};
		nsend(a, sizeof a, "CC-RELEASE-COM");
		N.st = PT_DONE;
		N.audio = false;
		return;
	}
	case CC_RELEASE_COM:
		plog("nwk <- CC-RELEASE-COM");
		N.st = PT_DONE;
		N.audio = false;
		return;
	default:
		break;
	}
	char h[2 * NWK_MSG_MAX + 1];
	hexs(h, sizeof h, msg, len);
	plog("nwk <- CC %02x (not handled) %s", type, h);
}

static void pt_rx(const uint8_t *msg, unsigned len)
{
	N.n_rx++;
	if (len < 2) return;
	const uint8_t pd = msg[0] & 0x0f, ti = (msg[0] >> 4) & 7u;
	const bool to_orig = msg[0] & 0x80; /* set: a reply in our transaction */
	if (pd == NWK_PD_MM) rx_mm(msg, len, ti, to_orig);
	else if (pd == NWK_PD_CC) rx_cc(msg, len);
	else {
		char h[2 * NWK_MSG_MAX + 1];
		hexs(h, sizeof h, msg, len);
		plog("nwk <- pd %u (not handled) %s", pd, h);
	}
}

static void dlc_ev(void *ctx, const struct dlc_event *e)
{
	(void)ctx;
	if (e->type == DLC_EV_MSG) pt_rx(e->data, e->len);
	else if (e->type == DLC_EV_FRAME_BAD) plog("dlc: bad frame in");
}

/* ---- bearer */
static struct {
	bool up, confirmed;
	uint32_t ar_frame;    /* frame of our access request */
	bool q2_next;         /* our next header acknowledges the base's packet of this frame */
	bool seg_sent;        /* the packet that went out carried a CS segment */
	int miss;
	uint32_t pmid;
	int releasing;        /* frames of Mt release still to send */
} B;
static unsigned g_fmid;

static void make_bearer(uint32_t f)
{
	uint8_t a[8], b[41], u[40];
	unsigned num;
	uint8_t seg[DLC_SEG];
	uint8_t ta = DECT_TA_NT;
	uint64_t tail = T.rfpi;
	B.seg_sent = false;
	dlc_tick(&g_dlc, f);
	if (B.releasing) {
		ta = DECT_TA_MT;
		tail = mt_tail(MT_RELEASE, g_fmid, B.pmid);
		B.releasing--;
	} else if (dlc_tx_segment(&g_dlc, &num, seg)) {
		ta = (uint8_t)num;
		tail = 0;
		for (int i = 0; i < DLC_SEG; i++) tail = tail << 8 | seg[i];
		B.seg_sent = true;
	}
	const struct dect_ahdr h = {ta, 0, 0, B.q2_next ? 1 : 0};
	a[0] = dect_ahdr_build(&h);
	dect_atail_set(a, tail);
	dect_afield_seal(a);
	if (N.audio && g_c->voice_up && g_c->voice_up(u)) {
		/* the mic */
	} else if (N.audio) {
		for (int i = 0; i < 40; i++) {
			u[i] = tone_g726[N.tone_pos++];
			if (N.tone_pos >= TONE_G726_LEN) N.tone_pos = 0;
		}
	} else {
		memset(u, 0xff, sizeof u);
	}
	dect_bfield_make(b, u, f & 15);
	n_b = rtx_make32(a, b, w_b);
}

/* ---- lock */
static bool acquire(void)
{
	const uint64_t give_up = sdr_cycles64() + US(5000000);
	struct esp_sdr_rx_span sp;
	struct dect_seg segs[2 * ESP_SDR_RX_SPAN_BANKS - 1];
	bool have_nt = false;
	uint64_t t_nt = 0;
	while (sdr_cycles64() < give_up) {
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, ESP_SDR_RX_SPAN_MAX, 0, 0, NULL, NULL, &sp) != 0) continue;
		for (unsigned i = 0; i < sp.segs; i++) segs[i].words = sp.seg[i].words, segs[i].count = sp.seg[i].count;
		struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ, .corr_min = 0.7f, .polarity = 1};
		const int n = dect_rx_process(&cfg, segs, (int)sp.segs, rxwork, pk, 4);
		for (int i = 0; i < n; i++) {
			const struct dect_pkt *p = &pk[i];
			if (!p->fp || !p->a_crc_ok) continue;
			struct dect_ahdr h;
			dect_ahdr_parse(p->a, &h);
			const uint64_t tail = dect_atail(p->a);
			const uint64_t t = sp.t0 + (uint64_t)p->pos * CYC_PER_SAMPLE;
			if (h.ta == DECT_TA_NT && !have_nt && (!g_c->rfpi || tail == g_c->rfpi)) {
				T.rfpi = tail;
				t_nt = t;
				have_nt = true;
				P("pt: base RFPI %010llx\n", (unsigned long long)T.rfpi);
				/* from here, a short window at the same place of every frame until its Qt comes (frame 8) */
				const double fr = FRAME_CYC * (1.0 + esp_sdr_get_freq_corr_ppb() * 1e-9);
				const uint64_t until = sdr_cycles64() + US(3000000);
				for (int64_t k = 1; sdr_cycles64() < until; k++) {
					const uint64_t at = t_nt + (uint64_t)llround(k * fr) - US(PRE_US);
					if ((int64_t)(at - sdr_cycles64()) < (int64_t)US(300)) continue;
					wait_until(at, 200);
					struct esp_sdr_rx_burst b;
					uint64_t t0;
					if (esp_sdr_rx_capture_at(ESP_SDR_RATE_16MSPS, WIN_A, &b, at, 1000, &t0) != 0) continue;
					struct dect_seg sg = {b.words, (uint32_t)b.count};
					struct dect_rx_cfg c2 = {.fs = FS, .if_hz = -1e3 * RTX_LO_OFS_KHZ, .corr_min = 0.7f, .polarity = 1,
								 .search_lo = 0, .search_hi = 2 * PRE_US * 16};
					const int m = dect_rx_process(&c2, &sg, 1, rxwork, pk, 4);
					const struct dect_pkt *q = m > 0 ? fp_pkt(m) : NULL;
					if (!q) continue;
					struct dect_ahdr qh;
					struct dect_qt_ssi ss;
					dect_ahdr_parse(q->a, &qh);
					const uint64_t tq = t0 + (uint64_t)q->pos * CYC_PER_SAMPLE;
					if (qh.ta == DECT_TA_QT && dect_qt_ssi_parse(dect_atail(q->a), &ss)) {
						T.fp_slot = ss.sn;
						T.period = fr;
						T.fnum = 8;
						T.fref = tq - (uint64_t)ss.sn * SLOT_CYC;
						P("pt: locked: beacon in slot %u, carrier %u\n", ss.sn, ss.cn);
						return true;
					}
					/* follow its timing: the next window from this packet */
					t_nt = tq;
					k = 0;
				}
				have_nt = false;
			}
			struct dect_qt_ssi s;
			/* a Qt of the same base: a whole number of frames after its Nt (within 50 us) */
			const double ph = fmod((double)(int64_t)(t - t_nt), FRAME_CYC);
			const bool same = have_nt && (ph < US(50) || ph > FRAME_CYC - US(50));
			if (h.ta == DECT_TA_QT && same && dect_qt_ssi_parse(tail, &s)) {
				/* static system info: its slot sn; Qt goes out in frame 8 */
				T.fp_slot = s.sn;
				T.period = FRAME_CYC * (1.0 + esp_sdr_get_freq_corr_ppb() * 1e-9);
				T.fnum = 8;
				T.fref = t - (uint64_t)s.sn * SLOT_CYC;
				P("pt: locked: beacon in slot %u, carrier %u\n", s.sn, s.cn);
				return true;
			}
		}
		vTaskDelay(1);
	}
	return false;
}

static void free_bufs(void)
{
	free(w_a);
	free(g_dlcp);
	free(nwl);
	w_a = NULL;
	g_dlcp = NULL;
	nwl = NULL;
}

int pt_run(struct pt_cfg *c, void *scratch, size_t scratch_len)
{
	if (scratch_len < dect_rx_work_bytes(ESP_SDR_RX_SPAN_MAX)) return -ENOMEM;
	rxwork = scratch;
	w_b = rtx_bank1();
	w_a = malloc(RTX_MAX * sizeof(uint32_t));
	g_dlcp = calloc(1, sizeof(*g_dlcp));
	nwl = malloc(NLOG_MAX * sizeof(*nwl));
	if (!w_a || !g_dlcp || !nwl) {
		free_bufs();
		return -ENOMEM;
	}
	g_c = c;
	nnwl = 0;
	memset(&T, 0, sizeof T);
	memset(&N, 0, sizeof N);
	memset(&B, 0, sizeof B);
	c->reg_ok = false;
	rtx_init(NULL);
	rtx_set_carrier(c->carrier_khz);
	rtx_set_pp(true);
	esp_sdr_tx_set_gain(c->tx_gain);

	P("pt: carrier %d, %d s, tx gain %d, %s, IPUI %02x%02x%02x%02x%02x, %s%s%s\n", c->carrier, c->seconds, c->tx_gain,
	  c->have_uak ? "have a UAK" : "no UAK", c->ipui[0], c->ipui[1], c->ipui[2], c->ipui[3], c->ipui[4],
	  c->reg ? "register, " : "", c->call[0] ? "call " : "locate", c->call);
	if (!acquire()) {
		P("pt: no base found\n");
		rtx_set_pp(false);
		free_bufs();
		return -ENOENT;
	}
	c->rfpi = T.rfpi;
	P("pt: using base %010llx\n", (unsigned long long)T.rfpi);
	g_fmid = (unsigned)(T.rfpi & 0xfff);
	B.pmid = 0xe0000u | (esp_random() & 0xffff); /* arbitrary PMID: no TPUI of ours yet */
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(150);
	{
		uint8_t a[8];
		const struct dect_ahdr h = {DECT_TA_PT /* Mt, first transmission */, 0, DECT_BA_NONE, 0};
		a[0] = dect_ahdr_build(&h);
		dect_atail_set(a, mt_tail(MT_ACCESS_REQUEST, g_fmid, B.pmid));
		dect_afield_seal(a);
		n_a = rtx_make(a, w_a);
	}

	uint32_t f = T.fnum + 1;
	const uint32_t frames = (uint32_t)c->seconds * 100u;
	int idle_lost = 0, attempts = 0;
	uint32_t idle_since = f, next_report = f + 100;
	for (uint32_t i = 0; i < frames; i++, f++) {
		g_f = f;
		/* keep the loop ahead of the air: skip frames we are already too late for */
		while ((int64_t)(frame_start(f + 1) - sdr_cycles64()) < 0) f++;
		if (!B.up) {
			/* idle: the beacon; an access request when there is something to do */
			uint64_t t0;
			const int np = rx_slot(f, T.fp_slot, false, &t0);
			const struct dect_pkt *p = np > 0 ? fp_pkt(np) : NULL;
			if (p) {
				track(t0 + (uint64_t)p->pos * CYC_PER_SAMPLE, T.fp_slot, f);
				idle_lost = 0;
			} else if (++idle_lost > LOST_MAX) {
				/* the base's beacon moves while it serves another handset on a bearer: find it again */
				P("pt: lost the base, looking again\n");
				plog("mac: lost the base");
				if (!acquire()) break;
				f = T.fnum;
				idle_lost = 0;
				idle_since = f;
				continue;
			}
			const bool want = N.st != PT_DONE && T.hits > 20 && f - idle_since > 50 && !(f & 1) && attempts < 20;
			if (want && fire(w_a, n_a, frame_start(f) + (uint64_t)PP_SLOT * SLOT_CYC)) {
				B.up = true;
				B.confirmed = false;
				B.ar_frame = f;
				B.miss = 0;
				B.q2_next = false;
				attempts++;
				dlc_init_pt(&g_dlc, 0, dlc_ev, NULL);
				plog("mac: access request %d, pmid %05lx", attempts, (unsigned long)B.pmid);
			}
		} else {
			/* bearer: the base's packet in FP slot PP_SLOT - 12, then ours */
			uint64_t t0;
			/* the whole slot in a call (with voice), decoded at a quarter of the rate: at the half rate (~3.5 ms) it
			 * left no time to make and send ours 12 slots later */
			const bool voice = N.audio && g_c->voice_down;
			const int np = rx_slot(f, PP_SLOT - 12, voice, &t0);
			const struct dect_pkt *p = np > 0 ? fp_pkt(np) : NULL;
			bool good = false;
			if (p) {
				struct dect_ahdr h;
				dect_ahdr_parse(p->a, &h);
				const uint64_t tail = dect_atail(p->a);
				track(t0 + (uint64_t)p->pos * CYC_PER_SAMPLE, PP_SLOT - 12, f);
				const bool mt = h.ta == DECT_TA_MT && tb(tail, 0, 4) == 0;
				if (!B.confirmed && mt && tb(tail, 4, 4) == MT_BEARER_CONFIRM && tb(tail, 20, 20) == B.pmid) {
					B.confirmed = true;
					plog("mac: bearer confirm");
					pt_next();
				}
				if (B.confirmed) {
					good = true;
					if (B.seg_sent) dlc_tx_result(&g_dlc, h.q2);
					if (h.ta <= 1) dlc_rx_segment(&g_dlc, h.ta, p->a + 1);
					if (mt && tb(tail, 4, 4) == MT_RELEASE) {
						plog("mac: the base released the bearer");
						B.up = false;
					}
					if (voice && p->has_b && dect_xcrc_ok(p->b)) {
						uint8_t bb[41];
						memcpy(bb, p->b, sizeof bb);
						dect_scramble(bb, f);
						g_c->voice_down(bb);
						N.n_b_ok++;
					} else if (N.audio) {
						N.n_b_bad += voice;
						N.n_b_ok += !voice; /* no voice: frames of the call with the base's packet */
					}
				}
			} else if (B.seg_sent) {
				dlc_tx_result(&g_dlc, false);
			}
			B.q2_next = good;
			B.miss = good ? 0 : B.miss + 1;
			if (!B.confirmed && f - B.ar_frame > 3) {
				plog("mac: no bearer confirm");
				B.up = false;
			} else if (B.miss > MISS_MAX) {
				plog("mac: bearer lost");
				B.up = false;
			}
			/* the call's end, then the link's */
			if (N.st == PT_CALL && (int32_t)(f - N.call_until) > 0) pt_release();
			if (N.st == PT_DONE && !B.releasing && g_dlc.txq_n == 0 && !g_dlc.i_outstanding) B.releasing = 3;
			if (B.up) {
				const bool rel = B.releasing == 1;
				make_bearer(f);
				fire(w_b, n_b, frame_start(f) + (uint64_t)PP_SLOT * SLOT_CYC);
				if (rel) {
					plog("mac: released the bearer");
					B.up = false;
				}
			}
			if (!B.up) idle_since = f;
		}
		if (f >= next_report) {
			next_report = f + 500;
			P("pt: %lus %s, base %lu hits %.2f us mean err, period %+.2f ppm, nwk state %d rx %lu tx %lu\n",
			  (unsigned long)(i / 100), B.up ? "bearer" : "idle", (unsigned long)T.hits,
			  T.hits ? T.err_abs / T.hits / 240.0 : 0, (T.period / FRAME_CYC - 1) * 1e6, (int)N.st,
			  (unsigned long)N.n_rx, (unsigned long)N.n_tx);
			T.hits = 0;
			T.err_abs = 0;
		}
		if ((int)N.st > c->max_state) c->max_state = (int)N.st;
		if (c->ui && c->ui((int)N.st, B.up, N.st == PT_CALL ? (f - (N.call_until - (uint32_t)c->call_s * 100u)) / 100u : 0)) {
			if (N.st == PT_SETUP_SENT || N.st == PT_CALL) {
				if (B.up && B.confirmed) pt_release();
				else N.st = PT_DONE;
			} else if (N.st != PT_REL_SENT) {
				N.st = PT_DONE;
			}
		}
		if (N.st == PT_DONE && !B.up) break;
		vTaskDelay(1);
	}
	esp_sdr_fastlock_enable(0);
	rtx_set_pp(false);
	P("pt: done, nwk state %d, B-fields good %lu bad %lu; dlc segs in %lu out %lu frames in %lu bad %lu; log %d:\n",
	  (int)N.st, (unsigned long)N.n_b_ok, (unsigned long)N.n_b_bad, (unsigned long)g_dlc.n_seg_in,
	  (unsigned long)g_dlc.n_seg_out, (unsigned long)g_dlc.n_frames_in, (unsigned long)g_dlc.n_bad, nnwl);
	for (int i = 0; i < nnwl; i++) {
		P("  %s\n", nwl[i]);
		if ((i & 7) == 7) vTaskDelay(1);
	}
	free_bufs();
	return 0;
}
