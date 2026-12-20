/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Host test of the DECT PHY: synthetic captures through the receiver. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dect_phy.h"
#include "dect_dlc.h"
#include "dect_nwk.h"
#include "dect_auth.h"
#include "g726.h"

#define FS 16e6
#define N 46080u

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); \
	printf("\n"); fails++; } } while (0)

static double gauss(void)
{
	double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0);
	return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

static void make_nt(uint8_t a[8], uint64_t rfpi)
{
	struct dect_ahdr h = {DECT_TA_NT, 0, DECT_BA_NONE, 0};
	memset(a, 0, 8);
	a[0] = dect_ahdr_build(&h);
	dect_atail_set(a, rfpi);
	dect_afield_seal(a);
}

static void make_qt_ssi(uint8_t a[8], unsigned sn, unsigned cn, unsigned pscn)
{
	struct dect_qt_ssi q = {.sn = (uint8_t)sn, .cn = (uint8_t)cn, .pscn = (uint8_t)pscn, .rfcars = 0x3ff};
	dect_afield_make(a, DECT_TA_QT, DECT_BA_U_IN, dect_qt_ssi_build(&q));
}

struct scene {
	double snr_db, cfo_hz, dc, if_hz, amp;
	bool invert;
};

/* One capture with packets at the given sample positions. */
static void synth(const struct scene *sc, const uint8_t (*a)[8], const bool *withb, const uint32_t *pos, int np,
		  uint32_t *words)
{
	static float sig[2 * N];
	static float tmp[2 * 8000];
	memset(sig, 0, sizeof(sig));
	for (int p = 0; p < np; p++) {
		uint8_t bits[DECT_P32_BITS / 8 + 1], b[41];
		for (int i = 0; i < 41; i++) b[i] = (uint8_t)rand();
		const unsigned nb = dect_packet_build(bits, true, a[p], withb[p] ? b : NULL);
		const size_t ns = dect_gfsk_mod(bits, nb, FS, DECT_DEVIATION_HZ, sc->if_hz + sc->cfo_hz, tmp, 8000);
		for (size_t i = 0; i < ns && pos[p] + i < N; i++) {
			sig[2 * (pos[p] + i)] = tmp[2 * i];
			sig[2 * (pos[p] + i) + 1] = sc->invert ? -tmp[2 * i + 1] : tmp[2 * i + 1];
		}
	}
	const double sigma = sc->amp / sqrt(2.0) * pow(10.0, -sc->snr_db / 20.0);
	for (uint32_t i = 0; i < N; i++) {
		int I = (int)lround(sc->amp * sig[2 * i] + sc->dc + sigma * gauss());
		int Q = (int)lround(sc->amp * sig[2 * i + 1] - sc->dc * 0.5 + sigma * gauss());
		if (I > 511) I = 511;
		if (I < -512) I = -512;
		if (Q > 511) Q = 511;
		if (Q < -512) Q = -512;
		words[i] = dect_rx_word(I, Q);
	}
}

static int n_msgs;
static void dlc_cb(void *ctx, const struct dlc_event *e)
{
	(void)ctx;
	if (e->type == DLC_EV_MSG) n_msgs++;
}

static void test_dlc(void)
{
	/* the real handset's first CS segment: empty class A I-frame, NLF set, checksum with LSIG 0 */
	const uint8_t s1[5] = {0x91, 0x00, 0x01, 0xb7, 0xb5};
	CHECK(dlc_checksum_ok(s1, 5, 0), "checksum of the handset's frame");
	uint8_t t[5] = {0x91, 0x00, 0x01, 0, 0};
	dlc_checksum_set(t, 5, 0);
	CHECK(!memcmp(t, s1, 5), "checksum generation %02x %02x", t[3], t[4]);
	struct dlc d;
	dlc_init(&d, 0, dlc_cb, NULL);
	unsigned num;
	uint8_t seg[5];
	CHECK(!dlc_tx_segment(&d, &num, seg), "nothing to send at start");
	dlc_rx_segment(&d, 1, s1);
	CHECK(d.established && d.n_frames_in == 1, "link up");
	CHECK(dlc_tx_segment(&d, &num, seg), "an RR to send");
	const uint8_t rr[5] = {0x91, 0x21, 0x01, 0x54, 0xf7};
	CHECK(num == 1 && !memcmp(seg, rr, 5), "RR with NLF, N(R)=1: %02x %02x %02x %02x %02x #%u", seg[0], seg[1], seg[2],
	      seg[3], seg[4], num);
	dlc_rx_segment(&d, 1, s1); /* retransmission (Q2 lost) */
	CHECK(d.n_seg_dup == 1 && d.n_frames_in == 1, "duplicate ignored");
	dlc_tx_result(&d, false);
	CHECK(dlc_tx_segment(&d, &num, seg) && num == 1, "resent when not acked");
	dlc_tx_result(&d, true);
	CHECK(!dlc_tx_segment(&d, &num, seg), "acked: queue empty");
	/* a two-segment I-frame N(S)=1 with 6 octets of info: 05 40 01 02 03 04 */
	uint8_t fr[15];
	const unsigned flen = dlc_flen(6);
	CHECK(flen == 15, "flen");
	memset(fr, 0xf0, sizeof fr);
	fr[0] = 0x11;
	fr[1] = 0x02 | (1u << 5); /* N(S)=1, N(R)=1 */
	fr[2] = (6 << 2) | 1;
	memcpy(fr + 3, "\x05\x40\x01\x02\x03\x04", 6);
	dlc_checksum_set(fr, flen, 0);
	dlc_rx_segment(&d, 0, fr);
	dlc_rx_segment(&d, 1, fr + 5);
	dlc_rx_segment(&d, 0, fr + 10);
	CHECK(n_msgs == 1 && d.n_frames_in == 2, "message reassembled (%d)", n_msgs);
	CHECK(dlc_tx_segment(&d, &num, seg) && num == 0 && seg[0] == 0x11 && seg[1] == 0x01, "RR N(R)=0, no NLF: %02x %02x",
	      seg[0], seg[1]);
	printf("  dlc: ok\n");
}

static uint8_t sent[8][NWK_MSG_MAX];
static unsigned sent_len[8], n_sent;
static void nwk_send_cap(void *ctx, const uint8_t *m, unsigned len)
{
	(void)ctx;
	if (n_sent < 8) {
		memcpy(sent[n_sent], m, len);
		sent_len[n_sent++] = len;
	}
}
static int rand_calls;
static void nwk_rand_k(void *ctx, uint8_t *b, unsigned n)
{
	(void)ctx;
	/* annex K: RAND_F first, then RS = 0 */
	static const uint8_t rf[8] = {0xd0, 0x1f, 0xf9, 0xe2, 0x11, 0x68, 0x04, 0x21};
	if (rand_calls++ == 0) memcpy(b, rf, n);
	else memset(b, 0, n);
}
static void nwk_log_print(void *ctx, const char *l)
{
	(void)ctx;
	printf("    %s\n", l);
}

static void test_nwk(void)
{
	/* EN 300 175-7 annex K.1, table K.a, with AC 9124 */
	struct nwk_ft n;
	struct nwk_ft_cfg cfg = {.rfpi = 0x0123456780ull, .key_allocation = true, .open = true, .send = nwk_send_cap,
				 .rand = nwk_rand_k, .log = nwk_log_print};
	strcpy(cfg.pin, "9124");
	nwk_ft_init(&n, &cfg);
	const uint8_t arr[] = {0x05, 0x44, 0x05, 0x07, 0x80, 0xa8, 0x00, 0x04, 0xff, 0xff, 0xff, 0x0a, 0x03, 0x01, 0x48, 0x00};
	nwk_ft_rx(&n, arr, sizeof arr);
	const uint8_t ka[] = {0x05, 0x42, 0x0b, 0x02, 0x01, 0x88, 0x0c, 0x08, 0xd0, 0x1f, 0xf9, 0xe2, 0x11, 0x68, 0x04,
			      0x21, 0x0e, 0x08, 0, 0, 0, 0, 0, 0, 0, 0};
	CHECK(n_sent == 1 && sent_len[0] == sizeof ka && !memcmp(sent[0], ka, sizeof ka), "KEY-ALLOCATE as in annex K");
	const uint8_t aq[] = {0x85, 0x40, 0x0a, 0x03, 0x01, 0x48, 0x00, 0x0c, 0x08, 0xa0, 0x3f, 0xf2, 0xc5, 0x23,
			      0xd0, 0x08, 0x42, 0x0d, 0x04, 0xf2, 0x8c, 0xf9, 0x11};
	nwk_ft_rx(&n, aq, sizeof aq);
	CHECK(n.res1_ok, "RES1 from the annex accepted");
	const uint8_t ar[] = {0x05, 0x41, 0x0d, 0x04, 0xee, 0xba, 0x4d, 0xb9};
	CHECK(n_sent >= 2 && sent_len[1] == sizeof ar && !memcmp(sent[1], ar, sizeof ar), "AUTHENTICATION-REPLY RES2");
	CHECK(n_sent == 3 && sent[2][0] == 0x85 && sent[2][1] == 0x45, "ACCESS-RIGHTS-ACCEPT follows");
	unsigned l;
	const uint8_t *pi = nwk_ie(sent[2], sent_len[2], IE_PORTABLE_IDENTITY, &l);
	CHECK(pi && l == 7 && !memcmp(pi, arr + 4, 7), "accept echoes the IPUI");
	const uint8_t *fi = nwk_ie(sent[2], sent_len[2], IE_FIXED_IDENTITY, &l);
	const uint8_t park[] = {0xa0, 0xa5, 0x01, 0x23, 0x45, 0x67, 0x80};
	CHECK(fi && l == 7 && !memcmp(fi, park, 7), "PARK A of our RFPI");
	/* the UAK lets the annex K.b DCK authentication work: RES3 */
	uint8_t k[16], ks[16], res3[4], dck[8];
	const uint8_t rs0[8] = {0}, rand3[8] = {0x9b, 0x11, 0x4f, 0x25, 0x54, 0x51, 0x88, 0x59};
	dect_auth_b1(n.uak, 16, k);
	dect_auth_a11(k, rs0, ks);
	dect_auth_a12(ks, rand3, dck, res3);
	CHECK(res3[0] == 0x96 && res3[1] == 0x1b && res3[2] == 0x3a && res3[3] == 0x9f, "stored UAK gives annex RES3");
	CHECK(dck[0] == 0x85 && dck[7] == 0x37, "DCK");
	/* location registration */
	const uint8_t lr[] = {0x05, 0x54, 0x05, 0x07, 0x80, 0xa8, 0x00, 0x04, 0xff, 0xff, 0xff};
	nwk_ft_rx(&n, lr, sizeof lr);
	const uint8_t la[] = {0x85, 0x55, 0x05, 0x00, 0x07, 0x01, 0x5f};
	CHECK(n_sent == 4 && sent_len[3] == sizeof la && !memcmp(sent[3], la, sizeof la), "LOCATE-ACCEPT");
	/* a wrong PIN at the PT: reject */
	n_sent = 0;
	rand_calls = 0;
	strcpy(cfg.pin, "0000");
	nwk_ft_init(&n, &cfg);
	nwk_ft_rx(&n, arr, sizeof arr);
	nwk_ft_rx(&n, aq, sizeof aq);
	CHECK(!n.res1_ok && n_sent == 3 && sent[1][1] == MM_AUTH_REJECT && sent[2][1] == MM_ACCESS_RIGHTS_REJECT,
	      "wrong AC rejected");
	printf("  nwk: ok\n");
}

static int call_state = -1;
static void nwk_call_cap(void *ctx, bool on)
{
	(void)ctx;
	call_state = on;
}

static void test_cc(void)
{
	struct nwk_ft n;
	struct nwk_ft_cfg cfg = {.rfpi = 0x0123456780ull, .open = true, .send = nwk_send_cap, .rand = nwk_rand_k,
				 .log = nwk_log_print, .call = nwk_call_cap};
	strcpy(cfg.pin, "0000");
	n_sent = 0;
	nwk_ft_init(&n, &cfg);
	/* the handset's CC-SETUP after registering (2026-12-19) */
	const uint8_t setup[] = {0x03, 0x05, 0x05, 0x07, 0x80, 0xa8, 0x03, 0x47, 0x32, 0xfa, 0xdd, 0x06, 0x07, 0xa0, 0xa5,
				 0x01, 0x23, 0x45, 0x67, 0x80, 0xe0, 0x80, 0x7b, 0x06, 0x81, 0x00, 0x02, 0x18, 0x01, 0x42};
	nwk_ft_rx(&n, setup, sizeof setup);
	CHECK(n_sent == 1 && sent_len[0] == 2 && sent[0][0] == 0x83 && sent[0][1] == CC_CONNECT && call_state == 1,
	      "CC-SETUP answered with CC-CONNECT, U-plane on");
	const uint8_t info[] = {0x03, 0x7b, 0x2c, 0x03, '1', '2', '3'};
	nwk_ft_rx(&n, info, sizeof info);
	CHECK(!strcmp(n.dialled, "123"), "keypad digits collected");
	const uint8_t rel[] = {0x03, 0x4d, 0xe2, 0x00};
	nwk_ft_rx(&n, rel, sizeof rel);
	CHECK(n_sent == 2 && sent[1][0] == 0x83 && sent[1][1] == CC_RELEASE_COM && call_state == 0,
	      "CC-RELEASE answered with CC-RELEASE-COM, U-plane off");
	/* second call, the FT hangs up */
	nwk_ft_rx(&n, setup, sizeof setup);
	CHECK(call_state == 1 && nwk_ft_release(&n) && call_state == 0 && n_sent == 4 && sent_len[3] == 4 &&
		      sent[3][0] == 0x83 && sent[3][1] == CC_RELEASE && sent[3][2] == 0xe2,
	      "FT release sends CC-RELEASE (reason normal), U-plane off");
	CHECK(!nwk_ft_release(&n), "no second release without a call");
	printf("  cc: ok\n");
}

static char last_event[80];
static void nwk_event_cap(void *ctx, const char *t)
{
	(void)ctx;
	snprintf(last_event, sizeof last_event, "%s", t);
}

/* FT-originated call: page response -> CC-SETUP (ring, CLIP) -> ALERTING -> CONNECT -> CONNECT-ACK -> FT release */
static void test_incoming(void)
{
	struct nwk_ft n;
	struct nwk_ft_cfg cfg = {.rfpi = 0x0123456780ull, .send = nwk_send_cap, .rand = nwk_rand_k, .log = nwk_log_print,
				 .call = nwk_call_cap, .event = nwk_event_cap};
	strcpy(cfg.pin, "0000");
	n_sent = 0;
	call_state = 0;
	nwk_ft_init(&n, &cfg);
	nwk_ft_incoming(&n, "0791234567", "Doorbell");
	const uint8_t pr[] = {0x00, 0x71, 0x05, 0x07, 0x80, 0xa8, 0x03, 0x47, 0x32, 0xfa, 0xdd};
	nwk_ft_rx(&n, pr, sizeof pr);
	static const uint8_t want[] = {0x03, 0x05, 0x05, 0x07, 0x80, 0xa8, 0x03, 0x47, 0x32, 0xfa, 0xdd, 0x06, 0x07, 0xa0, 0xa5,
				       0x01, 0x23, 0x45, 0x67, 0x80, 0xe0, 0x80, 0xe4, 0x40, 0x6c, 0x0c, 0x01, 0x80, '0', '7',
				       '9', '1', '2', '3', '4', '5', '6', '7', 0x6d, 0x09, 0x00, 'D', 'o', 'o', 'r', 'b', 'e', 'l', 'l'};
	CHECK(n_sent == 1 && sent_len[0] == sizeof want && !memcmp(sent[0], want, sizeof want),
	      "page response answered with CC-SETUP (IPUI, PARK, basic speech, alerting, number, name)");
	const uint8_t al[] = {0x83, 0x01};
	nwk_ft_rx(&n, al, sizeof al);
	CHECK(!strcmp(last_event, "ringing") && call_state == 0, "CC-ALERTING: ringing event, U-plane still off");
	const uint8_t co[] = {0x83, 0x07};
	nwk_ft_rx(&n, co, sizeof co);
	CHECK(n_sent == 2 && sent_len[1] == 2 && sent[1][0] == 0x03 && sent[1][1] == CC_CONNECT_ACK && call_state == 1,
	      "CC-CONNECT answered with CONNECT-ACK (TI flag 0: we are the originator), U-plane on");
	CHECK(nwk_ft_release(&n) && n_sent == 3 && sent[2][0] == 0x03 && sent[2][1] == CC_RELEASE && call_state == 0,
	      "FT release of our own call: CC-RELEASE with TI flag 0");
	/* a page response nobody waits for is rejected */
	nwk_ft_rx(&n, pr, sizeof pr);
	CHECK(n_sent == 4 && sent[3][0] == 0x80 && sent[3][1] == LCE_PAGE_REJECT, "unexpected page response: LCE-PAGE-REJECT");
	const uint8_t odd[] = {0x05, 0x7f, 0x01};
	nwk_ft_rx(&n, odd, sizeof odd);
	CHECK(!strcmp(last_event, "nwk-rx 057f01"), "unknown message reported to the application");
	/* a page for a link only: the page response opens the link, nothing is sent, the application hears of it */
	nwk_ft_page_link(&n);
	const unsigned before = n_sent;
	nwk_ft_rx(&n, pr, sizeof pr);
	CHECK(n_sent == before && !strcmp(last_event, "page response") && !n.in_pending,
	      "link-only page: page response accepted without CC-SETUP, event \"page response\"");
	nwk_ft_rx(&n, pr, sizeof pr);
	CHECK(n_sent == before + 1 && sent[before][1] == LCE_PAGE_REJECT, "a second page response is rejected again");
	printf("  incoming call: ok\n");
}

/* G.726 32 kbit/s against ffmpeg's encoder and decoder (the 440/660 Hz test tone, first 10 octets) */
static void test_g726(void)
{
	static const uint8_t ff_code[10] = {0xf7, 0x77, 0x77, 0x77, 0x7f, 0x8b, 0xaa, 0xbb, 0xdf, 0x24};
	static const int16_t ff_pcm[20] = {0,     88,    120,   172,   244,   376,   588,   1052,  2124, 440,
					   -2744, -5664, -7920, -9360, -9180, -9552, -6764, -3624, -476, 2888};
	struct g726 d;
	int16_t pcm[20];
	g726_init(&d);
	g726_decode_frame(&d, ff_code, 20, pcm);
	CHECK(!memcmp(pcm, ff_pcm, sizeof pcm), "G.726 decoder matches ffmpeg");
	/* round trip of a 1 kHz tone: SNR */
	struct g726 e;
	g726_init(&e);
	g726_init(&d);
	double sig = 0, err = 0;
	for (int f = 0; f < 50; f++) {
		int16_t in[80], out[80];
		uint8_t c[40];
		for (int i = 0; i < 80; i++) in[i] = (int16_t)(8000 * sin(2 * M_PI * 1000 * (f * 80 + i) / 8000.0 + 0.3));
		g726_encode_frame(&e, in, 80, c);
		g726_decode_frame(&d, c, 80, out);
		if (f >= 5)
			for (int i = 0; i < 80; i++) sig += (double)in[i] * in[i], err += (double)(in[i] - out[i]) * (in[i] - out[i]);
	}
	const double snr = 10 * log10(sig / err);
	CHECK(snr > 25, "G.726 round trip SNR > 25 dB");
	printf("  g726: ok (round trip %.1f dB)\n", snr);
}

static void test_dlc_iframes(void)
{
	struct dlc d;
	dlc_init(&d, 0, NULL, NULL);
	const uint8_t s1[5] = {0x91, 0x00, 0x01, 0xb7, 0xb5};
	dlc_rx_segment(&d, 1, s1); /* link up, RR queued */
	uint8_t msg[30];
	for (int i = 0; i < 30; i++) msg[i] = (uint8_t)i;
	CHECK(dlc_send_msg(&d, msg, 30), "queue a message");
	/* drain: RR (1 segment) + I-frame (LI 30 -> FLEN 35 = 7 segments), every segment acked */
	uint8_t fr[80];
	unsigned n = 0, num, expect = 1;
	uint8_t seg[5];
	while (dlc_tx_segment(&d, &num, seg) && n < 80) {
		CHECK(num == expect, "segment numbers alternate");
		expect ^= 1u;
		memcpy(fr + n, seg, 5);
		n += 5;
		dlc_tx_result(&d, true);
	}
	CHECK(n == 40, "RR + one I-frame = 8 segments (%u octets)", n);
	CHECK(fr[5] == 0x13 && fr[6] == 0x20 && fr[7] == (30 << 2 | 1), "I-frame: FT command, N(R)=1 N(S)=0: %02x %02x %02x",
	      fr[5], fr[6], fr[7]);
	CHECK(dlc_checksum_ok(fr + 5, 35, 0) && !memcmp(fr + 8, msg, 30), "I-frame checksum and contents");
	CHECK(d.i_outstanding, "waits for the PT's acknowledgement");
	/* PT acknowledges with RR N(R)=1 (PT response: C/R 1) */
	uint8_t rr[5] = {0x13, 0x21, 0x01, 0, 0};
	dlc_checksum_set(rr, 5, 0);
	dlc_rx_segment(&d, 0, rr);
	CHECK(!d.i_outstanding && d.vs == 1 && d.outq_n == 0, "acknowledged");
	/* retransmission after <DL.04> */
	dlc_send_msg(&d, msg, 3);
	while (dlc_tx_segment(&d, &num, seg)) dlc_tx_result(&d, true);
	dlc_tick(&d, 1000);
	CHECK(d.n_i_retx == 1 && dlc_tx_segment(&d, &num, seg), "retransmitted after the timer");
	printf("  dlc i-frames: ok\n");
}

static struct dlc sim_d;
static struct nwk_ft sim_n;
static void sim_dlc_cb(void *ctx, const struct dlc_event *e)
{
	(void)ctx;
	if (e->type == DLC_EV_MSG) nwk_ft_rx(&sim_n, e->data, e->len);
}
static void sim_send(void *ctx, const uint8_t *m, unsigned len)
{
	(void)ctx;
	dlc_send_msg(&sim_d, m, len);
}
static unsigned sim_rx_frame(const uint8_t *fr, unsigned flen)
{
	/* the PT's frame as CS segments, numbers continuing from the last */
	static unsigned num = 1;
	for (unsigned o = 0; o < flen; o += 5) {
		dlc_rx_segment(&sim_d, num, fr + o);
		num ^= 1u;
	}
	return flen;
}
static unsigned sim_drain(uint8_t *out, unsigned cap)
{
	unsigned n = 0, num;
	uint8_t seg[5];
	while (n + 5 <= cap && dlc_tx_segment(&sim_d, &num, seg)) {
		memcpy(out + n, seg, 5);
		n += 5;
		dlc_tx_result(&sim_d, true);
	}
	return n;
}

static void test_stack(void)
{
	/* the handset's own exchange (2026-12-19 19:01): empty NLF I-frame, then ACCESS-RIGHTS-REQUEST in N(S)=1 */
	struct nwk_ft_cfg cfg = {.rfpi = 0x0123456780ull, .key_allocation = true, .open = true, .send = sim_send,
				 .rand = nwk_rand_k, .log = NULL};
	strcpy(cfg.pin, "0000");
	rand_calls = 0;
	dlc_init(&sim_d, 0, sim_dlc_cb, NULL);
	nwk_ft_init(&sim_n, &cfg);
	const uint8_t f0[5] = {0x91, 0x00, 0x01, 0xb7, 0xb5};
	sim_rx_frame(f0, 5);
	uint8_t out[200];
	unsigned n = sim_drain(out, sizeof out);
	CHECK(n == 5 && out[0] == 0x91 && out[1] == 0x21, "RR to the opening frame");
	const uint8_t arr[48] = {0x05, 0x44, 0x05, 0x07, 0x80, 0xa8, 0x03, 0x47, 0x32, 0xfa, 0xdd, 0x0a, 0x03, 0x01, 0x48, 0x00,
				 0x63, 0x09, 0x25, 0x15, 0x08, 0x00, 0x0c, 0x01, 0x8e, 0x82, 0x82, 0x7b, 0x13, 0x81, 0x00, 0x02,
				 0x06, 0x01, 0x90, 0x29, 0x0b, 0x6f, 0x7c, 0xf8, 0x7d, 0x00, 0xfe, 0x9c, 0x00, 0x02, 0x02, 0x18};
	uint8_t fr[55];
	memset(fr, 0xf0, sizeof fr);
	fr[0] = 0x11;
	fr[1] = 0x02; /* N(R)=0, N(S)=1 */
	fr[2] = 48 << 2 | 1;
	memcpy(fr + 3, arr, 48);
	dlc_checksum_set(fr, 55, 0);
	sim_rx_frame(fr, 55);
	CHECK(sim_n.state == NWK_WAIT_AUTH_REQ, "NWK saw the request and sent KEY-ALLOCATE");
	n = sim_drain(out, sizeof out);
	/* RR N(R)=0 (5 octets), then the I-frame: 3 + 26 + 2 = 31 -> 35 */
	CHECK(n == 40, "RR + KEY-ALLOCATE I-frame (%u octets)", n);
	CHECK(out[0] == 0x11 && out[1] == 0x01, "RR N(R)=0: %02x %02x", out[0], out[1]);
	CHECK(out[5] == 0x13 && out[6] == 0x00 && out[7] == (26 << 2 | 1) && dlc_checksum_ok(out + 5, 35, 0) &&
		      out[8] == 0x05 && out[9] == 0x42,
	      "KEY-ALLOCATE in I-frame N(R)=0 N(S)=0: %02x %02x %02x", out[5], out[6], out[7]);
	/* the PT acknowledges it inside its AUTHENTICATION-REQUEST, I-frame N(R)=1 N(S)=0 */
	uint8_t ks[16], xres[4], k[16], ac[4];
	dect_pin_to_ac("0000", ac);
	dect_auth_b1(ac, 4, k);
	dect_auth_a11(k, sim_n.rs, ks);
	dect_auth_a12(ks, sim_n.rand_f, NULL, xres);
	uint8_t aq[23] = {0x85, 0x40, 0x0a, 0x03, 0x01, 0x48, 0x00, 0x0c, 0x08, 1, 2, 3, 4, 5, 6, 7, 8, 0x0d, 0x04};
	memcpy(aq + 19, xres, 4);
	uint8_t fr2[30];
	memset(fr2, 0xf0, sizeof fr2);
	fr2[0] = 0x11;
	fr2[1] = 0x20;
	fr2[2] = 23 << 2 | 1;
	memcpy(fr2 + 3, aq, 23);
	dlc_checksum_set(fr2, 30, 0);
	sim_rx_frame(fr2, 30);
	CHECK(sim_n.res1_ok && sim_n.state == NWK_REGISTERED, "PT authenticated, accepted");
	n = sim_drain(out, sizeof out);
	/* RR, then AUTHENTICATION-REPLY (window 1: the ACCEPT waits for its acknowledgement) */
	CHECK(n == 5 + 15 && out[6] == 0x22 && out[8] == 0x05 && out[9] == 0x41, "AUTHENTICATION-REPLY N(R)=1 N(S)=1 (%u, %02x)",
	      n, out[6]);
	uint8_t rr[5] = {0x13, 0x01, 0x01, 0, 0}; /* PT RR N(R)=0 */
	dlc_checksum_set(rr, 5, 0);
	sim_rx_frame(rr, 5);
	n = sim_drain(out, sizeof out);
	CHECK(n >= 30 && out[0] == 0x13 && out[1] == 0x20 && out[3] == 0x85 && out[4] == 0x45,
	      "ACCESS-RIGHTS-ACCEPT N(R)=1 N(S)=0 (%u octets)", n);
	printf("  stack (dlc + nwk, real request): ok\n");
}

static void test_crc(void)
{
	uint8_t a[8];
	make_nt(a, 0x0123456789ull);
	CHECK(dect_afield_crc_ok(a), "seal/check");
	a[3] ^= 0x10;
	CHECK(!dect_afield_crc_ok(a), "single bit error detected");
	char buf[128];
	make_qt_ssi(a, 5, 3, 7);
	dect_afield_describe(a, buf, sizeof(buf));
	printf("  describe: %s\n", buf);
	struct dect_qt_ssi s;
	CHECK(dect_qt_ssi_parse(dect_atail(a), &s) && s.sn == 5 && s.cn == 3 && s.pscn == 7, "ssi parse");
	CHECK(dect_carrier_khz(DECT_BAND_EU, 0) == 1897344 && dect_carrier_khz(DECT_BAND_EU, 9) == 1881792, "eu");
	CHECK(dect_carrier_khz(DECT_BAND_US, 4) == 1921536, "us");
}

static int g_decim;     /* receiver decimation under test (0 = default 2) */
static uint32_t g_seam;  /* first segment length (odd values test the seam handling) */

static int run_scene(const char *name, const struct scene *sc, int trials, bool verbose)
{
	static uint32_t words[N];
	static uint8_t work[200000];
	struct dect_pkt pk[16];
	int good = 0, total = 0;

	if (dect_rx_work_bytes(N) > sizeof(work)) {
		printf("work too small\n");
		exit(1);
	}
	for (int t = 0; t < trials; t++) {
		uint8_t a[3][8];
		bool wb[3] = {false, true, false};
		uint32_t pos[3] = {(uint32_t)(1000 + rand() % 3000), 0, 0};
		pos[1] = pos[0] + 7000 + (uint32_t)(rand() % 2000);
		pos[2] = pos[1] + 9000 + (uint32_t)(rand() % 2000);
		const uint64_t rfpi = ((uint64_t)rand() << 20 ^ (uint64_t)rand()) & 0xffffffffffull;
		make_nt(a[0], rfpi);
		make_qt_ssi(a[1], (unsigned)t % 12, 2, 4);
		make_nt(a[2], rfpi ^ 0x55);
		synth(sc, a, wb, pos, 3, words);
		/* three segments like a span capture */
		const uint32_t s1 = g_seam ? g_seam : 15360;
		struct dect_seg seg[3] = {{words, s1}, {words + s1, 30720 - s1}, {words + 30720, N - 30720}};
		/* an I/Q swap mirrors the whole spectrum, the IF included */
		struct dect_rx_cfg cfg = {.fs = FS, .if_hz = sc->invert ? -sc->if_hz : sc->if_hz, .corr_min = 0.7f, .polarity = 0,
					  .decim = g_decim};
		const int n = dect_rx_process(&cfg, seg, 3, work, pk, 16);
		for (int p = 0; p < 3; p++) {
			total++;
			for (int i = 0; i < n; i++) {
				if (pk[i].a_crc_ok && !memcmp(pk[i].a, a[p], 8) && labs((long)pk[i].pos - (long)pos[p]) < 16 &&
				    pk[i].fp) {
					good++;
					if (verbose && t == 0) {
						char buf[128];
						dect_afield_describe(pk[i].a, buf, sizeof(buf));
						printf("    pos %u (true %u) cfo %.0f Hz (true %.0f) corr %.2f pwr %.1f dB inv %d b %d: %s\n",
						       pk[i].pos, pos[p], pk[i].cfo_hz, sc->cfo_hz, pk[i].corr, pk[i].power_db,
						       pk[i].inverted, pk[i].has_b, buf);
					}
					break;
				}
			}
		}
	}
	printf("  %-28s %3d/%3d packets decoded%s\n", name, good, total, g_decim == 4 ? "  [decim 4]" : "");
	return good * 100 / total;
}

/* The MCU modulator: close to the reference one, and decodable. */
static void test_fast_mod(void)
{
	static float ref[2 * 4000];
	static int16_t fast[2 * 4000];
	static uint32_t words[N];
	static uint8_t work[200000];
	uint8_t a[8], bits[DECT_P32_BITS / 8 + 1];
	struct dect_pkt pk[4];

	dect_afield_make(a, DECT_TA_NT, DECT_BA_NONE, 0x0123456780ull);
	const unsigned nb = dect_packet_build(bits, true, a, NULL);
	const size_t n1 = dect_gfsk_mod(bits, nb, 40e6, DECT_DEVIATION_HZ, -2e6, ref, 4000);
	const size_t n2 = dect_gfsk_mod_i16(bits, nb, 40e6f, (float)DECT_DEVIATION_HZ, -2e6f, 400.0f, 0, fast, 4000);
	double err = 0;
	for (size_t i = 0; i < n1 && i < n2; i++) {
		const double di = ref[2 * i] * 400 - fast[2 * i], dq = ref[2 * i + 1] * 400 - fast[2 * i + 1];
		const double e = sqrt(di * di + dq * dq);
		if (e > err) err = e;
	}
	{
		static uint32_t pw[4000];
		const size_t np2 = dect_gfsk_mod_packed(bits, nb, 40e6f, (float)DECT_DEVIATION_HZ, -2e6f, 400.0f, 0, pw, 4000);
		/* compare instantaneous frequency (phase steps), which is what matters for FSK */
		double e2 = 0;
		for (size_t i = 120; i + 120 < n1 && i < np2; i++) {
			/* over 8 samples (~1/4 bit): single-sample steps are dominated by the 10-bit rounding */
			const double ri = ref[2 * i], rq = ref[2 * i + 1], ri0 = ref[2 * (i - 8)], rq0 = ref[2 * (i - 8) + 1];
			const double pi_ = (int)((int32_t)(pw[i] << 22) >> 22), pq = (int)((int32_t)(pw[i] << 12) >> 22);
			const double pi0 = (int)((int32_t)(pw[i - 8] << 22) >> 22), pq0 = (int)((int32_t)(pw[i - 8] << 12) >> 22);
			const double fr = atan2(rq * ri0 - ri * rq0, ri * ri0 + rq * rq0);
			const double fp_ = atan2(pq * pi0 - pi_ * pq0, pi_ * pi0 + pq * pq0);
			const double e = fabs(fr - fp_) * 40e6 / (2 * M_PI) / 8;
			if (e > e2) e2 = e;
		}
		printf("  packed modulator: max instantaneous frequency error %.1f kHz\n", e2 / 1e3);
		CHECK(e2 < 10e3, "packed mod drift");
		/* and through the receiver at 16 MS/s */
		static uint32_t pk16[2000];
		const size_t n16 = dect_gfsk_mod_packed(bits, nb, 16e6f, (float)DECT_DEVIATION_HZ, -2e6f, 200.0f, 16, pk16, 2000);
		static uint32_t rxw[N];
		static uint8_t work2[200000];
		for (size_t i = 0; i < N; i++) {
			int I = 0, Q = 0;
			if (i >= 3000 && i < 3000 + n16) {
				I = (int)((int32_t)(pk16[i - 3000] << 22) >> 22);
				Q = (int)((int32_t)(pk16[i - 3000] << 12) >> 22);
			}
			rxw[i] = dect_rx_word(I + (int)lround(3 * gauss()), Q + (int)lround(3 * gauss()));
		}
		struct dect_seg sg = {rxw, N};
		struct dect_rx_cfg cf = {.fs = FS, .if_hz = -2e6, .corr_min = 0.7f, .polarity = 1};
		struct dect_pkt q[4];
		const int nq = dect_rx_process(&cf, &sg, 1, work2, q, 4);
		CHECK(nq == 1 && q[0].a_crc_ok && !memcmp(q[0].a, a, 8), "packed mod decode (%d)", nq);

	}
	printf("  fast modulator: %zu samples at 40 MS/s (%.1f us), max error %.1f of 400\n", n2, n2 / 40.0, err);
	CHECK(err < 40, "fast mod drift");
	/* at 16 MS/s with a ramp, through the receiver */
	memset(words, 0, sizeof(words));
	const size_t n3 = dect_gfsk_mod_i16(bits, nb, 16e6f, (float)DECT_DEVIATION_HZ, -2e6f, 200.0f, 16, fast, 4000);
	for (size_t i = 0; i < N; i++) {
		const int I = i >= 5000 && i < 5000 + n3 ? fast[2 * (i - 5000)] : 0, Q = i >= 5000 && i < 5000 + n3 ? fast[2 * (i - 5000) + 1] : 0;
		words[i] = dect_rx_word(I + (int)lround(3 * gauss()), Q + (int)lround(3 * gauss()));
	}
	struct dect_seg seg = {words, N};
	struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -2e6, .corr_min = 0.7f, .polarity = 1};
	const int np = dect_rx_process(&cfg, &seg, 1, work, pk, 4);
	CHECK(np == 1 && pk[0].a_crc_ok && !memcmp(pk[0].a, a, 8), "fast mod decode (%d)", np);
}

int main(void)
{
	CHECK(dect_scramble_selftest(), "scrambler does not reproduce annex E");
	{
		uint8_t bf[41];
		for (unsigned f = 0; f < 8; f++) {
			dect_bfield_make(bf, NULL, f);
			CHECK(dect_xcrc_ok(bf), "x-crc roundtrip f%u", f);
			bf[7] ^= 0x10; /* b60: a test bit */
			CHECK(!dect_xcrc_ok(bf), "x-crc misses error f%u", f);
		}
	}

	srand(1);
	printf("crc/afield\n");
	test_crc();
	test_dlc();
	test_dlc_iframes();
	test_nwk();
	test_stack();
	test_cc();
	test_g726();
	test_incoming();
	printf("modulator\n");
	test_fast_mod();
	for (int pass = 0; pass < 3; pass++) {
	g_decim = pass == 0 ? 0 : 4;
	g_seam = pass == 2 ? 15357 : 0;
	if (pass == 2) {
		/* seams at odd sample counts, as fp_mac's sub-segments of a span can be */
		struct scene c = {.snr_db = 30, .cfo_hz = 20e3, .dc = 30, .if_hz = -2e6, .amp = 200};
		CHECK(run_scene("odd seams (decim 4)", &c, 20, false) == 100, "seams d4");
		g_decim = 0;
		CHECK(run_scene("odd seams (decim 2)", &c, 20, false) == 100, "seams d2");
		break;
	}
	printf("receiver\n");
	struct scene clean = {.snr_db = 30, .cfo_hz = 0, .dc = 0, .if_hz = -2e6, .amp = 200};
	CHECK(run_scene("clean", &clean, 20, true) == 100, "clean");
	struct scene cfo = clean;
	cfo.cfo_hz = 40e3;
	cfo.dc = 60;
	CHECK(run_scene("cfo 40 kHz + DC leak", &cfo, 20, true) >= 98, "cfo");
	struct scene inv = cfo;
	inv.invert = true;
	inv.cfo_hz = -25e3;
	CHECK(run_scene("inverted spectrum", &inv, 20, true) >= 98, "inverted");
	struct scene snr = clean;
	snr.snr_db = 14;
	snr.cfo_hz = 10e3;
	CHECK(run_scene("snr 14 dB", &snr, 50, false) >= 90, "snr14");
	snr.snr_db = 10;
	run_scene("snr 10 dB (info)", &snr, 50, false);
	struct scene weak = clean;
	weak.amp = 12;
	weak.snr_db = 20;
	CHECK(run_scene("weak (amp 12 LSB)", &weak, 20, false) >= 95, "weak");

	/* noise only: false packets with a good CRC must not appear */
	{
		static uint32_t words[N];
		static uint8_t work[200000];
		struct dect_pkt pk[16];
		int bogus = 0;
		for (int t = 0; t < 20; t++) {
			for (uint32_t i = 0; i < N; i++) words[i] = dect_rx_word((int)lround(30 * gauss()), (int)lround(30 * gauss()));
			struct dect_seg seg = {words, N};
			struct dect_rx_cfg cfg = {.fs = FS, .if_hz = -2e6, .corr_min = 0.7f, .decim = g_decim};
			const int n = dect_rx_process(&cfg, &seg, 1, work, pk, 16);
			for (int i = 0; i < n; i++) bogus += pk[i].a_crc_ok;
		}
		printf("  noise only: %d CRC-valid false packets in 20 captures%s\n", bogus, g_decim == 4 ? "  [decim 4]" : "");
		CHECK(bogus == 0, "false packets");
	}
	}
	printf(fails ? "\n%d FAILURES\n" : "\nall passed\n", fails);
	return fails != 0;
}
