/* SPDX-License-Identifier: GPL-3.0-or-later */
/* dect_scan: receive-only DECT sniffer on the ESP32-S3 Wi-Fi radio (esp_sdr). Finds DECT base stations (FP),
 * decodes their beacon A-fields (RFPI, slot, carrier, multiframe), and measures the board's crystal error
 * against them. Nothing here transmits. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <esp_random.h>

#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>

#include "beacon.h"
#include "fp_mac.h"
#include "pp_mac.h"
#include "cardputer_ui.h"
#include "cardputer_audio.h"
#include <esp_mac.h>
#include "hlink.h"
#include "dect_phy.h"
#include "dect_auth.h"
#include <nvs_flash.h>
#include <nvs.h>
#include "sdr_os.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

#define FS_HZ      16e6
#define LO_OFS_KHZ 2000           /* LO this far above the carrier: DC / LO leakage lands 2 MHz away */
#define CAP_N      ESP_SDR_RX_SPAN_MAX
#define MAX_PKT    24
#define MAX_BASES  8
#define CFO_MAX_HZ 150e3f         /* DECT allows +-50 kHz at the FP; plus our crystal */

extern int32_t esp_sdr_fofs_khz;  /* esp_sdr_priv.h: kHz on top of the whole-MHz tune */

static enum dect_band g_band = DECT_BAND_EU;
static int g_iq = 1;              /* +1 normal (carrier at -2 MHz; measured on the S3), -1 swapped, 0 try both */
#define PT_RX_GAIN 78
static int g_gain = 60;           /* 40 (NoModem's LTE value) is too deaf for DECT; 70+ overloads */
static void *g_work;
static struct dect_pkt g_pkt[MAX_PKT];

struct base {
	uint64_t rfpi;
	int carrier;
	int pkts;
	int last_sn;
	float pwr, cfo;
	int iq;
};
static struct base g_bases[MAX_BASES];
static int g_nbases;

static int tune_khz(int32_t khz)
{
	const int32_t mhz = (khz + 500) / 1000;
	esp_sdr_fofs_khz = khz - mhz * 1000;
	const int rc = esp_sdr_set_freq((uint32_t)mhz);
	sdr_sleep_ms(2);
	return rc;
}

static int tune_carrier(int c)
{
	const uint32_t khz = dect_carrier_khz(g_band, c);
	if (!khz) return -EINVAL;
	return tune_khz((int32_t)khz + LO_OFS_KHZ);
}

/* One gapless capture (2.88 ms) and its packets. *t0 = cycle count of the first sample. */
static int capture(int iq, int *n_out, uint64_t *t0, int *iq_used)
{
	struct esp_sdr_rx_span span;
	const int rc = esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, CAP_N, 0, 0, NULL, NULL, &span);
	if (rc != 0) return rc;
	struct dect_seg segs[2 * ESP_SDR_RX_SPAN_BANKS - 1];
	for (unsigned i = 0; i < span.segs; i++) {
		segs[i].words = span.seg[i].words;
		segs[i].count = span.seg[i].count;
	}
	*t0 = span.t0;
	/* auto: carrier at -2 MHz first (normal I/Q), the mirror image if that gives no valid A-field */
	int n = 0;
	for (int t = 0; t < (iq ? 1 : 2); t++) {
		const int s = iq ? iq : (t == 0 ? 1 : -1);
		struct dect_rx_cfg cfg = {.fs = FS_HZ, .if_hz = -1e3 * LO_OFS_KHZ * s, .corr_min = 0.7f, .polarity = 0};
		n = dect_rx_process(&cfg, segs, (int)span.segs, g_work, g_pkt, MAX_PKT);
		*iq_used = s;
		/* a decode far off frequency is a neighbouring carrier or the mirror image, not this carrier */
		int ok = 0;
		for (int i = 0; i < n; i++) {
			if (fabsf(g_pkt[i].cfo_hz) > CFO_MAX_HZ) g_pkt[i].a_crc_ok = false;
			ok += g_pkt[i].a_crc_ok;
		}
		if (ok) break;
	}
	*n_out = n;
	return 0;
}

/* Frame phase of a packet, us modulo 10 ms. */
static float frame_phase_us(uint64_t t0, uint32_t pos)
{
	const double us = (double)t0 / (double)sdr_cycles_per_sec() * 1e6 + (double)pos / (FS_HZ / 1e6);
	return (float)fmod(us, DECT_FRAME_US);
}

static struct base *base_for(uint64_t rfpi, int c)
{
	for (int i = 0; i < g_nbases; i++)
		if (g_bases[i].carrier == c && g_bases[i].rfpi == rfpi) return &g_bases[i];
	if (g_nbases == MAX_BASES) return NULL;
	struct base *b = &g_bases[g_nbases++];
	memset(b, 0, sizeof(*b));
	b->rfpi = rfpi;
	b->carrier = c;
	b->last_sn = -1;
	return b;
}

static void cmd_scan(int caps)
{
	g_nbases = 0;
	P("scan: %s band, %d captures of %.2f ms per carrier, gain %d\n", g_band == DECT_BAND_US ? "US" : "EU", caps,
	  CAP_N / (FS_HZ / 1e3), g_gain);
	for (int c = 0; c < dect_band_carriers(g_band); c++) {
		const int rc = tune_carrier(c);
		int seen = 0, ok = 0;
		float pmax = -99;
		if (rc != 0 && rc != -ERANGE) {
			P("  c%d: tune failed %d\n", c, rc);
			continue;
		}
		for (int k = 0; k < caps; k++) {
			int n, iq;
			uint64_t t0;
			if (capture(g_iq, &n, &t0, &iq) != 0) continue;
			seen += n;
			for (int i = 0; i < n; i++) {
				const struct dect_pkt *p = &g_pkt[i];
				if (p->power_db > pmax) pmax = p->power_db;
				if (!p->a_crc_ok || !p->fp) continue;
				ok++;
				struct dect_ahdr h;
				dect_ahdr_parse(p->a, &h);
				/* group by RFPI once known: packets before the first Nt go to rfpi 0 */
				uint64_t id = 0;
				if (h.ta == DECT_TA_NT) id = dect_atail(p->a);
				struct base *b = NULL;
				if (id) {
					b = base_for(id, c);
					/* fold the anonymous one in */
					for (int j = 0; j < g_nbases; j++) {
						if (g_bases[j].carrier == c && g_bases[j].rfpi == 0 && b) {
							b->pkts += g_bases[j].pkts;
							g_bases[j] = g_bases[--g_nbases];
							b = base_for(id, c);
							break;
						}
					}
				} else {
					for (int j = 0; j < g_nbases && !b; j++) if (g_bases[j].carrier == c) b = &g_bases[j];
					if (!b) b = base_for(0, c);
				}
				if (!b) continue;
				b->pwr = (b->pwr * (float)b->pkts + p->power_db) / (float)(b->pkts + 1);
				b->cfo = (b->cfo * (float)b->pkts + p->cfo_hz) / (float)(b->pkts + 1);
				b->pkts++;
				b->iq = iq;
				struct dect_qt_ssi s;
				if (h.ta == DECT_TA_QT && dect_qt_ssi_parse(dect_atail(p->a), &s)) b->last_sn = s.sn;
			}
			vTaskDelay(1);
		}
		P("  c%d %4lu.%03lu MHz: %3d sync hits, %3d FP A-fields CRC ok%s\n", c,
		  (unsigned long)(dect_carrier_khz(g_band, c) / 1000), (unsigned long)(dect_carrier_khz(g_band, c) % 1000),
		  seen, ok, rc == -ERANGE ? " (PLL outside VCO window)" : "");
		if (seen && !ok) P("        strongest hit %.1f dB (no valid CRC)\n", pmax);
	}
	if (!g_nbases) {
		P("scan: no base station decoded. Try 'gain <n>' (0..63ish, -1 = AGC), 'band us', or 'raw <c>'.\n");
		return;
	}
	P("scan: %d base(s)\n", g_nbases);
	for (int i = 0; i < g_nbases; i++) {
		const struct base *b = &g_bases[i];
		const float f = (float)dect_carrier_khz(g_band, b->carrier) * 1e3f;
		P("  RFPI %010llx  carrier %d  slot %s%d  pkts %d  power %.1f dB  cfo %+.1f kHz (%+.2f ppm)  iq %s\n",
		  (unsigned long long)b->rfpi, b->carrier, b->last_sn < 0 ? "?" : "", b->last_sn < 0 ? 0 : b->last_sn,
		  b->pkts, b->pwr, b->cfo / 1e3f, b->cfo / f * 1e6f, b->iq > 0 ? "normal" : "swapped");
	}
}

static void cmd_listen(int c, int caps)
{
	char buf[160];
	const int rc = tune_carrier(c);
	if (rc != 0 && rc != -ERANGE) {
		P("listen: bad carrier\n");
		return;
	}
	P("listen: carrier %d, %d captures\n", c, caps);
	for (int k = 0; k < caps; k++) {
		int n, iq;
		uint64_t t0;
		if (capture(g_iq, &n, &t0, &iq) != 0) continue;
		for (int i = 0; i < n; i++) {
			const struct dect_pkt *p = &g_pkt[i];
			const float ph = frame_phase_us(t0, p->pos);
			dect_afield_describe(p->a, buf, sizeof(buf));
			P("  %s%s %7.1fus (slot~%2d) %5.1fdB cfo%+6.1fk corr %.2f %s %s\n", p->fp ? "FP" : "PP",
			  p->a_crc_ok ? "  " : " x", ph, (int)(ph / (DECT_FRAME_US / 24.0f)), p->power_db, p->cfo_hz / 1e3f,
			  p->corr, p->has_b ? "+B" : "  ", p->a_crc_ok ? buf : "(crc fail)");
		}
		vTaskDelay(1);
	}
}

/* Raw power profile of one capture: to see if anything is there at all. */
static void cmd_raw(int c)
{
	struct esp_sdr_rx_span span;
	const int rc = tune_carrier(c);
	if (rc != 0 && rc != -ERANGE) {
		P("raw: bad carrier\n");
		return;
	}
	if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, CAP_N, 0, 0, NULL, NULL, &span) != 0) {
		P("raw: capture failed\n");
		return;
	}
	P("raw: carrier %d, power per 120 us (dB re LSB^2):\n ", c);
	uint32_t idx = 0, acc_n = 0;
	double acc = 0, dc_i = 0, dc_q = 0;
	int peak = 0;
	for (unsigned s = 0; s < span.segs; s++) {
		for (uint32_t k = 0; k < span.seg[s].count; k++, idx++) {
			const int i = esp_sdr_rx_i(span.seg[s].words[k]), q = esp_sdr_rx_q(span.seg[s].words[k]);
			acc += (double)i * i + (double)q * q;
			dc_i += i;
			dc_q += q;
			if (abs(i) > peak) peak = abs(i);
			if (abs(q) > peak) peak = abs(q);
			if (++acc_n == 1920) {
				P(" %4.1f", 10 * log10(acc / acc_n + 1e-9));
				acc = 0;
				acc_n = 0;
			}
		}
	}
	P("\n  dc %.1f %.1f, peak |x| %d of 511\n", dc_i / idx, dc_q / idx, peak);
}

/* Raw capture to the console as hex words (for analysis on the PC: tools/esp_dump.py). */
static void cmd_dump(int c, int n)
{
	struct esp_sdr_rx_span span;
	const int rc = tune_carrier(c);
	if (rc != 0 && rc != -ERANGE) {
		P("dump: bad carrier\n");
		return;
	}
	if (n <= 0 || n > (int)CAP_N) n = CAP_N;
	if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, (size_t)n, 0, 0, NULL, NULL, &span) != 0) {
		P("dump: capture failed\n");
		return;
	}
	P("DUMP %lu carrier %d khz %lu lo_khz %lu\n", (unsigned long)span.count, c,
	  (unsigned long)dect_carrier_khz(g_band, c), (unsigned long)(dect_carrier_khz(g_band, c) + LO_OFS_KHZ));
	char line[16 * 6 + 2];
	int k = 0, len = 0;
	for (unsigned s = 0; s < span.segs; s++) {
		for (uint32_t j = 0; j < span.seg[s].count; j++) {
			static const char hx[] = "0123456789abcdef";
			const uint32_t w = span.seg[s].words[j] & 0xfffffu;
			for (int d = 4; d >= 0; d--) line[len++] = hx[(w >> (4 * d)) & 15];
			line[len++] = ' ';
			if (++k == 16) {
				line[len - 1] = '\n';
				sdr_console_write(line, (size_t)len);
				k = 0;
				len = 0;
			}
		}
	}
	if (len) {
		line[len - 1] = '\n';
		sdr_console_write(line, (size_t)len);
	}
	P("END\n");
}

/* Time the receiver on a synthetic PP P00 burst, as fp_mac decodes one slot window. */
static void cmd_rxbench(void)
{
	enum { N = 1736, AT = 192 };
	uint32_t *tx = malloc(N * sizeof(uint32_t)), *rx = malloc(N * sizeof(uint32_t));
	if (!tx || !rx) {
		free(tx);
		free(rx);
		P("rxbench: no memory\n");
		return;
	}
	uint8_t a[8], bits[DECT_P32_BITS / 8 + 1];
	dect_afield_make(a, DECT_TA_PT, DECT_BA_NONE, 0x00780e1234ull);
	const unsigned nb = dect_packet_build(bits, false, a, NULL);
	const size_t n = dect_gfsk_mod_packed(bits, nb, 16e6f, (float)DECT_DEVIATION_HZ, -2e6f, 200.0f, 16, tx, N - AT);
	for (int i = 0; i < N; i++) {
		int I = 0, Q = 0;
		if (i >= AT && (size_t)(i - AT) < n) {
			I = (int)((int32_t)(tx[i - AT] << 22) >> 22);
			Q = (int)((int32_t)(tx[i - AT] << 12) >> 22);
		}
		rx[i] = dect_rx_word(I + (int)(esp_random() % 7) - 3, Q + (int)(esp_random() % 7) - 3);
	}
	struct dect_seg sg = {rx, N};
	struct dect_pkt pk[4];
	dect_rx_clock = sdr_cycles32;
	static const struct {
		const char *name;
		float corr_min;
		uint32_t lo, hi;
	} cases[] = {{"front end + 2 positions", 2.0f, 192, 194}, {"front end + window search", 2.0f, 32, 352},
		     {"full decode (as fp)", 0.7f, 32, 352}, {"full decode, whole search", 0.7f, 0, 0},
		     {"float path (IF +0.1 Hz), 2 pos", 2.0f, 192, 194}, {"decim 4: full decode (as fp)", 0.7f, 144, 304}};
	for (unsigned c = 0; c < sizeof cases / sizeof cases[0]; c++) {
		struct dect_rx_cfg cfg = {.fs = 16e6, .if_hz = c == 4 ? -2.0000001e6 : -2e6, .corr_min = cases[c].corr_min, .polarity = 1,
					  .decim = c == 5 ? 4 : 0,
					  .search_lo = cases[c].lo, .search_hi = cases[c].hi};
		int np = 0;
		const uint32_t t0 = sdr_cycles32();
		for (int r = 0; r < 10; r++) np = dect_rx_process(&cfg, &sg, 1, g_work, pk, 4);
		const uint32_t dt = (sdr_cycles32() - t0) / 10;
		P("rxbench: %-28s %5lu us (%lu cyc/sample)  found %d%s  [setup %lu fe %lu sfs %lu cyc]\n", cases[c].name,
		  (unsigned long)sdr_cycles_to_us(dt), (unsigned long)(dt / N), np, np && pk[0].a_crc_ok ? " crc ok" : "",
		  (unsigned long)(dect_rx_prof[1] - dect_rx_prof[0]), (unsigned long)(dect_rx_prof[2] - dect_rx_prof[1]),
		  (unsigned long)(dect_rx_prof[3] - dect_rx_prof[2]));
	}
	dect_rx_clock = NULL;
	{
		volatile uint32_t acc = 0;
		const uint32_t t0 = sdr_cycles32();
		for (int r = 0; r < 10; r++)
			for (int i = 0; i < N; i++) acc += rx[i];
		const uint32_t dt = (sdr_cycles32() - t0) / 10;
		P("rxbench: %-28s %5lu us (%lu cyc/sample)\n", "read loop baseline", (unsigned long)sdr_cycles_to_us(dt),
		  (unsigned long)(dt / N));
	}
	free(tx);
	free(rx);
}

/* A PP P32 (as on a traffic bearer) decoded like fp does: time and B-field check */
static void cmd_rxbench32(void)
{
	enum { AT = 192, N = AT + 420 * 14 + 400 };
	uint32_t *rx = malloc(N * sizeof(uint32_t));
	if (!rx) {
		P("rxbench32: no memory\n");
		return;
	}
	uint8_t a[8], b[41], d[40], bits[DECT_P32_BITS / 8 + 1];
	for (int i = 0; i < 40; i++) d[i] = (uint8_t)esp_random();
	dect_afield_make(a, DECT_TA_NT, 0 /* U-type */, 0x0123456780ull);
	dect_bfield_make(b, d, 5);
	const unsigned nb = dect_packet_build(bits, false, a, b);
	memset(rx, 0, N * sizeof(uint32_t));
	const size_t n = dect_gfsk_mod_packed(bits, nb, 16e6f, (float)DECT_DEVIATION_HZ, -2e6f, 200.0f, 16, rx + AT, N - AT);
	for (int i = 0; i < N; i++) {
		int I = 0, Q = 0;
		if (i >= AT && (size_t)(i - AT) < n) {
			I = (int)((int32_t)(rx[i] << 22) >> 22);
			Q = (int)((int32_t)(rx[i] << 12) >> 22);
		}
		rx[i] = dect_rx_word(I + (int)(esp_random() % 7) - 3, Q + (int)(esp_random() % 7) - 3);
	}
	struct dect_seg sg = {rx, N};
	struct dect_pkt pk[4];
	struct dect_rx_cfg cfg = {.fs = 16e6, .if_hz = -2e6, .corr_min = 0.7f, .polarity = 1, .decim = 4,
				  .search_lo = (12 - 3) * 16, .search_hi = (12 + 7) * 16};
	int np = 0;
	const uint32_t t0 = sdr_cycles32();
	for (int r = 0; r < 10; r++) np = dect_rx_process(&cfg, &sg, 1, g_work, pk, 4);
	const uint32_t dt = (sdr_cycles32() - t0) / 10;
	bool bok = false;
	if (np && pk[0].has_b) {
		uint8_t c[41];
		memcpy(c, pk[0].b, 41);
		dect_scramble(c, 5);
		bok = dect_xcrc_ok(pk[0].b) && !memcmp(c, d, 40);
	}
	P("rxbench32: P32 decode %lu us, found %d, A %s, B %s\n", (unsigned long)sdr_cycles_to_us(dt), np,
	  np && pk[0].a_crc_ok ? "ok" : "bad", bok ? "ok (X-CRC, data)" : "bad");
	free(rx);
}

/* EN 300 175-7 annex K example: AC 9124, RS 0 */
static void cmd_authtest(void)
{
	uint8_t ac[4], k[16], ks[16], ks2[16], k2[16], res1[4], res2[4], res3[4], dck[8];
	const uint8_t rs[8] = {0}, rf[8] = {0xd0, 0x1f, 0xf9, 0xe2, 0x11, 0x68, 0x04, 0x21},
		      rp[8] = {0xa0, 0x3f, 0xf2, 0xc5, 0x23, 0xd0, 0x08, 0x42},
		      r3[8] = {0x9b, 0x11, 0x4f, 0x25, 0x54, 0x51, 0x88, 0x59};
	const uint32_t t0 = sdr_cycles32();
	dect_pin_to_ac("9124", ac);
	dect_auth_b1(ac, 4, k);
	dect_auth_a11(k, rs, ks);
	dect_auth_a12(ks, rf, NULL, res1);
	dect_auth_a21(k, rs, ks2);
	dect_auth_a22(ks2, rp, res2);
	const uint32_t dt = sdr_cycles32() - t0;
	dect_auth_b1(ks2, 16, k2);
	dect_auth_a11(k2, rs, ks);
	dect_auth_a12(ks, r3, dck, res3);
	const bool ok = !memcmp(res1, "\xf2\x8c\xf9\x11", 4) && !memcmp(res2, "\xee\xba\x4d\xb9", 4) &&
			!memcmp(res3, "\x96\x1b\x3a\x9f", 4) && !memcmp(dck, "\x85\x60\xdc\x32\x4e\xa4\x9f\x37", 8);
	P("authtest: DSAA annex K %s (4 DSAA runs in %lu us)\n", ok ? "OK" : "FAILED",
	  (unsigned long)sdr_cycles_to_us(dt));
}

static void cmd_xtal(void)
{
	const struct base *best = NULL;
	for (int i = 0; i < g_nbases; i++)
		if (g_bases[i].pkts >= 5 && (!best || g_bases[i].pwr > best->pwr)) best = &g_bases[i];
	if (!best) {
		P("xtal: run 'scan' first (needs a base with 5+ packets)\n");
		return;
	}
	const float f = (float)dect_carrier_khz(g_band, best->carrier) * 1e3f;
	const int32_t was = esp_sdr_get_freq_corr_ppb();
	const int32_t ppb = was - (int32_t)lroundf(best->cfo * 1e9f / f);
	const int rc = esp_sdr_set_freq_corr_ppb(ppb);
	P("xtal: %ld -> %ld ppb (%d). Bases are only accurate to a few ppm themselves.\n", (long)was, (long)ppb, rc);
}

#define OUR_RFPI 0x0123456780ull  /* class A, made up; distinct from the neighbours' 03xxxxxxxx */

/* beacon <carrier> <slot> <seconds> [txgain] [open] */
static void cmd_beacon(char **w, int n)
{
	struct beacon_cfg c = {.rfpi = OUR_RFPI, .carrier = atoi(w[1]), .slot = atoi(w[2]), .seconds = atoi(w[3]),
			       .tx_gain = n > 4 ? atoi(w[4]) : 0, .open = n > 5 && !strcmp(w[5], "open")};
	c.carrier_khz = dect_carrier_khz(g_band, c.carrier);
	if (!c.carrier_khz || c.slot < 0 || c.slot > 11 || c.seconds <= 0 || c.seconds > 600) {
		P("beacon <carrier 0-9> <slot 0-11> <seconds 1-600> [txgain 0-17] [open]\n");
		return;
	}
	const int rc = beacon_run(&c, g_work, dect_rx_work_bytes(CAP_N));
	if (rc) P("beacon: failed %d\n", rc);
	(void)tune_carrier(c.carrier);
}

/* fp <carrier> <seconds> [txgain] [open] */
/* the registered PT (one): IPUI and UAK in NVS, namespace "dect". NVS is only brought up around these accesses: its
 * caches would take heap the receiver needs. */
static esp_err_t nvs_up(void)
{
	esp_err_t e = nvs_flash_init();
	if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		nvs_flash_erase();
		e = nvs_flash_init();
	}
	return e;
}

static void keys_save(const uint8_t *ipui, unsigned ipui_len, const uint8_t uak[16])
{
	nvs_handle_t h;
	esp_err_t e = nvs_up();
	if (e == ESP_OK) e = nvs_open("dect", NVS_READWRITE, &h);
	if (e == ESP_OK) e = nvs_set_blob(h, "ipui", ipui, ipui_len);
	if (e == ESP_OK) e = nvs_set_blob(h, "uak", uak, 16);
	if (e == ESP_OK) e = nvs_commit(h);
	nvs_close(h);
	nvs_flash_deinit();
	P("keys: %s\n", e == ESP_OK ? "registration saved to flash" : esp_err_to_name(e));
}

static void cmd_keys(void)
{
	nvs_handle_t h;
	uint8_t ipui[8], uak[16];
	size_t li = sizeof ipui, lu = sizeof uak;
	if (nvs_up() != ESP_OK || nvs_open("dect", NVS_READONLY, &h) != ESP_OK || nvs_get_blob(h, "ipui", ipui, &li) != ESP_OK ||
	    nvs_get_blob(h, "uak", uak, &lu) != ESP_OK) {
		nvs_flash_deinit();
		P("keys: no registration stored\n");
		return;
	}
	nvs_close(h);
	nvs_flash_deinit();
	P("keys: IPUI ");
	for (size_t i = 0; i < li; i++) P("%02x", ipui[i]);
	P(" UAK ");
	for (size_t i = 0; i < lu; i++) P("%02x", uak[i]);
	P("\n");
}

/* clock <seconds>: 'T' frames every 10 ms for the host to measure the crystal against NTP (dectbridge/clock.py).
 * The radio stays off. Any host-link command ('C' "quit") ends it early. */
static void cmd_clock(int seconds)
{
	if (seconds <= 0 || seconds > 3600) {
		P("clock <seconds 1-3600>\n");
		return;
	}
	struct hlink *h = calloc(1, sizeof(*h));
	if (!h) {
		P("clock: no memory\n");
		return;
	}
	hl_init(h);
	P("clock: %d s of time frames\n", seconds);
	sdr_console_sync();
	const int64_t t0 = esp_timer_get_time();
	for (uint32_t i = 0; i < (uint32_t)seconds * 100u; i++) {
		const int64_t at = t0 + (int64_t)i * 10000;
		while (esp_timer_get_time() < at - 2500) vTaskDelay(1); /* to a tick (1 ms) before, then spin */
		while (esp_timer_get_time() < at) {
		}
		hl_time(h, i);
		hl_poll(h);
		if (h->quit || h->cmd[0]) break;
	}
	free(h);
	P("clock: done\n");
}

/* pp <carrier> <seconds>: the handset's first step, receive only. Find a base's beacon, then predict its packet every
 * frame, capture a short window around it, and follow its timing (phase and frame period). Prints once a second:
 * packets seen, timing error, the base's frame period against our crystal and against true time (our ppb is
 * the crystal's error, measured against NTP), carrier offset, and the latest A-field. */
#define PP_PRE_US  80
#define PP_WIN_US  560
static void cmd_pp(int c, int seconds)
{
	const int rc = tune_carrier(c);
	if ((rc != 0 && rc != -ERANGE) || seconds <= 0 || seconds > 3600) {
		P("pp <carrier> <seconds 1-3600>\n");
		return;
	}
	const double cps = (double)sdr_cycles_per_sec(), spc = cps / FS_HZ; /* cycles per sample */
	const double nominal = cps / 100.0;                                 /* 10 ms in our cycles */
	const double ppb = esp_sdr_get_freq_corr_ppb();
	char buf[160];
	struct esp_sdr_rx_span span;
	struct dect_seg segs[2 * ESP_SDR_RX_SPAN_BANKS - 1];
	uint64_t rfpi = 0, tref = 0;

	/* acquire: gapless spans until a beacon with a good CRC */
	P("pp: carrier %d, looking for a base (crystal %+.0f ppb)\n", c, ppb);
	const uint64_t give_up = sdr_cycles64() + (uint64_t)(cps * 5);
	while (!tref && sdr_cycles64() < give_up) {
		int n, iq;
		uint64_t t0;
		if (capture(g_iq, &n, &t0, &iq) != 0) continue;
		for (int i = 0; i < n && !tref; i++)
			if (g_pkt[i].fp && g_pkt[i].a_crc_ok && (g_pkt[i].a[0] >> 5) == DECT_TA_NT) {
				tref = t0 + (uint64_t)llround(g_pkt[i].pos * spc);
				for (int k = 1; k <= 5; k++) rfpi = rfpi << 8 | g_pkt[i].a[k];
			}
		vTaskDelay(1);
	}
	if (!tref) {
		P("pp: no base on carrier %d\n", c);
		return;
	}
	P("pp: locked to RFPI %010llx\n", (unsigned long long)rfpi);

	double period = nominal; /* the base's frame, in our cycles */
	const uint32_t pre = (uint32_t)(PP_PRE_US * FS_HZ / 1e6), win = (uint32_t)(PP_WIN_US * FS_HZ / 1e6);
	int hits = 0, frames = 0, lost = 0;
	double err_sum = 0, err_max = 0, cfo_sum = 0;
	const uint64_t end = sdr_cycles64() + (uint64_t)(cps * seconds);
	uint64_t next_print = sdr_cycles64() + (uint64_t)cps;
	char last_a[96] = "";
	while (sdr_cycles64() < end) {
		/* the next predicted packet at least 1 ms ahead */
		const uint64_t now = sdr_cycles64();
		int64_t k = (int64_t)ceil(((double)(now - tref) + cps * 1e-3 + pre * spc) / period);
		if (k < 1) k = 1;
		const uint64_t pred = tref + (uint64_t)llround(k * period);
		frames++;
		if (esp_sdr_rx_capture_span_at(ESP_SDR_RATE_16MSPS, win, pred - (uint64_t)llround(pre * spc), 20000, NULL,
					       NULL, &span) == 0) {
			for (unsigned i = 0; i < span.segs; i++) segs[i].words = span.seg[i].words, segs[i].count = span.seg[i].count;
			struct dect_rx_cfg cfg = {.fs = FS_HZ, .if_hz = -1e3 * LO_OFS_KHZ * g_iq, .corr_min = 0.7f, .polarity = 0};
			const int n = dect_rx_process(&cfg, segs, (int)span.segs, g_work, g_pkt, MAX_PKT);
			for (int i = 0; i < n; i++) {
				const struct dect_pkt *p = &g_pkt[i];
				if (!p->fp || !p->a_crc_ok || fabsf(p->cfo_hz) > CFO_MAX_HZ) continue;
				const uint64_t t = span.t0 + (uint64_t)llround(p->pos * spc);
				const double e = (double)(int64_t)(t - pred); /* cycles */
				/* phase to the packet, period a little towards what this frame says */
				period += 0.05 * e / (double)k;
				tref = t;
				hits++;
				err_sum += fabs(e);
				if (fabs(e) > err_max) err_max = fabs(e);
				cfo_sum += p->cfo_hz;
				dect_afield_describe(p->a, last_a, sizeof last_a);
				break;
			}
		}
		if (sdr_cycles64() >= next_print) {
			next_print += (uint64_t)cps;
			const double us = 1e6 / cps;
			const double per_ppm = (period / nominal - 1) * 1e6;
			P("pp: %3d/%3d pkts, err %5.2f us mean %5.2f max, period %+7.2f ppm (base vs true %+6.2f ppm), cfo %+5.1f kHz, %s\n",
			  hits, frames, hits ? err_sum / hits * us : 0, err_max * us, per_ppm, per_ppm - ppb * 1e-3,
			  hits ? cfo_sum / hits / 1e3 : 0, last_a);
			lost = hits ? 0 : lost + 1;
			if (lost >= 3) {
				P("pp: lost the base\n");
				break;
			}
			hits = frames = 0;
			err_sum = err_max = cfo_sum = 0;
		}
		(void)buf;
		vTaskDelay(1);
	}
	P("pp: done\n");
}

/* pt <carrier> <seconds> [reg] [call=<number>] [s=<call seconds>] [pin=NNNN] [txgain=N]: be a handset (TRANSMITS).
 * The subscription (UAK) is kept in NVS ("dect_pt"). */
static int run_pt(struct pt_cfg *cp);

static void cmd_pt(char **w, int n)
{
	static struct pt_cfg c;
	memset(&c, 0, sizeof c);
	c.carrier = atoi(w[1]);
	c.seconds = atoi(w[2]);
	c.tx_gain = 8;
	c.call_s = 20;
	c.rfpi = OUR_RFPI; /* our own base by default; rfpi=0 for any */
	strcpy(c.pin, "0000");
	for (int i = 3; i < n; i++) {
		if (!strcmp(w[i], "reg")) c.reg = true;
		else if (!strncmp(w[i], "call=", 5) && strlen(w[i] + 5) < sizeof c.call) strcpy(c.call, w[i] + 5);
		else if (!strncmp(w[i], "s=", 2)) c.call_s = atoi(w[i] + 2);
		else if (!strncmp(w[i], "txgain=", 7)) c.tx_gain = atoi(w[i] + 7);
		else if (!strncmp(w[i], "rfpi=", 5)) c.rfpi = strtoull(w[i] + 5, NULL, 16);
		else if (!strcmp(w[i], "voice")) c.voice_down = au_down, c.voice_up = au_up;
		else if (!strncmp(w[i], "pin=", 4) && strlen(w[i] + 4) < sizeof c.pin) strcpy(c.pin, w[i] + 4);
	}
	c.carrier_khz = dect_carrier_khz(g_band, c.carrier);
	if (!c.carrier_khz || c.seconds <= 0 || c.seconds > 600) {
		P("pt <carrier> <seconds 1-600> [reg] [call=<number>] [s=<call seconds>] [pin=NNNN] [txgain=N] [voice]\n");
		return;
	}
	run_pt(&c);
}

/* the subscription from NVS, the run, and a new subscription back to NVS; the carrier is kept when a base was found */
static int run_pt(struct pt_cfg *cp)
{
#define c (*cp)
	/* IPUI type N from our MAC: PUT 0, EMC 0x1xxx, PSN */
	uint8_t mac[6];
	esp_read_mac(mac, ESP_MAC_WIFI_STA);
	c.ipui[0] = 0x01;
	memcpy(c.ipui + 1, mac + 2, 4);
	nvs_handle_t h;
	size_t l = sizeof c.uak;
	if (nvs_up() == ESP_OK && nvs_open("dect_pt", NVS_READONLY, &h) == ESP_OK) {
		c.have_uak = nvs_get_blob(h, "uak", c.uak, &l) == ESP_OK && l == 16;
		nvs_close(h);
	}
	nvs_flash_deinit();
	(void)tune_carrier(c.carrier);
	if (c.voice_down && !au_start()) {
		P("pt: no Cardputer audio, the test tone instead\n");
		c.voice_down = NULL;
		c.voice_up = NULL;
	}
	/* the handset hears a weak ESP base: at the base's gain (60) its signal sits in the ADC's lowest bits.
	 * 78 decoded 2-3x the beacons in a sweep at 10 cm (82, the maximum, no better) */
	esp_sdr_rx_set_gain(PT_RX_GAIN);
	const int rc = pt_run(&c, g_work, dect_rx_work_bytes(CAP_N));
	esp_sdr_rx_set_gain(g_gain);
	if (c.voice_down) {
		au_stop();
		unsigned pl, un, se;
		int pk, rms;
		au_stats(&pl, &un, &se, &pk, &rms);
		P("pt: audio: %u frames played, %u underruns, %u mic frames, mic peak %d rms %d\n", pl, un, se, pk, rms);
	}
	if (rc) P("pt: failed %d\n", rc);
	if ((c.reg_ok || rc == 0) && nvs_up() == ESP_OK && nvs_open("dect_pt", NVS_READWRITE, &h) == ESP_OK) {
		if (c.reg_ok) {
			nvs_set_blob(h, "uak", c.uak, 16);
			nvs_set_u64(h, "rfpi", c.rfpi);
			P("pt: subscription saved (RFPI %010llx)\n", (unsigned long long)c.rfpi);
		}
		if (rc == 0) nvs_set_i32(h, "carrier", c.carrier);
		nvs_commit(h);
		nvs_close(h);
		nvs_flash_deinit();
	}
	(void)tune_carrier(c.carrier);
	return rc;
#undef c
}

/* ---- the Cardputer's dialer: the console's idle loop runs it, so the serial console keeps working ---- */
static struct {
	bool tried, up;
	char num[sizeof ((struct pt_cfg *)0)->call];
	int carrier;
	bool have_uak;
	uint64_t rfpi;
	int shown_state;
	unsigned shown_s;
} D;

#define C_BG UI_RGB(0, 0, 0)
#define C_HEAD UI_RGB(0, 60, 140)
#define C_TXT UI_RGB(230, 230, 230)
#define C_DIM UI_RGB(120, 120, 120)
#define C_NUM UI_RGB(255, 255, 255)
#define C_OK UI_RGB(80, 220, 120)
#define C_BAD UI_RGB(255, 90, 70)

static void d_status(const char *s, uint16_t color) { ui_text(84, 2, color, C_BG, s); }

static void d_load(void)
{
	nvs_handle_t h;
	uint8_t uak[16];
	size_t l = sizeof uak;
	D.carrier = 0;
	D.have_uak = false;
	D.rfpi = 0;
	if (nvs_up() == ESP_OK && nvs_open("dect_pt", NVS_READONLY, &h) == ESP_OK) {
		D.have_uak = nvs_get_blob(h, "uak", uak, &l) == ESP_OK && l == 16;
		int32_t cr;
		if (nvs_get_i32(h, "carrier", &cr) == ESP_OK) D.carrier = cr;
		nvs_get_u64(h, "rfpi", &D.rfpi);
		nvs_close(h);
	}
	nvs_flash_deinit();
}

static void d_info(void)
{
	char b[48];
	if (D.have_uak) snprintf(b, sizeof b, "base %010llx  ch %d", (unsigned long long)D.rfpi, D.carrier);
	else snprintf(b, sizeof b, "not registered  ch %d", D.carrier);
	ui_text(20, 1, D.have_uak ? C_TXT : C_BAD, C_BG, b);
}

static void d_number(void)
{
	char b[sizeof D.num + 1];
	const size_t n = strlen(D.num);
	snprintf(b, sizeof b, "%s_", n > 11 ? D.num + n - 11 : D.num); /* the last 11 digits fit at scale 3 */
	ui_text(44, 3, C_NUM, C_BG, b);
}

static void d_screen(void)
{
	ui_fill(0, UI_H, C_BG);
	ui_text(0, 2, C_TXT, C_HEAD, "ESP-DECT handset");
	d_info();
	d_number();
	d_status(D.have_uak ? "ready" : "press r to register", D.have_uak ? C_OK : C_DIM);
	ui_text(112, 1, C_DIM, C_BG, "enter call  del erase  ` hang up");
	ui_text(124, 1, C_DIM, C_BG, "r register  c carrier  f flip");
}

/* during a run: shows its state and asks to hang up on enter or ` */
static bool d_ui(int st, bool bearer, unsigned call_s)
{
	const int k = ui_key();
	if (st != D.shown_state || (st == PT_CALL && call_s != D.shown_s)) {
		char b[24];
		D.shown_state = st;
		D.shown_s = call_s;
		if (st == PT_CALL) {
			snprintf(b, sizeof b, "in call %u:%02u", call_s / 60, call_s % 60);
			d_status(b, C_OK);
		} else if (st == PT_SETUP_SENT) {
			d_status("calling...", C_TXT);
		} else if (st == PT_REL_SENT || st == PT_DONE) {
			d_status("hanging up", C_DIM);
		} else if (st == PT_AR_SENT || st == PT_AUTH_SENT) {
			d_status("registering...", C_TXT);
		} else {
			d_status(bearer ? "connecting..." : "waiting for base", C_TXT);
		}
	}
	return k == '\n' || k == 27;
}

static void d_run(bool reg)
{
	static struct pt_cfg c;
	memset(&c, 0, sizeof c);
	c.carrier = D.carrier;
	c.carrier_khz = dect_carrier_khz(g_band, c.carrier);
	c.seconds = reg ? 40 : 600;
	c.call_s = 600;
	c.tx_gain = 12; /* two boards on a desk hear each other at 8 only barely */
	c.rfpi = D.have_uak && D.rfpi ? D.rfpi : OUR_RFPI;
	c.reg = reg;
	strcpy(c.pin, "0000");
	if (!reg) strcpy(c.call, D.num);
	c.ui = d_ui;
	c.voice_down = au_down;
	c.voice_up = au_up;
	D.shown_state = -1;
	d_status("searching base...", C_TXT);
	P("dialer: %s on carrier %d\n", reg ? "register" : c.call, c.carrier);
	const int rc = run_pt(&c);
	d_load();
	d_info();
	if (rc == -ENOENT) d_status("no base found", C_BAD);
	else if (reg) d_status(c.reg_ok ? "registered" : "registration failed", c.reg_ok ? C_OK : C_BAD);
	else if (c.max_state >= PT_CALL) d_status("call ended", C_TXT);
	else if (c.max_state >= PT_LOCATED) d_status("call refused", C_BAD);
	else d_status("base did not answer", C_BAD);
	P("dect> ");
}

static void dialer_tick(void)
{
	if (!D.tried) {
		D.tried = true;
		D.up = ui_init();
		if (!D.up) return;
		d_load();
		d_screen();
		P("dialer: Cardputer screen and keyboard found\n");
	}
	if (!D.up) return;
	const int k = ui_key();
	if (!k) return;
	const size_t n = strlen(D.num);
	if ((k >= '0' && k <= '9') || k == '*' || k == '#') {
		if (n + 1 < sizeof D.num) D.num[n] = (char)k, D.num[n + 1] = 0;
		d_number();
	} else if (k == '\b') {
		if (n) D.num[n - 1] = 0;
		d_number();
	} else if (k == 27) {
		D.num[0] = 0;
		d_number();
	} else if (k == 'c') {
		D.carrier = (D.carrier + 1) % 10;
		d_info();
	} else if (k == 'f') {
		ui_flip();
		d_screen();
	} else if (k == 'r') {
		d_run(true);
	} else if (k == '\n' && n) {
		if (!D.have_uak) d_status("register first (r)", C_BAD);
		else d_run(false);
	}
}

static void cmd_fp(char **w, int n)
{
	struct fp_cfg c = {.rfpi = OUR_RFPI, .carrier = atoi(w[1]), .seconds = atoi(w[2]),
			   .tx_gain = n > 3 ? atoi(w[3]) : 0, .pin = "0000"};
	/* flags after the tx gain, any order: open test nokey pin=NNNN */
	for (int i = 4; i < n; i++) {
		if (!strcmp(w[i], "open")) c.open = true;
		else if (!strcmp(w[i], "test")) c.test = true;
		else if (!strcmp(w[i], "testrev")) c.test = c.test_rev = true;
		else if (!strcmp(w[i], "nokey")) c.no_key_alloc = true;
		else if (!strncmp(w[i], "audio=", 6)) c.audio_mode = atoi(w[i] + 6);
		else if (!strcmp(w[i], "host")) c.host_link = true;
		else if (!strncmp(w[i], "pin=", 4) && strlen(w[i] + 4) < sizeof c.pin) strcpy(c.pin, w[i] + 4);
	}
	c.carrier_khz = dect_carrier_khz(g_band, c.carrier);
	/* with the host link the bridge keeps it alive (and stops it), so it may run long */
	if (!c.carrier_khz || c.seconds <= 0 || c.seconds > (c.host_link ? 86400 : 600)) {
		P("fp <carrier 0-9> <seconds 1-600, host: 1-86400> [txgain 0-17] [open] [nokey] [pin=NNNN] [audio=N] [host] [test]\n");
		return;
	}
	const int rc = fp_run(&c, g_work, dect_rx_work_bytes(CAP_N));
	if (rc) P("fp: failed %d\n", rc);
	if (c.reg_ok) keys_save(c.ipui, c.ipui_len, c.uak); /* flash writes only now, with the radio idle */
	(void)tune_carrier(c.carrier);
}

static void run(char *line)
{
	char *w[10], *save = NULL;
	int n = 0;
	for (char *t = strtok_r(line, " \t\r\n", &save); t && n < 10; t = strtok_r(NULL, " \t\r\n", &save)) w[n++] = t;
	if (!n) return;
	if (!strcmp(w[0], "scan")) cmd_scan(n > 1 ? atoi(w[1]) : 20);
	else if (!strcmp(w[0], "listen") && n >= 2) cmd_listen(atoi(w[1]), n > 2 ? atoi(w[2]) : 20);
	else if (!strcmp(w[0], "raw") && n == 2) cmd_raw(atoi(w[1]));
	else if (!strcmp(w[0], "xtal")) cmd_xtal();
	else if (!strcmp(w[0], "pt") && n >= 3) cmd_pt(w, n);
	else if (!strcmp(w[0], "pp") && n == 3) cmd_pp(atoi(w[1]), atoi(w[2]));
	else if (!strcmp(w[0], "ui")) {
		if (n == 2 && !strcmp(w[1], "flip")) ui_flip(), d_screen();
		P("ui: %s, carrier %d, %s\n", D.up ? "Cardputer screen and keyboard" : D.tried ? "no Cardputer keyboard" : "not started",
		  D.carrier, D.have_uak ? "registered" : "not registered");
	}
	else if (!strcmp(w[0], "clock") && n == 2) cmd_clock(atoi(w[1]));
	else if (!strcmp(w[0], "rxbench")) cmd_rxbench();
	else if (!strcmp(w[0], "rxbench32")) cmd_rxbench32();
	else if (!strcmp(w[0], "authtest")) cmd_authtest();
	else if (!strcmp(w[0], "keys")) cmd_keys();
	else if (!strcmp(w[0], "beacon") && n >= 4) cmd_beacon(w, n);
	else if (!strcmp(w[0], "fp") && n >= 3) cmd_fp(w, n);
	else if (!strcmp(w[0], "dump") && n >= 2) cmd_dump(atoi(w[1]), n > 2 ? atoi(w[2]) : 0);
	else if (!strcmp(w[0], "band") && n == 2) {
		g_band = !strcmp(w[1], "us") ? DECT_BAND_US : DECT_BAND_EU;
		P("band %s, %d carriers\n", g_band == DECT_BAND_US ? "US (DECT 6.0)" : "EU", dect_band_carriers(g_band));
	} else if (!strcmp(w[0], "gain") && n == 2) {
		g_gain = atoi(w[1]);
		P("gain %d: %d\n", g_gain, esp_sdr_rx_set_gain(g_gain));
	} else if (!strcmp(w[0], "ppb") && n == 2) P("ppb: %d\n", esp_sdr_set_freq_corr_ppb(atoi(w[1])));
	else if (!strcmp(w[0], "iq") && n == 2) {
		g_iq = !strcmp(w[1], "normal") ? 1 : !strcmp(w[1], "swapped") ? -1 : 0;
		P("iq %d\n", g_iq);
	} else if (!strcmp(w[0], "reset")) esp_restart();
	else
		P("commands: scan [captures] | listen <carrier> [captures] | raw <carrier> | dump <carrier> [n] | xtal | clock <s> | pp <carrier> <s> | pt <carrier> <s> [reg] [call=N] (TRANSMITS) | ui [flip] |\n          beacon <carrier> <slot> <s> [txgain] [open] | fp <carrier> <s> [txgain] [open] (both TRANSMIT) | band eu|us |\n"
		  "          gain <n|-1> | ppb <n> | iq auto|normal|swapped | reset\n");
}

static void shell(void)
{
	static char line[128];
	size_t len = 0;
	P("dect> ");
	sdr_console_sync();
	for (;;) {
		const int ch = sdr_console_getc();
		if (ch < 0) {
			dialer_tick();
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		if (ch == '\r' || ch == '\n') {
			P("\n");
			line[len] = 0;
			run(line);
			len = 0;
			P("dect> ");
			sdr_console_sync();
		} else if ((ch == 8 || ch == 127) && len) {
			len--;
			P("\b \b");
		} else if (ch >= 32 && len < sizeof(line) - 1) {
			line[len++] = (char)ch;
			char e[2] = {(char)ch, 0};
			P("%s", e);
		}
		sdr_console_sync();
	}
}

static void main_task(void *arg)
{
	(void)arg;
	P("\ndect_scan (rx scanner + beacon tx)\n");
	P("heap: largest %u free %u, work needs %u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned)dect_rx_work_bytes(CAP_N));
	g_work = malloc(dect_rx_work_bytes(CAP_N));
	int rc = g_work ? 0 : -ENOMEM;
	if (rc == 0) rc = esp_sdr_init();
	if (rc == 0) rc = esp_sdr_rx_set_lpf(0);
	if (rc == 0) rc = esp_sdr_rx_set_gain(g_gain);
	if (rc != 0) P("dect_scan: start failed (%d)\n", rc);
	else P("dect_scan: ready. Type 'scan' (put the phone's own base nearby), 'help' for commands.\n");
	shell();
}

void app_main(void)
{
	sdr_os_init();
	esp_log_set_vprintf(sdr_console_vprintf);
	/* core 1, like NoModem: the capture locks interrupts for ~3 ms */
	xTaskCreatePinnedToCore(main_task, "dect", 16384, NULL, 5, NULL, 1);
}
