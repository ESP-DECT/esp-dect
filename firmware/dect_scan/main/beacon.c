/* SPDX-License-Identifier: GPL-3.0-or-later */
/* DECT FP beacon (dummy bearer): one P00 packet per 10 ms frame in a fixed slot. Frame 8 of each multiframe
 * carries Qt (rotating SSI / FP capabilities / extended capabilities / multiframe number), the others Nt (RFPI).
 * TRANSMITS. Weakest power step by default. */
#include <errno.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <esp_sdr/esp_sdr.h>

#include "beacon.h"
#include "dect_phy.h"
#include "sdr_os.h"

#define P(...) sdr_console_printf(__VA_ARGS__)

#define TX_FS      40e6f
#define TX_AMP     300.0f          /* of 511 */
#define TX_RAMP    40              /* 1 us power ramp at each end */
#define TX_MAX     3600            /* samples of one P00 at 40 MS/s, with margin */
#define TX_PAD     256             /* banks 1 and 2: the minimum, silent */
#define LO_OFS_KHZ 2000            /* LO 2 MHz above the carrier, waveform shifted down: LO leakage off-channel */
#define FRAME_CYC  2400000u        /* 10 ms at 240 MHz */
#define SLOT_CYC   100000u         /* 416.67 us */

extern int32_t esp_sdr_fofs_khz;

/* In the caller's scratch memory (the receiver's work buffer): no static RAM, the heap is tight. */
static int16_t *s_iq;
static uint32_t *s_nt, *s_qt;
static size_t s_nt_n, s_qt_n;

size_t beacon_scratch_bytes(void)
{
	return TX_MAX * (2 * sizeof(int16_t) + 2 * sizeof(uint32_t));
}

/* GAP base capabilities, as a real base sends them (FP caps 0x85110), plus "access rights requests" when open. */
#define FPC_DEFAULT 0x85110u
#define EXTCAPS_TAIL 0x4000000000ull

static size_t make_wave(const uint8_t a[8], uint32_t *out)
{
	uint8_t bits[DECT_P32_BITS / 8 + 1];
	const unsigned nb = dect_packet_build(bits, true, a, NULL);
	const size_t n = dect_gfsk_mod_i16(bits, nb, TX_FS, (float)DECT_DEVIATION_HZ, -1e3f * LO_OFS_KHZ, TX_AMP, TX_RAMP,
					   s_iq, TX_MAX);
	for (size_t i = 0; i < n; i++) out[i] = esp_sdr_tx_word(s_iq[2 * i], s_iq[2 * i + 1]);
	return n;
}

/* The Qt of multiframe m. */
static uint64_t qt_tail(const struct beacon_cfg *c, uint32_t m)
{
	switch (m % 6) {
	case 1: {
		uint16_t hlc = DECT_HLC_ADPCM | DECT_HLC_GAP | DECT_HLC_AUTH | DECT_HLC_LOCREG | DECT_HLC_CISS;
		if (c->open) hlc |= DECT_HLC_ACCESS_RIGHTS;
		return dect_qt_fpcaps_build(FPC_DEFAULT, hlc);
	}
	case 3:
		return EXTCAPS_TAIL;
	case 5:
		return dect_qt_mfn_build(m);
	default: {
		const struct dect_qt_ssi s = {.sn = (uint8_t)c->slot, .cn = (uint8_t)c->carrier,
					      .pscn = (uint8_t)c->carrier, .rfcars = 0x3fe};
		return dect_qt_ssi_build(&s);
	}
	}
}

static void stage(const uint32_t *wave, size_t n)
{
	size_t cap;
	esp_sdr_tx_cpu_own();
	uint32_t *b0 = esp_sdr_tx_loop_buf(0, &cap);
	memcpy(b0, wave, n * sizeof(uint32_t));
	for (int k = 1; k <= 2; k++) {
		uint32_t *b = esp_sdr_tx_loop_buf(k, &cap);
		memset(b, 0, TX_PAD * sizeof(uint32_t));
	}
}

int beacon_run(const struct beacon_cfg *c, void *scratch, size_t scratch_len)
{
	uint8_t a[8];
	if (scratch_len < beacon_scratch_bytes()) return -ENOMEM;
	s_nt = (uint32_t *)scratch;
	s_qt = s_nt + TX_MAX;
	s_iq = (int16_t *)(s_qt + TX_MAX);
	const int32_t khz = (int32_t)c->carrier_khz + LO_OFS_KHZ;
	const int32_t mhz = (khz + 500) / 1000;
	esp_sdr_fofs_khz = khz - mhz * 1000;

	dect_afield_make(a, DECT_TA_NT, DECT_BA_NONE, c->rfpi);
	const uint32_t g0 = sdr_cycles32();
	s_nt_n = make_wave(a, s_nt);
	const uint32_t gen_us = sdr_cycles_to_us(sdr_cycles32() - g0);
	if (s_nt_n > ESP_SDR_SAMPLES_MAX) return -E2BIG;

	int rc = esp_sdr_tx_set_gain(c->tx_gain);
	if (rc) return rc;
	esp_sdr_fastlock_enable(1);
	esp_sdr_fastlock_set_settle(150);

	/* frame length in cycles, corrected for the crystal (ppb > 0: our clock runs fast, a frame needs more) */
	const int32_t ppb = esp_sdr_get_freq_corr_ppb();
	const double frame_cyc = FRAME_CYC * (1.0 + ppb * 1e-9);
	double t_acc = 0;
	const uint32_t t_base = sdr_cycles32() + sdr_us_to_cycles(30000) + (uint32_t)c->slot * SLOT_CYC;
	const uint32_t frames = (uint32_t)c->seconds * 100u;
	uint32_t sent = 0, late = 0, errs = 0, max_begin = 0, max_end = 0, mf = 0;
	const size_t counts_nt[3] = {s_nt_n, TX_PAD, TX_PAD};

	P("beacon: RFPI %010llx carrier %d (%lu kHz) slot %d, %d s, tx gain %d, %s, ppb %ld; wave %u samples (%lu us to make)\n",
	  (unsigned long long)c->rfpi, c->carrier, (unsigned long)c->carrier_khz, c->slot, c->seconds, c->tx_gain,
	  c->open ? "registration OPEN" : "closed", (long)ppb, (unsigned)s_nt_n, (unsigned long)gen_us);
	dect_afield_make(a, DECT_TA_QT, DECT_BA_NONE, qt_tail(c, mf));
	s_qt_n = make_wave(a, s_qt);

	for (uint32_t f = 0; f < frames; f++) {
		const uint32_t fn = f & 15;
		const uint32_t target = t_base + (uint32_t)llround(t_acc);
		t_acc += frame_cyc;
		/* coarse wait (ticks), leaving 2 ms for the session set-up */
		while ((int32_t)(target - sdr_cycles32()) > (int32_t)sdr_us_to_cycles(3000)) vTaskDelay(1);
		if ((int32_t)(target - sdr_cycles32()) < (int32_t)sdr_us_to_cycles(1500)) {
			late++;
			goto next;
		}
		uint32_t t0 = sdr_cycles32();
		rc = esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, (uint32_t)mhz);
		uint32_t t1 = sdr_cycles32();
		if (rc != 0 && rc != -ERANGE) {
			errs++;
			goto next;
		}
		if (fn == 8) {
			const size_t counts_qt[3] = {s_qt_n, TX_PAD, TX_PAD};
			stage(s_qt, s_qt_n);
			rc = esp_sdr_tx_fire_frame(counts_qt, target);
		} else {
			stage(s_nt, s_nt_n);
			rc = esp_sdr_tx_fire_frame(counts_nt, target);
		}
		const uint32_t t2 = sdr_cycles32();
		esp_sdr_tx_loop_end_on((uint32_t)mhz);
		const uint32_t t3 = sdr_cycles32();
		if (rc == -ETIME) late++;
		else if (rc) errs++;
		else sent++;
		if (t1 - t0 > max_begin) max_begin = t1 - t0;
		if (t3 - t2 > max_end) max_end = t3 - t2;
	next:
		if (fn == 15) {
			/* next multiframe: its Qt, made now, well before frame 8 */
			mf++;
			dect_afield_make(a, DECT_TA_QT, DECT_BA_NONE, qt_tail(c, mf));
			s_qt_n = make_wave(a, s_qt);
		}
		if (f % 100 == 99)
			P("beacon: %lus sent %lu late %lu err %lu (rc %d), session open max %lu us, close max %lu us\n",
			  (unsigned long)(f + 1) / 100, (unsigned long)sent, (unsigned long)late, (unsigned long)errs, rc,
			  (unsigned long)sdr_cycles_to_us(max_begin), (unsigned long)sdr_cycles_to_us(max_end));
	}
	esp_sdr_fastlock_enable(0);
	P("beacon: done, %lu frames sent, %lu late, %lu errors\n", (unsigned long)sent, (unsigned long)late,
	  (unsigned long)errs);
	return 0;
}
