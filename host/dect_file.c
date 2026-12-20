/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Decode DECT packets from a HackRF capture (hackrf_transfer -r: int8 I/Q interleaved).
 * usage: dect_file <file.iq> <fs_hz> <if_hz> [scale] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dect_phy.h"

#define CHUNK 46080u
#define OVERLAP 8000u

int main(int argc, char **argv)
{
	if (argc < 4) {
		fprintf(stderr, "usage: %s file.iq fs if_hz [scale]\n", argv[0]);
		return 2;
	}
	FILE *f = fopen(argv[1], "rb");
	if (!f) return perror(argv[1]), 1;
	const double fs = atof(argv[2]), ifhz = atof(argv[3]);
	const int scale = argc > 4 ? atoi(argv[4]) : 4;
	static uint32_t words[CHUNK];
	static int8_t raw[2 * CHUNK];
	void *work = malloc(dect_rx_work_bytes(CHUNK));
	struct dect_pkt pk[32];
	uint64_t base = 0;
	uint32_t have = 0;
	int total = 0, good = 0;

	for (;;) {
		const size_t got = fread(raw + 2 * have, 2, CHUNK - have, f);
		for (uint32_t i = 0; i < got; i++) {
			int I = raw[2 * (have + i)] * scale, Q = raw[2 * (have + i) + 1] * scale;
			words[have + i] = dect_rx_word(I > 511 ? 511 : I < -512 ? -512 : I, Q > 511 ? 511 : Q < -512 ? -512 : Q);
		}
		const uint32_t n = have + (uint32_t)got;
		if (n < 2000) break;
		struct dect_seg seg = {words, n};
		for (int inv = 0; inv < 2; inv++) {
			struct dect_rx_cfg cfg = {.fs = fs, .if_hz = inv ? -ifhz : ifhz, .corr_min = 0.7f,
						  .z_field = getenv("DECT_SHOW_B") != NULL,
						  .decim = getenv("DECT_DECIM") ? atoi(getenv("DECT_DECIM")) : 0};
			const int np = dect_rx_process(&cfg, &seg, 1, work, pk, 32);
			int ok = 0;
			for (int i = 0; i < np; i++) {
				/* starting in the overlap: the next chunk decodes it (from its start) */
				if (got && pk[i].pos >= n - OVERLAP) continue;
				total++;
				char buf[160];
				dect_afield_describe(pk[i].a, buf, sizeof(buf));
				const double t_us = (double)(base + pk[i].pos) / fs * 1e6;
				printf("%10.1fus ph %7.1f %s%s %5.1fdB cfo%+6.1fk c%.2f %s %s %s\n", t_us,
				       t_us - 10000.0 * (long)(t_us / 10000.0), pk[i].fp ? "FP" : "PP", pk[i].a_crc_ok ? "  " : " x",
				       pk[i].power_db, pk[i].cfo_hz / 1e3, pk[i].corr, inv ? "mirr" : "    ",
				       pk[i].has_b ? (dect_xcrc_ok(pk[i].b) ? "+B" : "+b") : "  ", pk[i].a_crc_ok ? buf : "");
				if (pk[i].has_b && getenv("DECT_SHOW_B")) {
					printf("            B:");
					for (int j = 0; j < 41; j++) printf("%02x", pk[i].b[j]);
					printf("\n");
				}
				if (!pk[i].a_crc_ok) {
					printf("            raw A:");
					for (int b = 0; b < 8; b++) printf(" %02x", pk[i].a[b]);
					printf("  (crc want %04x)\n", dect_rcrc(pk[i].a));
				}
				good += pk[i].a_crc_ok;
				ok += pk[i].a_crc_ok;
			}
			if (ok) break;
		}
		if (!got) break;
		memmove(words, words + n - OVERLAP, OVERLAP * 4);
		base += n - OVERLAP;
		have = OVERLAP;
	}
	fprintf(stderr, "%d packets, %d CRC ok\n", total, good);
	return 0;
}
