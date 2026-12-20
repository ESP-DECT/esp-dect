/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef FP_MAC_H_
#define FP_MAC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct fp_cfg {
	uint64_t rfpi;
	int carrier;
	uint32_t carrier_khz;
	int seconds;
	int tx_gain;
	bool open;
	bool test;         /* start in bearer mode with a fake PP (bench check of the bearer TX) */
	int slot_now;      /* FP slot currently carrying our transmissions (for Qt SSI) */
	bool test_rev;     /* with test: the fake bearer is in the reverse half (PP slot 3, us in slot 15) */
	bool no_key_alloc; /* accept registrations without DSAA key allocation */
	char pin[9];       /* authentication code for key allocation */
	bool host_link;    /* U-plane and call events over the console (hlink.h) instead of the test tone */
	int audio_mode;    /* test tone codeword order in the B-field: bit 0 nibble swap, bit 1 LSB first */
	/* out: the last registration of this run */
	bool reg_ok;
	uint8_t ipui[8], ipui_len, uak[16];
};

int fp_run(struct fp_cfg *c, void *scratch, size_t scratch_len);
#endif
