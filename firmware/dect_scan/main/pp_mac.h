/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A DECT handset (PP/PT) on the ESP32-S3 radio: lock to a base, register (DSAA key allocation), location
 * registration, an outgoing call with keypad digits. GAP basics only, no ciphering. */
#ifndef PP_MAC_H_
#define PP_MAC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct pt_cfg {
	int carrier;
	uint32_t carrier_khz;
	int seconds;
	int tx_gain;
	char pin[9];          /* for a registration */
	bool reg;             /* register first (access rights with key allocation) */
	char call[24];        /* number to call after locating ("" none) */
	int call_s;           /* how long the call stays up */
	uint8_t ipui[5];      /* IPUI type N: PUT 0 + IPEI 36 bits, as in <<PORTABLE-IDENTITY>> after its 2 octets */
	/* in/out: the subscription */
	bool have_uak;
	uint8_t uak[16];
	uint64_t rfpi;        /* in: the base to use (0: the first one heard); out: the base we locked to */
	bool reg_ok;          /* out: a registration in this run gave a new UAK */
};

int pt_run(struct pt_cfg *c, void *scratch, size_t scratch_len);
#endif
