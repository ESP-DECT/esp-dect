/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A DECT handset (PP/PT) on the ESP32-S3 radio: lock to a base, register (DSAA key allocation), location
 * registration, an outgoing call with keypad digits. GAP basics only, no ciphering. */
#ifndef PP_MAC_H_
#define PP_MAC_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum pt_state { PT_NONE, PT_AR_SENT, PT_AUTH_SENT, PT_REGISTERED, PT_LOC_SENT, PT_LOCATED, PT_SETUP_SENT, PT_CALL,
		PT_REL_SENT, PT_DONE };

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
	int max_state;        /* out: the furthest enum pt_state reached */
	/* optional, once a frame after our slot (keep it short): the state, whether a bearer is up and the call's
	 * seconds; true asks to hang up */
	bool (*ui)(int state, bool bearer, unsigned call_s);
	/* optional voice, called from the radio loop (must not block): the base's B-field of each frame of a call
	 * (G.726, 40 octets) and ours (false: send the test tone) */
	void (*voice_down)(const uint8_t g[40]);
	bool (*voice_up)(uint8_t g[40]);
};

int pt_run(struct pt_cfg *c, void *scratch, size_t scratch_len);
#endif
