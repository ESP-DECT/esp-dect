/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef G726_H_
#define G726_H_
#include <stdint.h>

struct g726 {
	int yl, yu, dms, dml, ap;
	int a[2], b[6], pk[2], dq[6], sr[2], td;
};

unsigned g726_state_size(void); /* for bindings (dect_bridge.py) */
void g726_init(struct g726 *s);
int g726_encode(struct g726 *s, int pcm16);   /* returns the 4-bit codeword */
int g726_decode(struct g726 *s, int code);    /* returns 16-bit PCM */
/* n samples (even) <-> n/2 octets, first codeword in the high nibble */
void g726_encode_frame(struct g726 *s, const int16_t *pcm, unsigned n, uint8_t *out);
void g726_decode_frame(struct g726 *s, const uint8_t *in, unsigned n, int16_t *pcm);
#endif
