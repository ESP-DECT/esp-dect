/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* G.726 32 kbit/s ADPCM (ITU-T G.726 / G.721), linear 16-bit PCM in and out, written from the recommendation's
 * block descriptions (adaptive quantizer, inverse quantizer, scale factor adaptation, adaptation speed control,
 * adaptive predictor, tone and transition detector). Packing for DECT: two codewords per octet, first in time in
 * the high nibble, MSB first. */
#include <stdlib.h>
#include <string.h>

#include "g726.h"

/* -0 in the 16-bit floating point format (sign set, exponent 0, mantissa 0x20); kept negative in an int */
#define NEG_ZERO (-0x3e0)

static const short power2[15] = {1, 2, 4, 8, 0x10, 0x20, 0x40, 0x80, 0x100, 0x200, 0x400, 0x800, 0x1000, 0x2000, 0x4000};

/* index of the first table entry greater than val */
static int quan(int val, const short *table, int size)
{
	int i;
	for (i = 0; i < size; i++)
		if (val < table[i]) break;
	return i;
}

/* product of a predictor coefficient and a floating point (4-bit exponent, 6-bit mantissa) signal */
static int fmult(int an, int srn)
{
	const int anmag = an > 0 ? an : ((-an) & 0x1fff);
	const int anexp = quan(anmag, power2, 15) - 6;
	const int anmant = anmag == 0 ? 32 : anexp >= 0 ? anmag >> anexp : anmag << -anexp;
	const int wanexp = anexp + ((srn >> 6) & 0xf) - 13;
	const int wanmant = (anmant * (srn & 077) + 0x30) >> 4;
	const int r = wanexp >= 0 ? ((wanmant << wanexp) & 0x7fff) : (wanmant >> -wanexp);
	return (an ^ srn) < 0 ? -r : r;
}

void g726_init(struct g726 *s)
{
	memset(s, 0, sizeof(*s));
	s->yl = 34816;
	s->yu = 544;
	for (int i = 0; i < 6; i++) s->dq[i] = 32;
	s->sr[0] = s->sr[1] = 32;
}

static int predictor_zero(const struct g726 *s)
{
	int sezi = fmult(s->b[0] >> 2, s->dq[0]);
	for (int i = 1; i < 6; i++) sezi += fmult(s->b[i] >> 2, s->dq[i]);
	return sezi;
}

static int predictor_pole(const struct g726 *s) { return fmult(s->a[1] >> 2, s->sr[1]) + fmult(s->a[0] >> 2, s->sr[0]); }

/* mix of the unlocked (yu) and locked (yl) scale factors, rounded once at the yl precision */
static int step_size(const struct g726 *s)
{
	const int al = s->ap >= 256 ? 64 : s->ap >> 2;
	return (s->yl + (s->yu - (s->yl >> 6)) * al) >> 6;
}

static const short qtab[7] = {-124, 80, 178, 246, 300, 349, 400};
static const short dqlntab[16] = {-2048, 4, 135, 213, 273, 323, 373, 425, 425, 373, 323, 273, 213, 135, 4, -2048};
static const short witab[16] = {-12, 18, 41, 64, 112, 198, 355, 1122, 1122, 355, 198, 112, 64, 41, 18, -12};
static const short fitab[16] = {0, 0, 0, 0x200, 0x200, 0x200, 0x600, 0xe00, 0xe00, 0x600, 0x200, 0x200, 0x200, 0, 0, 0};

static int quantize(int d, int y)
{
	const int dqm = abs(d);
	const int exp = quan(dqm >> 1, power2, 15);
	const int mant = ((dqm << 7) >> exp) & 0x7f;
	const int dl = (exp << 7) + mant;
	const int dln = dl - (y >> 2);
	const int i = quan(dln, qtab, 7);
	if (d < 0) return 15 - i;
	if (i == 0) return 15;
	return i;
}

static int reconstruct(int sign, int dqln, int y)
{
	const int dql = dqln + (y >> 2);
	if (dql < 0) return sign ? -0x8000 : 0;
	const int dex = (dql >> 7) & 15, dqt = 128 + (dql & 127);
	const int dq = (dqt << 7) >> (14 - dex);
	return sign ? dq - 0x8000 : dq;
}

static void update(struct g726 *s, int y, int wi, int fi, int dq, int sr, int dqsez)
{
	const int pk0 = dqsez < 0 ? 1 : 0;
	int mag = dq & 0x7fff;
	/* transition detector */
	const int ylint = s->yl >> 15, ylfrac = (s->yl >> 10) & 0x1f;
	const int thr1 = (32 + ylfrac) << ylint;
	const int thr2 = ylint > 9 ? 31 << 10 : thr1;
	const int dqthr = (3 * thr2) >> 2;
	const int tr = s->td != 0 && mag > dqthr;
	/* quantizer scale factor adaptation */
	s->yu = y + ((wi - y) >> 5);
	if (s->yu < 544) s->yu = 544;
	else if (s->yu > 5120) s->yu = 5120;
	s->yl += s->yu + ((-s->yl) >> 6);
	/* adaptive predictor */
	int a2p = 0;
	if (tr) {
		s->a[0] = s->a[1] = 0;
		for (int i = 0; i < 6; i++) s->b[i] = 0;
	} else {
		const int pks1 = pk0 ^ s->pk[0];
		a2p = s->a[1] - (s->a[1] >> 7);
		if (dqsez != 0) {
			const int fa1 = pks1 ? s->a[0] : -s->a[0];
			if (fa1 < -8191) a2p -= 0x100;
			else if (fa1 > 8191) a2p += 0xff;
			else a2p += fa1 >> 5;
			if (pk0 ^ s->pk[1]) {
				if (a2p <= -12160) a2p = -12288;
				else if (a2p >= 12416) a2p = 12288;
				else a2p -= 0x80;
			} else if (a2p <= -12416) a2p = -12288;
			else if (a2p >= 12160) a2p = 12288;
			else a2p += 0x80;
		}
		s->a[1] = a2p;
		s->a[0] -= s->a[0] >> 8;
		if (dqsez != 0) s->a[0] += pks1 == 0 ? 192 : -192;
		const int a1ul = 15360 - a2p;
		if (s->a[0] < -a1ul) s->a[0] = -a1ul;
		else if (s->a[0] > a1ul) s->a[0] = a1ul;
		for (int i = 0; i < 6; i++) {
			s->b[i] -= s->b[i] >> 8;
			if (dq & 0x7fff) s->b[i] += (dq ^ s->dq[i]) >= 0 ? 128 : -128;
		}
	}
	for (int i = 5; i > 0; i--) s->dq[i] = s->dq[i - 1];
	if (mag == 0) {
		s->dq[0] = dq >= 0 ? 0x20 : NEG_ZERO;
	} else {
		const int exp = quan(mag, power2, 15);
		s->dq[0] = dq >= 0 ? (exp << 6) + ((mag << 6) >> exp) : (exp << 6) + ((mag << 6) >> exp) - 0x400;
	}
	s->sr[1] = s->sr[0];
	if (sr == 0) {
		s->sr[0] = 0x20;
	} else if (sr > 0) {
		const int exp = quan(sr, power2, 15);
		s->sr[0] = (exp << 6) + ((sr << 6) >> exp);
	} else if (sr > -32768) {
		mag = -sr;
		const int exp = quan(mag, power2, 15);
		s->sr[0] = (exp << 6) + ((mag << 6) >> exp) - 0x400;
	} else {
		s->sr[0] = NEG_ZERO;
	}
	s->pk[1] = s->pk[0];
	s->pk[0] = pk0;
	/* tone detector */
	if (tr) s->td = 0;
	else s->td = a2p < -11776;
	/* adaptation speed control */
	s->dms += (fi - s->dms) >> 5;
	s->dml += ((fi << 2) - s->dml) >> 7;
	if (tr) s->ap = 256;
	else if (y < 1536) s->ap += (0x200 - s->ap) >> 4;
	else if (s->td) s->ap += (0x200 - s->ap) >> 4;
	else if (abs((s->dms << 2) - s->dml) >= (s->dml >> 3)) s->ap += (0x200 - s->ap) >> 4;
	else s->ap += (-s->ap) >> 4;
}

int g726_encode(struct g726 *s, int sl)
{
	sl /= 4; /* 14-bit range (truncating, as the reference does) */
	const int sezi = predictor_zero(s);
	const int sez = sezi >> 1;
	const int se = (sezi + predictor_pole(s)) >> 1;
	const int d = sl - se;
	const int y = step_size(s);
	const int i = quantize(d, y);
	const int dq = reconstruct(i & 8, dqlntab[i], y);
	const int sr = dq < 0 ? se - (dq & 0x3fff) : se + dq;
	const int dqsez = sr + sez - se;
	update(s, y, witab[i] << 5, fitab[i], dq, sr, dqsez);
	return i;
}

int g726_decode(struct g726 *s, int i)
{
	i &= 15;
	const int sezi = predictor_zero(s);
	const int sez = sezi >> 1;
	const int se = (sezi + predictor_pole(s)) >> 1;
	const int y = step_size(s);
	const int dq = reconstruct(i & 8, dqlntab[i], y);
	const int sr = dq < 0 ? se - (dq & 0x3fff) : se + dq;
	const int dqsez = sr - se + sez;
	update(s, y, witab[i] << 5, fitab[i], dq, sr, dqsez);
	int out = sr << 2;
	if (out > 32767) out = 32767;
	else if (out < -32768) out = -32768;
	return out;
}

void g726_encode_frame(struct g726 *s, const int16_t *pcm, unsigned n, uint8_t *out)
{
	for (unsigned k = 0; k < n; k += 2)
		out[k / 2] = (uint8_t)(g726_encode(s, pcm[k]) << 4 | g726_encode(s, pcm[k + 1]));
}

void g726_decode_frame(struct g726 *s, const uint8_t *in, unsigned n, int16_t *pcm)
{
	for (unsigned k = 0; k < n; k += 2) {
		pcm[k] = (int16_t)g726_decode(s, in[k / 2] >> 4);
		pcm[k + 1] = (int16_t)g726_decode(s, in[k / 2] & 15);
	}
}

unsigned g726_state_size(void) { return sizeof(struct g726); }
