/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Cardputer ADV voice: ES8311 codec (speaker and mic) on I2S, G.726 32 kbit/s frames of 10 ms (40 octets,
 * the B-field of one DECT frame, first codeword in the high nibble). Runs in its own task on core 0. */
#ifndef CARDPUTER_AUDIO_H_
#define CARDPUTER_AUDIO_H_
#include <stdbool.h>
#include <stdint.h>

#define AU_FRAME 40

bool au_start(void);   /* after ui_init; false if the codec does not answer */
void au_stop(void);
/* from the radio loop, never blocking: the base's frame to play, and our next mic frame (false: none yet) */
void au_down(const uint8_t g[AU_FRAME]);
bool au_up(uint8_t g[AU_FRAME]);
/* counters for the end of a call */
void au_stats(unsigned *played, unsigned *underruns, unsigned *sent, int *mic_peak, int *mic_rms);
#endif
