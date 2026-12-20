/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef BEACON_H_
#define BEACON_H_
#include <stdbool.h>
#include <stdint.h>

struct beacon_cfg {
	uint64_t rfpi;
	int carrier;
	uint32_t carrier_khz;
	int slot;          /* 0..11 */
	int seconds;
	int tx_gain;       /* esp_sdr power step, 0 = weakest */
	bool open;         /* advertise "access rights requests supported" (registration mode) */
};

#include <stddef.h>
size_t beacon_scratch_bytes(void);
int beacon_run(const struct beacon_cfg *c, void *scratch, size_t scratch_len);
#endif
