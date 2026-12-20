/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Cardputer ADV voice: ES8311 at 0x18 on the internal I2C bus (SDA 8, SCL 9), I2S port 1 with BCLK 41, WS 43,
 * DOUT 42 (speaker), DIN 46 (mic), no MCLK line (the codec makes MCLK = 8 * BCLK). Register values as M5Unified's
 * Cardputer ADV speaker and microphone setup, both at once. 8 kHz, 16-bit stereo slots (BCLK 256 kHz). */
#include "cardputer_audio.h"

#include <string.h>

#include "cardputer_ui.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "g726.h"

#define ES_ADDR 0x18
#define N_SMP 80 /* one DECT frame: 10 ms at 8 kHz */
#define RING 8   /* frames */
#define PREFILL 2
#define MIC_SHIFT 0 /* extra gain in software, on top of the PGA */

static i2c_master_dev_handle_t s_es;
static i2s_chan_handle_t s_tx, s_rx;
static TaskHandle_t s_task;
static volatile bool s_run;

/* single producer, single consumer, across the two cores */
struct ring {
	uint8_t f[RING][AU_FRAME];
	volatile unsigned w, r;
};
static struct ring s_dn, s_upr;
static unsigned n_play, n_under, n_sent;
static int mic_peak;
static int64_t mic_e, mic_n;

static bool ring_put(struct ring *q, const uint8_t *g)
{
	const unsigned w = q->w;
	if (w - __atomic_load_n(&q->r, __ATOMIC_ACQUIRE) >= RING) return false;
	memcpy(q->f[w % RING], g, AU_FRAME);
	__atomic_store_n(&q->w, w + 1, __ATOMIC_RELEASE);
	return true;
}

static bool ring_get(struct ring *q, uint8_t *g)
{
	const unsigned r = q->r;
	if (__atomic_load_n(&q->w, __ATOMIC_ACQUIRE) == r) return false;
	memcpy(g, q->f[r % RING], AU_FRAME);
	__atomic_store_n(&q->r, r + 1, __ATOMIC_RELEASE);
	return true;
}

static unsigned ring_n(const struct ring *q) { return __atomic_load_n(&q->w, __ATOMIC_ACQUIRE) - q->r; }

void au_down(const uint8_t g[AU_FRAME])
{
	if (!s_run) return;
	if (!ring_put(&s_dn, g)) {
		/* the base's clock runs a little faster than ours: drop the oldest */
		uint8_t x[AU_FRAME];
		ring_get(&s_dn, x);
		ring_put(&s_dn, g);
	}
}

bool au_up(uint8_t g[AU_FRAME]) { return s_run && ring_get(&s_upr, g); }

void au_stats(unsigned *played, unsigned *underruns, unsigned *sent, int *peak, int *rms)
{
	*played = n_play;
	*underruns = n_under;
	*sent = n_sent;
	*peak = mic_peak;
	*rms = 0;
	if (mic_n) {
		int64_t m = mic_e / mic_n, r = 0;
		while ((r + 1) * (r + 1) <= m) r++;
		*rms = (int)r;
	}
}

static int es_w(uint8_t r, uint8_t v)
{
	const uint8_t b[2] = {r, v};
	return i2c_master_transmit(s_es, b, 2, 20);
}

static void task(void *arg)
{
	(void)arg;
	static int16_t st[2 * N_SMP], pcm[N_SMP];
	static struct g726 enc, dec;
	uint8_t g[AU_FRAME];
	g726_init(&enc);
	g726_init(&dec);
	bool playing = false;
	while (s_run) {
		size_t got = 0;
		if (i2s_channel_read(s_rx, st, sizeof st, &got, pdMS_TO_TICKS(100)) != ESP_OK || got != sizeof st) continue;
		/* mic: the louder of the two slots (the codec puts the ADC in one of them) */
		int64_t e0 = 0, e1 = 0;
		for (int i = 0; i < N_SMP; i++) e0 += (int)st[2 * i] * st[2 * i], e1 += (int)st[2 * i + 1] * st[2 * i + 1];
		const int ch = e1 > e0;
		for (int i = 0; i < N_SMP; i++) {
			int v = st[2 * i + ch] * (1 << MIC_SHIFT);
			if (v > 32767) v = 32767;
			if (v < -32768) v = -32768;
			pcm[i] = (int16_t)v;
			if (v > mic_peak) mic_peak = v;
			mic_e += (int64_t)v * v;
			mic_n++;
		}
		g726_encode_frame(&enc, pcm, N_SMP, g);
		if (ring_put(&s_upr, g)) n_sent++;
		/* speaker: the base's frames once a few are queued, silence while none */
		if (!playing && ring_n(&s_dn) >= PREFILL) playing = true;
		if (playing && ring_get(&s_dn, g)) {
			g726_decode_frame(&dec, g, N_SMP, pcm);
			n_play++;
		} else {
			if (playing) n_under++;
			playing = false;
			memset(pcm, 0, sizeof pcm);
		}
		for (int i = 0; i < N_SMP; i++) st[2 * i] = st[2 * i + 1] = pcm[i];
		size_t put;
		i2s_channel_write(s_tx, st, sizeof st, &put, pdMS_TO_TICKS(100));
	}
	i2s_channel_disable(s_tx);
	i2s_channel_disable(s_rx);
	i2s_del_channel(s_tx);
	i2s_del_channel(s_rx);
	s_tx = s_rx = NULL;
	es_w(0x0d, 0xfc); /* analog off */
	es_w(0x00, 0x00);
	s_task = NULL;
	vTaskDelete(NULL);
}

bool au_start(void)
{
	if (s_task) return true;
	i2c_master_bus_handle_t bus = ui_i2c_bus();
	if (!bus) return false;
	if (!s_es) {
		i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = ES_ADDR,
					  .scl_speed_hz = 400000};
		if (i2c_master_bus_add_device(bus, &dc, &s_es) != ESP_OK) return false;
	}
	i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
	cc.dma_desc_num = 4;
	cc.dma_frame_num = N_SMP;
	cc.auto_clear = true;
	if (i2s_new_channel(&cc, &s_tx, &s_rx) != ESP_OK) return false;
	i2s_std_config_t sc = {
		.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(8000),
		.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
		.gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = 41, .ws = 43, .dout = 42, .din = 46},
	};
	if (i2s_channel_init_std_mode(s_tx, &sc) != ESP_OK || i2s_channel_init_std_mode(s_rx, &sc) != ESP_OK) {
		i2s_del_channel(s_tx);
		i2s_del_channel(s_rx);
		return false;
	}
	i2s_channel_enable(s_tx);
	i2s_channel_enable(s_rx);
	/* BCLK runs: now the codec, whose MCLK comes from it */
	static const uint8_t init[][2] = {
		{0x00, 0x80}, /* reset off, power on */
		{0x01, 0xbf}, /* MCLK from BCLK, all ADC and DAC clocks on */
		{0x02, 0x18}, /* MCLK = 8 * BCLK */
		{0x0d, 0x01}, /* analog on */
		{0x0e, 0x02}, /* PGA and ADC modulator on */
		{0x12, 0x00}, /* DAC on */
		{0x13, 0x10}, /* headphone/line driver on */
		{0x14, 0x14}, /* mic 1, PGA +12 dB */
		{0x17, 0xbf}, /* ADC volume 0 dB */
		{0x1c, 0x6a}, /* ADC: no equalizer, digital DC removal */
		{0x32, 0xbf}, /* DAC volume 0 dB */
		{0x37, 0x08}, /* DAC: no equalizer */
	};
	for (unsigned i = 0; i < sizeof init / sizeof init[0]; i++)
		if (es_w(init[i][0], init[i][1]) != ESP_OK) {
			i2s_channel_disable(s_tx);
			i2s_channel_disable(s_rx);
			i2s_del_channel(s_tx);
			i2s_del_channel(s_rx);
			return false;
		}
	s_dn.w = s_dn.r = s_upr.w = s_upr.r = 0;
	n_play = n_under = n_sent = 0;
	mic_peak = 0;
	mic_e = mic_n = 0;
	s_run = true;
	if (xTaskCreatePinnedToCore(task, "audio", 4096, NULL, 4, &s_task, 0) != pdPASS) {
		s_run = false;
		return false;
	}
	return true;
}

void au_stop(void)
{
	if (!s_task) return;
	s_run = false;
	for (int i = 0; i < 30 && s_task; i++) vTaskDelay(pdMS_TO_TICKS(10));
}
