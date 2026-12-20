/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* M5Stack Cardputer ADV: ST7789V2 (135x240, used landscape) on SPI3 and the TCA8418 keyboard on I2C.
 * Wiring as in M5GFX/M5Unified: LCD SCLK 36, MOSI 35, DC 34, CS 37, RST 33, backlight 38;
 * keyboard SDA 8, SCL 9, INT 11 (low while an event is pending), address 0x34. */
#include "cardputer_ui.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "font5x7.h"

#define PIN_SCLK 36
#define PIN_MOSI 35
#define PIN_DC 34
#define PIN_CS 37
#define PIN_RST 33
#define PIN_BL 38
#define PIN_SDA 8
#define PIN_SCL 9
#define PIN_KINT 11
#define KB_ADDR 0x34

/* landscape: rows and columns exchanged; the 135x240 glass sits at (52, 40) of the controller's 240x320 */
#define X_OFF 40
#define Y_OFF 53
#define MAX_SCALE 4
#define LINE_BYTES (UI_W * 8 * MAX_SCALE * 2)

static spi_device_handle_t s_lcd;
static i2c_master_dev_handle_t s_kb;
static i2c_master_bus_handle_t s_bus;
static uint16_t *s_buf;
static bool s_up;
static uint8_t s_madctl = 0x60; /* MV|MX */
static bool s_shift;

static void lcd_cmd(uint8_t c, const uint8_t *d, size_t n)
{
	spi_transaction_t t = {.length = 8, .tx_buffer = &c};
	gpio_set_level(PIN_DC, 0);
	spi_device_polling_transmit(s_lcd, &t);
	if (!n) return;
	gpio_set_level(PIN_DC, 1);
	spi_transaction_t u = {.length = 8 * n, .tx_buffer = d};
	spi_device_polling_transmit(s_lcd, &u);
}

static void lcd_window(int x0, int y0, int x1, int y1)
{
	const uint8_t ca[4] = {x0 >> 8, x0 & 0xff, x1 >> 8, x1 & 0xff};
	const uint8_t ra[4] = {y0 >> 8, y0 & 0xff, y1 >> 8, y1 & 0xff};
	lcd_cmd(0x2a, ca, 4);
	lcd_cmd(0x2b, ra, 4);
	lcd_cmd(0x2c, NULL, 0);
}

static void lcd_data(const void *d, size_t n)
{
	gpio_set_level(PIN_DC, 1);
	const uint8_t *p = d;
	while (n) {
		const size_t k = n > LINE_BYTES ? LINE_BYTES : n;
		spi_transaction_t t = {.length = 8 * k, .tx_buffer = p};
		spi_device_polling_transmit(s_lcd, &t);
		p += k;
		n -= k;
	}
}

/* the whole controller memory, so a wrong guess of the offset leaves no noise at the edge */
static void lcd_clear_all(void)
{
	for (size_t i = 0; i < LINE_BYTES / 2; i++) s_buf[i] = 0;
	lcd_window(0, 0, 319, 239);
	for (size_t left = 320 * 240 * 2; left;) {
		const size_t k = left > LINE_BYTES ? LINE_BYTES : left;
		lcd_data(s_buf, k);
		left -= k;
	}
}

void ui_flip(void)
{
	if (!s_up) return;
	s_madctl ^= 0xc0; /* MV|MX <-> MV|MY: turned by 180 degrees */
	lcd_cmd(0x36, &s_madctl, 1);
	lcd_clear_all();
}

static int kb_w(uint8_t r, uint8_t v)
{
	const uint8_t b[2] = {r, v};
	return i2c_master_transmit(s_kb, b, 2, 20);
}

static int kb_r(uint8_t r)
{
	uint8_t v;
	if (i2c_master_transmit_receive(s_kb, &r, 1, &v, 1, 20) != ESP_OK) return -1;
	return v;
}

bool ui_init(void)
{
	if (s_up) return true;
	i2c_master_bus_config_t bc = {.i2c_port = 0, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
				      .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
				      .flags.enable_internal_pullup = true};
	i2c_master_bus_handle_t bus;
	if (i2c_new_master_bus(&bc, &bus) != ESP_OK) return false;
	if (i2c_master_probe(bus, KB_ADDR, 30) != ESP_OK) {
		i2c_del_master_bus(bus);
		return false; /* not a Cardputer ADV */
	}
	i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = KB_ADDR, .scl_speed_hz = 400000};
	if (i2c_master_bus_add_device(bus, &dc, &s_kb) != ESP_OK) return false;
	s_bus = bus;
	/* keypad matrix: rows 0-6, columns 0-7; key events raise INT */
	kb_w(0x1d, 0x7f);
	kb_w(0x1e, 0xff);
	kb_w(0x1f, 0x00);
	kb_w(0x01, 0x01);
	while (kb_r(0x04) > 0) {
	}
	kb_w(0x02, 0x1f);
	gpio_config_t ki = {.pin_bit_mask = 1ull << PIN_KINT, .mode = GPIO_MODE_INPUT, .pull_up_en = 1};
	gpio_config(&ki);

	s_buf = heap_caps_malloc(LINE_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
	if (!s_buf) return false;
	gpio_config_t o = {.pin_bit_mask = 1ull << PIN_DC | 1ull << PIN_RST | 1ull << PIN_BL, .mode = GPIO_MODE_OUTPUT};
	gpio_config(&o);
	gpio_set_level(PIN_BL, 0);
	spi_bus_config_t sb = {.mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCLK, .quadwp_io_num = -1,
			       .quadhd_io_num = -1, .max_transfer_sz = LINE_BYTES};
	if (spi_bus_initialize(SPI3_HOST, &sb, SPI_DMA_CH_AUTO) != ESP_OK) return false;
	spi_device_interface_config_t di = {.clock_speed_hz = 40000000, .mode = 0, .spics_io_num = PIN_CS, .queue_size = 2};
	if (spi_bus_add_device(SPI3_HOST, &di, &s_lcd) != ESP_OK) return false;
	gpio_set_level(PIN_RST, 0);
	vTaskDelay(pdMS_TO_TICKS(10));
	gpio_set_level(PIN_RST, 1);
	vTaskDelay(pdMS_TO_TICKS(120));
	lcd_cmd(0x11, NULL, 0); /* sleep out */
	vTaskDelay(pdMS_TO_TICKS(120));
	const uint8_t px = 0x55; /* 16 bits a pixel */
	lcd_cmd(0x3a, &px, 1);
	lcd_cmd(0x36, &s_madctl, 1);
	lcd_cmd(0x21, NULL, 0); /* inverted, as this glass needs */
	lcd_cmd(0x13, NULL, 0);
	lcd_clear_all();
	lcd_cmd(0x29, NULL, 0);
	gpio_set_level(PIN_BL, 1);
	s_up = true;
	return true;
}

void ui_fill(int y, int h, uint16_t color)
{
	if (!s_up || h <= 0) return;
	const uint16_t c = (uint16_t)(color >> 8 | color << 8);
	while (h > 0) {
		const int n = h > 8 * MAX_SCALE ? 8 * MAX_SCALE : h;
		for (int i = 0; i < UI_W * n; i++) s_buf[i] = c;
		lcd_window(X_OFF, Y_OFF + y, X_OFF + UI_W - 1, Y_OFF + y + n - 1);
		lcd_data(s_buf, (size_t)UI_W * n * 2);
		y += n;
		h -= n;
	}
}

void ui_text(int y, int scale, uint16_t fg, uint16_t bg, const char *s)
{
	if (!s_up) return;
	if (scale < 1) scale = 1;
	if (scale > MAX_SCALE) scale = MAX_SCALE;
	const int h = 8 * scale;
	if (y < 0 || y + h > UI_H) return;
	const uint16_t f = (uint16_t)(fg >> 8 | fg << 8), b = (uint16_t)(bg >> 8 | bg << 8);
	for (int i = 0; i < UI_W * h; i++) s_buf[i] = b;
	int x = 2;
	for (; *s && x + 5 * scale <= UI_W; s++, x += 6 * scale) {
		const unsigned ch = (unsigned char)*s;
		const uint8_t *g = font5x7[(ch >= 32 && ch < 127 ? ch : '?') - 32];
		for (int cx = 0; cx < 5; cx++)
			for (int cy = 0; cy < 8; cy++)
				if (g[cx] >> cy & 1)
					for (int dy = 0; dy < scale; dy++)
						for (int dx = 0; dx < scale; dx++)
							s_buf[(cy * scale + dy) * UI_W + x + cx * scale + dx] = f;
	}
	lcd_window(X_OFF, Y_OFF + y, X_OFF + UI_W - 1, Y_OFF + y + h - 1);
	lcd_data(s_buf, (size_t)UI_W * h * 2);
}

/* M5Cardputer's layout: 4 rows of 14 keys */
#define K_FN 1
#define K_SH 2
#define K_NONE 3
static const char keymap[4][14] = {
	{27, '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-', '=', '\b'},
	{'\t', 'q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p', '[', ']', '\\'},
	{K_FN, K_SH, 'a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l', ';', '\'', '\n'},
	{K_NONE, K_NONE, K_NONE, 'z', 'x', 'c', 'v', 'b', 'n', 'm', ',', '.', '/', ' '},
};

int ui_key(void)
{
	if (!s_up || gpio_get_level(PIN_KINT)) return 0;
	for (;;) {
		const int ev = kb_r(0x04);
		if (ev <= 0) {
			kb_w(0x02, 0x1f);
			return 0;
		}
		const int code = (ev & 0x7f) - 1, row = code / 10, col = code % 10;
		const int r = col % 4, c = row * 2 + (col > 3);
		if (r > 3 || c > 13) continue;
		const char k = keymap[r][c];
		if (k == K_SH) {
			s_shift = ev & 0x80;
			continue;
		}
		if (!(ev & 0x80) || k == K_FN || k == K_NONE) continue;
		if (s_shift && k == '8') return '*';
		if (s_shift && k == '3') return '#';
		return k;
	}
}

void *ui_i2c_bus(void) { return s_bus; }
