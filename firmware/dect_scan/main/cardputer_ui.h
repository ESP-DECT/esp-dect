/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* M5Stack Cardputer ADV: the ST7789 screen (240x135) and the TCA8418 keyboard, for the handset's dialer. */
#ifndef CARDPUTER_UI_H_
#define CARDPUTER_UI_H_
#include <stdbool.h>
#include <stdint.h>

#define UI_W 240
#define UI_H 135
#define UI_RGB(r, g, b) ((uint16_t)(((r) & 0xf8) << 8 | ((g) & 0xfc) << 3 | (b) >> 3))

/* false if this board has no Cardputer ADV keyboard (nothing at 0x34) */
bool ui_init(void);
void ui_fill(int y, int h, uint16_t color);
/* One line of text (5x7 font, scale 1-4) at y, cleared to the screen's width; about 1-2 ms. */
void ui_text(int y, int scale, uint16_t fg, uint16_t bg, const char *s);
/* The next key: '0'-'9', 'a'-'z', '*', '#', '\b' backspace, '\n' enter, 27 for the ` (esc) key; 0 none.
 * Only touches the I2C bus when the keyboard's interrupt line says there is an event. */
int ui_key(void);
/* turn the picture by 180 degrees */
void ui_flip(void);
/* the internal I2C bus (an i2c_master_bus_handle_t; NULL before ui_init), shared with the audio codec */
void *ui_i2c_bus(void);
#endif
