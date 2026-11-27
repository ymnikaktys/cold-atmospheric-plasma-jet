// bsp_oled.h
// Bare-metal SSD1306 128x64 over SPI2 (5.31 MHz TX-only), 5x7 font & zero-printf formatters
// Author: kaktys

#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

#define OLED_W          128
#define OLED_H          64
#define OLED_FLIP_180   0   // set 1 if OLED is mounted upside down

void bsp_oled_init(void);
void oled_clear(void);
void oled_flush(void);

// Drawing primitives
void oled_pixel(int16_t x, int16_t y, bool on);
void oled_hline(int16_t x, int16_t y, int16_t w, bool on);
void oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void oled_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void oled_puts(int16_t x, int16_t y, const char *s, uint8_t scale);

// Lightweight integer formatters (no stdlib printf/snprintf)
void oled_fmt_mv(char *buf, uint32_t mv);                        // e.g. "8.32V"
void oled_fmt_u32(char *buf, uint32_t val, uint8_t min_digits);  // e.g. "0042" or "150"
void oled_fmt_i32(char *buf, int32_t val, bool force_plus);      // e.g. "+12", "-3", "+0"

#endif // BSP_OLED_H
