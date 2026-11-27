// bsp_oled.c
// SSD1306 SPI2 driver (PB12 CS, PB13 SCK, PB14 DC, PB15 MOSI, PC6 RST)
// Author: kaktys

#include "bsp_oled.h"
#include "bsp_clock.h"

#define SPI2_TIMEOUT    50000UL

static uint8_t s_fb[OLED_W * OLED_H / 8] __attribute__((aligned(4)));

// Contiguous 5x7 ASCII font: ' ' (0x20) through '_' (0x5F), 64 glyphs
static const uint8_t s_font5x7[64][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // '\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}  // '_'
};

static inline void oled_cs_low(void)  { GPIOB->BSRR = GPIO_BSRR_BR12; }
static inline void oled_cs_high(void) { GPIOB->BSRR = GPIO_BSRR_BS12; }
static inline void oled_dc_cmd(void)  { GPIOB->BSRR = GPIO_BSRR_BR14; }
static inline void oled_dc_data(void) { GPIOB->BSRR = GPIO_BSRR_BS14; }

static void spi2_write_byte(uint8_t b) {
    uint32_t t = SPI2_TIMEOUT;
    while (!(SPI2->SR & SPI_SR_TXE)) {
        if (--t == 0) return;
    }
    // 8-bit access is mandatory on STM32G4 (16-bit write pushes 2 bytes into FIFO)
    *(volatile uint8_t *)&SPI2->DR = b;
}

static void spi2_wait_idle(void) {
    uint32_t t = SPI2_TIMEOUT;
    while (SPI2->SR & (SPI_SR_FTLVL_Msk | SPI_SR_BSY)) {
        if (--t == 0) return;
    }
}

static void oled_send_cmds(const uint8_t *cmds, uint16_t len) {
    oled_dc_cmd();
    oled_cs_low();
    for (uint16_t i = 0; i < len; i++) {
        spi2_write_byte(cmds[i]);
    }
    spi2_wait_idle();
    oled_cs_high();
}

void bsp_oled_init(void) {
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN;
    __DSB();

    // Idle PB12 (CS) HIGH, PB14 (DC) LOW before enabling pins
    GPIOB->BSRR = GPIO_BSRR_BS12 | GPIO_BSRR_BR14;

    // PB12..PB15: Push-Pull, High Speed (10b), No-Pull
    GPIOB->OTYPER  &= ~(GPIO_OTYPER_OT12 | GPIO_OTYPER_OT13 | GPIO_OTYPER_OT14 | GPIO_OTYPER_OT15);
    GPIOB->PUPDR   &= ~((3UL << (12 * 2)) | (3UL << (13 * 2)) | (3UL << (14 * 2)) | (3UL << (15 * 2)));
    GPIOB->OSPEEDR  = (GPIOB->OSPEEDR & ~((3UL << (12 * 2)) | (3UL << (13 * 2)) |
                                          (3UL << (14 * 2)) | (3UL << (15 * 2)))) |
                      (2UL << (12 * 2)) | (2UL << (13 * 2)) |
                      (2UL << (14 * 2)) | (2UL << (15 * 2));

    // PB13 (SPI2_SCK) & PB15 (SPI2_MOSI) -> AF5
    uint32_t afr1 = GPIOB->AFR[1];
    afr1 &= ~((0xFUL << ((13 - 8) * 4)) | (0xFUL << ((15 - 8) * 4)));
    afr1 |=  (5UL << ((13 - 8) * 4)) | (5UL << ((15 - 8) * 4));
    GPIOB->AFR[1] = afr1;

    // PB12/PB14 = Output (01b), PB13/PB15 = AF (10b)
    uint32_t moder_b = GPIOB->MODER;
    moder_b &= ~((3UL << (12 * 2)) | (3UL << (13 * 2)) | (3UL << (14 * 2)) | (3UL << (15 * 2)));
    moder_b |=  (1UL << (12 * 2)) | (2UL << (13 * 2)) | (1UL << (14 * 2)) | (2UL << (15 * 2));
    GPIOB->MODER = moder_b;

    // PC6 (OLED_RST) is already Output LOW from bsp_gpio_emc_init(); enforce cleanly
    GPIOC->BSRR    = GPIO_BSRR_BR6;
    GPIOC->OTYPER  &= ~GPIO_OTYPER_OT6;
    GPIOC->OSPEEDR &= ~(3UL << (6 * 2));
    GPIOC->PUPDR   &= ~(3UL << (6 * 2));
    GPIOC->MODER    = (GPIOC->MODER & ~(3UL << (6 * 2))) | (1UL << (6 * 2));
    __DSB();

    // SPI2 Master, TX-only (BIDIMODE|BIDIOE avoids RX OVR), SSM|SSI, /32 = 5.3125 MHz
    SPI2->CR1 = 0;
    SPI2->CR2 = (7UL << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH; // 8-bit frame
    SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                SPI_CR1_BIDIMODE | SPI_CR1_BIDIOE | (4UL << SPI_CR1_BR_Pos);
    SPI2->CR1 |= SPI_CR1_SPE;
    __DSB();

    // Single hardware reset pulse on PC6 (stays HIGH permanently after this)
    delay_us(10000);
    GPIOC->BSRR = GPIO_BSRR_BS6;
    delay_us(10000);

    static const uint8_t init_seq[] = {
        0xAE,       // display off
        0xD5, 0x80, // clock divide ratio
        0xA8, 0x3F, // multiplex 1/64
        0xD3, 0x00, // display offset 0
        0x40,       // start line 0
        0x8D, 0x14, // charge pump ON
        0x20, 0x00, // horizontal addressing mode
#if (OLED_FLIP_180 == 1)
        0xA0,       // normal segment map
        0xC0,       // normal COM scan
#else
        0xA1,       // segment remap
        0xC8,       // COM scan dec
#endif
        0xDA, 0x12, // COM pins config
        0x81, 0xCF, // contrast
        0xD9, 0xF1, // pre-charge period
        0xDB, 0x40, // VCOMH deselect
        0xA4,       // output follows RAM
        0xA6,       // normal (non-inverted)
        0xAF        // display ON
    };

    oled_send_cmds(init_seq, (uint16_t)sizeof(init_seq));
    oled_clear();
    oled_flush();
}

void oled_clear(void) {
    uint32_t *p = (uint32_t *)s_fb;
    for (uint16_t i = 0; i < (sizeof(s_fb) / 4U); i++) {
        p[i] = 0;
    }
}

void oled_flush(void) {
    static const uint8_t win_cmd[] = { 0x21, 0x00, 0x7F, 0x22, 0x00, 0x07 };
    oled_send_cmds(win_cmd, (uint16_t)sizeof(win_cmd));

    oled_dc_data();
    oled_cs_low();
    for (uint16_t i = 0; i < sizeof(s_fb); i++) {
        spi2_write_byte(s_fb[i]);
    }
    spi2_wait_idle();
    oled_cs_high();
}

void oled_pixel(int16_t x, int16_t y, bool on) {
    if (x < 0 || x >= OLED_W || y < 0 || y >= OLED_H) return;
    uint16_t idx = (uint16_t)x + ((uint16_t)y >> 3) * OLED_W;
    uint8_t  bit = (uint8_t)(1U << (y & 7));
    if (on) s_fb[idx] |= bit;
    else    s_fb[idx] &= (uint8_t)~bit;
}

void oled_hline(int16_t x, int16_t y, int16_t w, bool on) {
    for (int16_t i = 0; i < w; i++) {
        oled_pixel(x + i, y, on);
    }
}

void oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    if (w <= 0 || h <= 0) return;
    oled_hline(x, y, w, on);
    oled_hline(x, y + h - 1, w, on);
    for (int16_t j = 1; j < h - 1; j++) {
        oled_pixel(x, y + j, on);
        oled_pixel(x + w - 1, y + j, on);
    }
}

void oled_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    for (int16_t j = 0; j < h; j++) {
        oled_hline(x, y + j, w, on);
    }
}

static void oled_putc(int16_t x, int16_t y, char c, uint8_t scale) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < ' ' || c > '_')   c = ' ';

    const uint8_t *glyph = s_font5x7[(uint8_t)(c - ' ')];
    for (uint8_t col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (uint8_t row = 0; row < 7; row++) {
            if (bits & (1U << row)) {
                if (scale == 1) {
                    oled_pixel(x + col, y + row, true);
                } else {
                    oled_fill_rect(x + col * scale, y + row * scale, scale, scale, true);
                }
            }
        }
    }
}

void oled_puts(int16_t x, int16_t y, const char *s, uint8_t scale) {
    if (scale == 0) scale = 1;
    while (*s) {
        oled_putc(x, y, *s++, scale);
        x = (int16_t)(x + 6 * scale);
    }
}

void oled_fmt_u32(char *buf, uint32_t val, uint8_t min_digits) {
    char tmp[12];
    uint8_t n = 0;
    if (min_digits > 10) min_digits = 10;

    do {
        tmp[n++] = (char)('0' + (val % 10UL));
        val /= 10UL;
    } while (val > 0 || n < min_digits);

    uint8_t i = 0;
    while (n > 0) {
        buf[i++] = tmp[--n];
    }
    buf[i] = '\0';
}

void oled_fmt_i32(char *buf, int32_t val, bool force_plus) {
    uint32_t mag;
    char *p = buf;
    if (val < 0) {
        *p++ = '-';
        mag = (uint32_t)(-(val + 1)) + 1UL;
    } else {
        if (force_plus) *p++ = '+';
        mag = (uint32_t)val;
    }
    oled_fmt_u32(p, mag, 1);
}

void oled_fmt_mv(char *buf, uint32_t mv) {
    // Round mV to 10 mV steps -> "X.XXV" (or "XX.XXV" if >= 10V)
    uint32_t cv = (mv + 5UL) / 10UL;
    uint32_t v  = cv / 100UL;
    uint32_t f  = cv % 100UL;
    char *p = buf;

    if (v >= 10UL) {
        *p++ = (char)('0' + (v / 10UL) % 10UL);
    }
    *p++ = (char)('0' + (v % 10UL));
    *p++ = '.';
    *p++ = (char)('0' + (f / 10UL));
    *p++ = (char)('0' + (f % 10UL));
    *p++ = 'V';
    *p   = '\0';
}
