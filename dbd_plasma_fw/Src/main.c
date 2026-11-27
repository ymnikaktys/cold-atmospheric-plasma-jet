// main.c - Step 1/2/3 bring-up: Valve, OLED UI, Dry Gates (2A/2B), Low-V Adaptive ZVS (3)

#include "stm32g4xx.h"
#include "bsp_clock.h"
#include "bsp_gpio.h"
#include "bsp_adc_bat.h"
#include "bsp_oled.h"
#include "bsp_inputs.h"
#include "bsp_analog.h"
#include "bsp_hrtim.h"

#define UI_REFRESH_MS       50ULL
#define IWDG_TIMEOUT_MS     500UL
#define SECRET_HOLD_MS      3000ULL

typedef enum {
    SCR_STEP1 = 0,
    SCR_STEP2,
    SCR_STEP3,
    SCR_DIAG,
    SCR_SECRET
} ui_screen_t;

typedef enum {
    S2_ZVS_345K = 0,
    S2_SIC_1KHZ,
    S2_SIC_SINGLE,
    S2_BOTH_ALT,
    S2_COMP_ZVS,
    S2_MODE_COUNT
} step2_mode_t;

static ui_screen_t  s_screen            = SCR_STEP1;
static bool         s_btn_holding       = false;
static bool         s_secret_lock       = false;
static uint64_t     s_btn_hold_start_ms = 0;
static uint64_t     s_btn_last_low_ms   = 0;

static bool         s_pwr_rearm         = true;
static bool         s_pwr_trig_prev     = false;

static step2_mode_t s_s2_mode           = S2_ZVS_345K;
static uint16_t     s_sic_half_ns       = 28U; // 20..40 -> 10.0..20.0 ns
static uint64_t     s_s2_last_ms        = 0;
static uint8_t      s_alt_phase         = 0;

static uint16_t     s_s3_tmin_x100      = HRTIM_TMIN_DEF_X100;
static uint16_t     s_s3_tmax_x100      = HRTIM_TMAX_DEF_X100;
static uint16_t     s_s3_burst_hw       = HRTIM_BURST_DEF_HW;
static bool         s_s3_rep_10hz       = false;
static uint8_t      s_s3_cursor         = 0; // 0=MIN, 1=MAX, 2=N, 3=MD
static uint64_t     s_s3_last_burst_ms  = 0;

// --- Secret screen assets ---
static const uint32_t s_heart_sm[14] = {
    0x03C78UL, 0x07EFCUL, 0x0FFFEUL, 0x1FFFFUL,
    0x1FFFFUL, 0x1FFFFUL, 0x0FFFEUL, 0x07FFCUL,
    0x03FF8UL, 0x01FF0UL, 0x00FE0UL, 0x007C0UL,
    0x00380UL, 0x00100UL
};

static const uint32_t s_heart_lg[17] = {
    0x01F1F0UL, 0x07FBFCUL, 0x0FFFFEUL, 0x1FFFFFUL,
    0x1FFFFFUL, 0x1FFFFFUL, 0x1FFFFFUL, 0x0FFFFEUL,
    0x07FFFCUL, 0x03FFF8UL, 0x01FFF0UL, 0x00FFE0UL,
    0x007FC0UL, 0x003F80UL, 0x001F00UL, 0x000E00UL,
    0x000400UL
};

static const uint32_t s_heart_mini[5] = {
    0x0AUL, 0x1FUL, 0x1FUL, 0x0EUL, 0x04UL
};

static const uint8_t s_cyr_yu[6] = { 0x7F, 0x08, 0x3E, 0x41, 0x41, 0x3E };
static const uint8_t s_cyr_l[5]  = { 0x40, 0x3F, 0x01, 0x01, 0x7F };
static const uint8_t s_cyr_ya[5] = { 0x46, 0x29, 0x19, 0x09, 0x7F };

static void draw_bitmap_u32(int16_t x, int16_t y, const uint32_t *rows, uint8_t w, uint8_t h) {
    for (uint8_t r = 0; r < h; r++) {
        uint32_t bits = rows[r];
        for (uint8_t c = 0; c < w; c++) {
            if (bits & (1UL << (w - 1U - c))) {
                oled_pixel((int16_t)(x + c), (int16_t)(y + r), true);
            }
        }
    }
}

static void draw_glyph_cols(int16_t x, int16_t y, const uint8_t *cols, uint8_t w, uint8_t scale) {
    for (uint8_t c = 0; c < w; c++) {
        uint8_t bits = cols[c];
        for (uint8_t r = 0; r < 7; r++) {
            if (bits & (1U << r)) {
                oled_fill_rect((int16_t)(x + c * scale), (int16_t)(y + r * scale), scale, scale, true);
            }
        }
    }
}

static void render_secret(uint64_t now_ms) {
    uint32_t phase = (uint32_t)(now_ms % 1200ULL);
    bool beat = (phase < 130UL) || (phase >= 240UL && phase < 380UL);

    if (beat) draw_bitmap_u32(53, 3, s_heart_lg, 21, 17);
    else      draw_bitmap_u32(55, 5, s_heart_sm, 17, 14);

    static const int16_t fx[4]    = { 8, 20, 103, 115 };
    static const uint32_t foff[4] = { 0, 34, 17, 51 };
    uint32_t step = (uint32_t)(now_ms / 80ULL);

    for (uint8_t i = 0; i < 4; i++) {
        int16_t fy = (int16_t)(63L - (int32_t)((step + foff[i]) % 68UL));
        draw_bitmap_u32(fx[i], fy, s_heart_mini, 5, 5);
    }

    oled_puts(34, 26, "I LOVE YOU", 1);
    draw_glyph_cols(46, 40, s_cyr_yu, 6, 2);
    draw_glyph_cols(60, 40, s_cyr_l,  5, 2);
    draw_glyph_cols(72, 40, s_cyr_ya, 5, 2);
}

// --- Helpers ---
static uint16_t sic_half_ns_to_ticks(uint16_t half_ns) {
    return (uint16_t)(((uint32_t)half_ns * 272UL + 50UL) / 100UL);
}

static void fmt_us_x100(char *buf, uint16_t val) {
    buf[0] = (char)('0' + (val / 100U) % 10U);
    buf[1] = '.';
    buf[2] = (char)('0' + (val / 10U) % 10U);
    buf[3] = (char)('0' + (val % 10U));
    buf[4] = '\0';
}

static void fmt_half_ns(char *buf, uint16_t half_ns) {
    uint16_t whole = half_ns / 2U;
    buf[0] = (char)('0' + (whole / 10U) % 10U);
    buf[1] = (char)('0' + (whole % 10U));
    buf[2] = '.';
    buf[3] = (half_ns & 1U) ? '5' : '0';
    buf[4] = '\0';
}

static void switch_screen(ui_screen_t next, bool trig_now) {
    bsp_hrtim_kill_all();
    s_screen        = next;
    s_pwr_rearm     = trig_now;
    s_pwr_trig_prev = trig_now;
    s_alt_phase     = 0;
    bsp_valve_set_enable(next == SCR_STEP1);
}

// --- Step 2 & 3 bench engines ---
static void run_step2_engine(uint64_t now_ms, bool trig_active, bool trig_rising, bool trig_falling) {
    uint16_t sic_ticks = sic_half_ns_to_ticks(s_sic_half_ns);

    if (!trig_active) {
        if (s_s2_mode == S2_COMP_ZVS) {
            bsp_hrtim_zvs_request_stop();
        } else if (trig_falling || s_alt_phase != 0) {
            bsp_hrtim_kill_all();
            s_alt_phase = 0;
        }
        return;
    }

    switch (s_s2_mode) {
    case S2_ZVS_345K:
        bsp_hrtim_zvs_openloop_start();
        break;

    case S2_SIC_1KHZ:
        if ((now_ms - s_s2_last_ms) >= 1ULL) {
            s_s2_last_ms = now_ms;
            (void)bsp_hrtim_sic_fire(sic_ticks);
        }
        break;

    case S2_SIC_SINGLE:
        if (trig_rising) {
            (void)bsp_hrtim_sic_fire(sic_ticks);
        }
        break;

    case S2_BOTH_ALT:
        // 5 ms ZVS -> 1 ms gap -> 1 SiC -> 4 ms gap
        if (s_alt_phase == 0) {
            bsp_hrtim_zvs_openloop_start();
            s_s2_last_ms = now_ms;
            s_alt_phase  = 1;
        } else if (s_alt_phase == 1) {
            if ((now_ms - s_s2_last_ms) >= 5ULL) {
                bsp_hrtim_kill_all();
                s_s2_last_ms = now_ms;
                s_alt_phase  = 2;
            }
        } else if (s_alt_phase == 2) {
            if ((now_ms - s_s2_last_ms) >= 1ULL) {
                (void)bsp_hrtim_sic_fire(sic_ticks);
                s_s2_last_ms = now_ms;
                s_alt_phase  = 3;
            }
        } else {
            if ((now_ms - s_s2_last_ms) >= 4ULL) {
                s_alt_phase = 0;
            }
        }
        break;

    case S2_COMP_ZVS:
        (void)bsp_hrtim_zvs_adaptive_start(s_s3_tmin_x100, s_s3_tmax_x100, 0);
        break;

    default:
        break;
    }
}

static void run_step3_engine(uint64_t now_ms, bool trig_active, bool trig_rising) {
    if (!trig_active) {
        bsp_hrtim_zvs_request_stop();
        return;
    }

    if (!s_s3_rep_10hz) {
        if (trig_rising) {
            (void)bsp_hrtim_zvs_adaptive_start(s_s3_tmin_x100, s_s3_tmax_x100, s_s3_burst_hw);
            s_s3_last_burst_ms = now_ms;
        }
    } else if (trig_rising || (now_ms - s_s3_last_burst_ms) >= 100ULL) {
        if (bsp_hrtim_zvs_adaptive_start(s_s3_tmin_x100, s_s3_tmax_x100, s_s3_burst_hw)) {
            s_s3_last_burst_ms = now_ms;
        }
    }
}

// --- Screen renderers ---
static void render_step1(const bat_telemetry_t *bat, const io_state_t *io) {
    char num[16];

    if (bat->ok) {
        oled_fmt_mv(num, bat->vbat_mv);
        oled_puts(0, 0, num, 1);
    } else {
        oled_puts(0, 0, "ADC!", 1);
    }

    oled_rect(34, 0, 56, 8, true);
    oled_fill_rect(90, 2, 2, 4, true);
    if (bat->ok && bat->vbat_mv > BAT_UVLO_MV) {
        uint32_t pct = (bat->vbat_mv >= BAT_FULL_MV)
                     ? 100
                     : ((bat->vbat_mv - BAT_UVLO_MV) * 100UL) / (BAT_FULL_MV - BAT_UVLO_MV);
        int16_t fill_w = (int16_t)((pct * 52UL) / 100UL);
        if (fill_w > 0) oled_fill_rect(36, 2, fill_w, 4, true);
    }

    const char *badge = "RDY";
    if (!bat->ok) badge = "ERR";
    else if (io->uvlo) badge = "UVLO";
    else if (io->vstate == VSTATE_COOL) badge = "COOL";
    else if (io->vstate != VSTATE_IDLE) badge = "OPEN";
    oled_puts(100, 0, badge, 1);
    oled_hline(0, 9, 128, true);

    const char *mode_str = (io->mode == VALVE_MODE_HOLD)  ? "HOLD" :
                           (io->mode == VALVE_MODE_PULSE) ? "PULSE" : "SEQ";
    oled_puts(0, 14, "MODE:", 1);
    oled_puts(36, 14, mode_str, 1);

    if (io->mode == VALVE_MODE_HOLD) {
        oled_puts(0, 26, "CTRL:", 1);
        oled_puts(36, 26, "DIRECT", 1);
    } else {
        uint32_t ms = (io->mode == VALVE_MODE_PULSE) ? io->pulse_ms : io->postflow_ms;
        oled_puts(0, 26, (io->mode == VALVE_MODE_PULSE) ? "TIME:" : "POST:", 1);
        oled_fmt_u32(num, ms, 0);
        uint8_t len = 0;
        while (num[len]) len++;
        num[len++] = 'M';
        num[len++] = 'S';
        num[len] = '\0';
        oled_puts(36, 26, num, 1);
    }

    oled_puts(0, 38, "CNT:", 1);
    oled_fmt_u32(num, io->valve_cnt, 4);
    oled_puts(36, 38, num, 1);

    const char *tag = "IDLE";
    if (io->uvlo) {
        tag = "UVLO!";
    } else if (io->vstate == VSTATE_COOL) {
        if (io->cool_rem_ms == 0 && io->trig_active) {
            tag = "REL!";
        } else {
            uint32_t rem_s = (io->cool_rem_ms + 999UL) / 1000UL;
            num[0] = 'C'; num[1] = 'L'; num[2] = ' ';
            num[3] = (char)('0' + (rem_s % 10));
            num[4] = 'S'; num[5] = '\0';
            tag = num;
        }
    } else if (io->vstate == VSTATE_PREFLOW) {
        tag = "PRE";
    } else if (io->vstate == VSTATE_POSTFLOW) {
        tag = "POST";
    } else if (io->vstate == VSTATE_OPEN) {
        tag = "OPEN";
    }

    int16_t bar_px = (int16_t)((io->heat_ms * 88UL) / VALVE_MAX_HEAT_MS);
    if (bar_px > 88) bar_px = 88;

    oled_puts(0, 53, tag, 1);
    oled_rect(36, 52, 92, 10, true);
    if (bar_px > 0) oled_fill_rect(38, 54, bar_px, 6, true);
}

static void render_step2(const bat_telemetry_t *bat, const hrtim_stats_t *st, bool trig_active) {
    char num[16];

    oled_puts(0, 0, (s_s2_mode == S2_COMP_ZVS) ? "STEP 2B" : "STEP 2A", 1);
    oled_fmt_mv(num, bat->vbat_mv);
    oled_puts(50, 0, num, 1);

    const char *badge = !st->dll_ok ? "DLL!" :
                        s_pwr_rearm ? "REL!" :
                        (st->zvs_running || trig_active) ? "RUN" : "RDY";
    oled_puts(100, 0, badge, 1);
    oled_hline(0, 9, 128, true);

    static const char *const s2_names[S2_MODE_COUNT] = {
        ">ZVS 345K OPEN",
        ">SIC 1KHZ",
        ">SIC SINGLE",
        ">BOTH ALT",
        ">COMP ZVS TEST"
    };
    oled_puts(0, 13, s2_names[s_s2_mode], 1);

    if (s_s2_mode != S2_COMP_ZVS) {
        oled_puts(0, 25, "SIC:", 1);
        fmt_half_ns(num, s_sic_half_ns);
        oled_puts(24, 25, num, 1);
        oled_puts(48, 25, "NS (", 1);
        oled_fmt_u32(num, sic_half_ns_to_ticks(s_sic_half_ns), 2);
        oled_puts(72, 25, num, 1);
        oled_puts(90, 25, "T)", 1);

        oled_puts(0, 37, "ZVS:345KHZ 50NS", 1);

        oled_puts(0, 50, "SIC CNT:", 1);
        oled_fmt_u32(num, st->sic_cnt % 100000UL, 5);
        oled_puts(50, 50, num, 1);
    } else {
        oled_puts(0, 24, "C2:", 1);
        oled_puts(18, 24, bsp_comp2_is_zvs() ? "1" : "0", 1);
        oled_puts(32, 24, "C4:", 1);
        oled_puts(50, 24, bsp_comp4_is_zvs() ? "1" : "0", 1);
        oled_puts(68, 24, "FB:", 1);
        oled_fmt_u32(num, st->fb_cnt % 10000UL, 4);
        oled_puts(86, 24, num, 1);

        oled_puts(0, 36, "Q2:", 1);
        oled_fmt_u32(num, st->t_q2_ns % 10000UL, 4);
        oled_puts(18, 36, num, 1);
        oled_puts(42, 36, "N", 1);

        oled_puts(60, 36, "Q3:", 1);
        oled_fmt_u32(num, st->t_q3_ns % 10000UL, 4);
        oled_puts(78, 36, num, 1);
        oled_puts(102, 36, "N", 1);

        oled_puts(0, 50, "MN:", 1);
        fmt_us_x100(num, s_s3_tmin_x100);
        oled_puts(18, 50, num, 1);
        oled_puts(54, 50, "MX:", 1);
        fmt_us_x100(num, s_s3_tmax_x100);
        oled_puts(72, 50, num, 1);
        oled_puts(100, 50, "US", 1);
    }
}

static void render_step3(const bat_telemetry_t *bat, const hrtim_stats_t *st) {
    char num[16];

    oled_puts(0, 0, "S3 LOW-V", 1);
    oled_fmt_mv(num, bat->vbat_mv);
    oled_puts(54, 0, num, 1);

    const char *badge = st->fault_latched ? "FLT" :
                        !st->dll_ok       ? "DLL!" :
                        s_pwr_rearm       ? "REL!" :
                        st->zvs_running   ? "BST" : "RDY";
    oled_puts(100, 0, badge, 1);
    oled_hline(0, 9, 128, true);

    oled_puts(0, 12, "F:", 1);
    oled_fmt_u32(num, st->freq_khz % 1000UL, 3);
    oled_puts(12, 12, num, 1);
    oled_puts(30, 12, "KHZ", 1);

    oled_puts(62, 12, "FB:", 1);
    oled_fmt_u32(num, st->fb_cnt % 10000UL, 4);
    oled_puts(80, 12, num, 1);

    oled_puts(0, 22, "Q2:", 1);
    oled_fmt_u32(num, st->t_q2_ns % 10000UL, 4);
    oled_puts(18, 22, num, 1);
    oled_puts(42, 22, "N", 1);

    oled_puts(62, 22, "Q3:", 1);
    oled_fmt_u32(num, st->t_q3_ns % 10000UL, 4);
    oled_puts(80, 22, num, 1);
    oled_puts(104, 22, "N", 1);

    oled_puts(0, 33, (s_s3_cursor == 0) ? ">MN:" : " MN:", 1);
    fmt_us_x100(num, s_s3_tmin_x100);
    oled_puts(24, 33, num, 1);

    oled_puts(60, 33, (s_s3_cursor == 1) ? ">MX:" : " MX:", 1);
    fmt_us_x100(num, s_s3_tmax_x100);
    oled_puts(84, 33, num, 1);

    oled_puts(0, 44, (s_s3_cursor == 2) ? ">N:" : " N:", 1);
    oled_fmt_u32(num, s_s3_burst_hw, 3);
    oled_puts(18, 44, num, 1);

    oled_puts(54, 44, (s_s3_cursor == 3) ? ">MD:" : " MD:", 1);
    oled_puts(78, 44, s_s3_rep_10hz ? "10HZ" : "SINGLE", 1);

    oled_puts(0, 55, "C2:", 1);
    oled_puts(18, 55, bsp_comp2_is_zvs() ? "1" : "0", 1);
    oled_puts(30, 55, "C4:", 1);
    oled_puts(48, 55, bsp_comp4_is_zvs() ? "1" : "0", 1);
    oled_puts(66, 55, "BST:", 1);
    oled_fmt_u32(num, st->burst_cnt % 10000UL, 4);
    oled_puts(90, 55, num, 1);
}

static void render_diag(uint64_t now_ms, const bat_telemetry_t *bat, const io_state_t *io) {
    char num[16];

    oled_puts(0, 0, "IO DIAG", 1);
    oled_puts(78, 0, "STEP 2/3", 1);
    oled_hline(0, 9, 128, true);

    oled_puts(0, 13, "VB:", 1);
    oled_fmt_mv(num, bat->vbat_mv);
    oled_puts(18, 13, num, 1);
    oled_puts(60, 13, "VD:", 1);
    oled_fmt_mv(num, bat->vdda_mv);
    oled_puts(78, 13, num, 1);

    oled_puts(0, 23, "A0:", 1);
    oled_fmt_u32(num, bat->raw_bat, 4);
    oled_puts(18, 23, num, 1);
    oled_puts(60, 23, "C2/4:", 1);
    num[0] = bsp_comp2_is_zvs() ? '1' : '0';
    num[1] = '/';
    num[2] = bsp_comp4_is_zvs() ? '1' : '0';
    num[3] = '\0';
    oled_puts(90, 23, num, 1);

    oled_puts(0, 33, "A15:", 1);
    oled_fmt_u32(num, io->pa15_level, 1);
    oled_puts(24, 33, num, 1);
    oled_puts(36, 33, "I:", 1);
    oled_fmt_u32(num, io->exti15_cnt % 10000UL, 4);
    oled_puts(48, 33, num, 1);
    oled_puts(84, 33, "B1:", 1);
    oled_fmt_u32(num, io->pb1_state, 1);
    oled_puts(102, 33, num, 1);

    oled_puts(0, 43, "B11:", 1);
    oled_fmt_u32(num, io->pb11_level, 1);
    oled_puts(24, 43, num, 1);
    oled_puts(36, 43, "I:", 1);
    oled_fmt_u32(num, io->exti11_cnt % 10000UL, 4);
    oled_puts(48, 43, num, 1);
    oled_puts(84, 43, "P:", 1);
    oled_fmt_i32(num, io->enc_pos, true);
    oled_puts(96, 43, num, 1);

    oled_puts(0, 54, "AB:", 1);
    num[0] = (io->enc_ab_bits & 2U) ? '1' : '0';
    num[1] = (io->enc_ab_bits & 1U) ? '1' : '0';
    num[2] = '\0';
    oled_puts(18, 54, num, 1);

    oled_puts(42, 54, "UP:", 1);
    oled_fmt_u32(num, (uint32_t)((now_ms / 1000ULL) % 10000ULL), 4);
    oled_puts(60, 54, num, 1);
    oled_puts(84, 54, "S", 1);

    oled_puts(98, 54, bsp_iwdg_was_reset() ? "W:RS" : "W:OK", 1);
}

int main(void) {
    bsp_gpio_emc_init();

    if (bsp_clock_init_170mhz() != BSP_CLK_OK) {
        while (1) { __NOP(); }
    }

    bsp_vtor_to_ccmram();
    bsp_systick_init();

    bsp_adc_bat_init();
    bsp_oled_init();
    bsp_inputs_init();
    bsp_analog_zvs_init();
    bsp_hrtim_init();

    switch_screen(SCR_STEP1, bsp_inputs_get()->trig_active);
    bsp_iwdg_init(IWDG_TIMEOUT_MS);

    uint64_t last_ui_ms = 0;

    while (1) {
        bsp_iwdg_kick();

        uint64_t now_ms = systick_millis();

        bsp_adc_bat_update(now_ms);
        const bat_telemetry_t *bat = bsp_adc_bat_get();

        bsp_inputs_update(now_ms, bat->vbat_mv);
        const io_state_t *io = bsp_inputs_get();

        if (!io->trig_active) {
            s_pwr_rearm = false;
        }
        bool pwr_trig    = io->trig_active && !s_pwr_rearm;
        bool pwr_rising  = pwr_trig && !s_pwr_trig_prev;
        bool pwr_falling = !pwr_trig && s_pwr_trig_prev;
        s_pwr_trig_prev  = pwr_trig;

        int32_t clicks = bsp_enc_take_detents();
        if (clicks != 0) {
            if (s_screen == SCR_STEP1) {
                bsp_valve_adjust_param(clicks);
            } else if (s_screen == SCR_STEP2 && s_s2_mode != S2_COMP_ZVS) {
                int32_t next = (int32_t)s_sic_half_ns + clicks;
                if (next < 20) next = 20;
                if (next > 40) next = 40;
                s_sic_half_ns = (uint16_t)next;
            } else if (s_screen == SCR_STEP3) {
                if (s_s3_cursor == 0) {
                    int32_t next = (int32_t)s_s3_tmin_x100 + clicks * 5;
                    if (next < (int32_t)HRTIM_TMIN_MIN_X100) next = HRTIM_TMIN_MIN_X100;
                    if (next > (int32_t)HRTIM_TMIN_MAX_X100) next = HRTIM_TMIN_MAX_X100;
                    s_s3_tmin_x100 = (uint16_t)next;
                } else if (s_s3_cursor == 1) {
                    int32_t next = (int32_t)s_s3_tmax_x100 + clicks * 10;
                    if (next < (int32_t)HRTIM_TMAX_MIN_X100) next = HRTIM_TMAX_MIN_X100;
                    if (next > (int32_t)HRTIM_TMAX_MAX_X100) next = HRTIM_TMAX_MAX_X100;
                    s_s3_tmax_x100 = (uint16_t)next;
                } else if (s_s3_cursor == 2) {
                    int32_t next = (int32_t)s_s3_burst_hw + clicks * 5;
                    if (next < (int32_t)HRTIM_BURST_MIN_HW) next = HRTIM_BURST_MIN_HW;
                    if (next > (int32_t)HRTIM_BURST_MAX_HW) next = HRTIM_BURST_MAX_HW;
                    s_s3_burst_hw = (uint16_t)next;
                } else {
                    s_s3_rep_10hz = !s_s3_rep_10hz;
                    s_pwr_rearm   = io->trig_active;
                }
            }
        }

        btn_event_t evt = bsp_btn_take_event();
        if (s_screen == SCR_SECRET) {
            if (evt == BTN_EVT_SHORT) {
                switch_screen(SCR_STEP1, io->trig_active);
            } else if (evt == BTN_EVT_LONG) {
                switch_screen(SCR_STEP1, io->trig_active);
                s_secret_lock = true;
            }
        } else {
            if (evt == BTN_EVT_SHORT) {
                if (s_screen == SCR_STEP1) {
                    bsp_valve_next_mode();
                } else if (s_screen == SCR_STEP2) {
                    bsp_hrtim_kill_all();
                    s_s2_mode   = (step2_mode_t)((s_s2_mode + 1U) % S2_MODE_COUNT);
                    s_pwr_rearm = io->trig_active;
                    bsp_hrtim_reset_counters();
                } else if (s_screen == SCR_STEP3) {
                    s_s3_cursor = (uint8_t)((s_s3_cursor + 1U) & 3U);
                }
            } else if (evt == BTN_EVT_LONG) {
                ui_screen_t next = (s_screen == SCR_STEP1) ? SCR_STEP2 :
                                   (s_screen == SCR_STEP2) ? SCR_STEP3 :
                                   (s_screen == SCR_STEP3) ? SCR_DIAG  : SCR_STEP1;
                switch_screen(next, io->trig_active);
            }
        }

        if (io->pb11_level == 0) {
            s_btn_last_low_ms = now_ms;
            if (!s_btn_holding) {
                s_btn_holding       = true;
                s_btn_hold_start_ms = now_ms;
            } else if (!s_secret_lock && (now_ms - s_btn_hold_start_ms) >= SECRET_HOLD_MS) {
                switch_screen(SCR_SECRET, io->trig_active);
                s_secret_lock = true;
            }
        } else if (s_btn_holding && (now_ms - s_btn_last_low_ms) >= 30ULL) {
            s_btn_holding = false;
            s_secret_lock = false;
        }

        if (s_screen == SCR_STEP2) {
            run_step2_engine(now_ms, pwr_trig, pwr_rising, pwr_falling);
        } else if (s_screen == SCR_STEP3) {
            run_step3_engine(now_ms, pwr_trig, pwr_rising);
        } else {
            hrtim_stats_t tmp;
            bsp_hrtim_get_stats(&tmp);
            if (tmp.zvs_running) bsp_hrtim_kill_all();
        }

        if ((now_ms - last_ui_ms) >= UI_REFRESH_MS) {
            last_ui_ms = now_ms;
            oled_clear();
            if (s_screen == SCR_STEP1) {
                render_step1(bat, io);
            } else if (s_screen == SCR_STEP2) {
                hrtim_stats_t st;
                bsp_hrtim_get_stats(&st);
                render_step2(bat, &st, pwr_trig);
            } else if (s_screen == SCR_STEP3) {
                hrtim_stats_t st;
                bsp_hrtim_get_stats(&st);
                render_step3(bat, &st);
            } else if (s_screen == SCR_DIAG) {
                render_diag(now_ms, bat, io);
            } else {
                render_secret(now_ms);
            }
            oled_flush();
        }
    }
}
