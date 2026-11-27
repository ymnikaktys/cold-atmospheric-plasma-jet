// bsp_inputs.c - EXTI15/11 inputs, 1 kHz Gray encoder, PB1 valve thermal FSM

#include "bsp_inputs.h"
#include "bsp_clock.h"
#include "bsp_adc_bat.h"

static const uint16_t s_postflow_opts[3] = { 150, 300, 500 };

// index = (prev_AB << 2) | curr_AB
static const int8_t s_qdec_lut[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};

static io_state_t s_io = {
    .mode        = VALVE_MODE_PULSE,
    .vstate      = VSTATE_IDLE,
    .pulse_ms    = VALVE_PULSE_DEFAULT_MS,
    .postflow_ms = 300,
    .pa15_level  = 1,
    .pb11_level  = 1,
    .enc_ab_bits = 3
};

static volatile uint32_t s_exti11_irq  = 0;
static volatile uint32_t s_exti15_irq  = 0;
static volatile int32_t  s_enc_raw_isr = 0;
static volatile bool     s_enc_ready   = false;
static uint8_t           s_enc_prev_ab = 3;

static uint8_t  s_postflow_idx  = 1;
static uint64_t s_state_ts_ms   = 0;
static uint64_t s_last_tick_ms  = 0;
static bool     s_valve_open    = false;
static bool     s_valve_enabled = true;

static bool     s_uvlo_timing   = false;
static uint64_t s_uvlo_start_ms = 0;

static bool     s_trig_stable   = false;
static bool     s_trig_prev     = false;
static bool     s_trig_raw_last = false;
static uint64_t s_trig_edge_ms  = 0;
static bool     s_trig_rearm    = false; // require release after boot / mode switch

static int32_t  s_enc_raw_last  = 0;
static int32_t  s_enc_rem       = 0;
static int32_t  s_enc_detents   = 0;

static bool        s_btn_stable    = false;
static bool        s_btn_raw_last  = false;
static uint64_t    s_btn_edge_ms   = 0;
static uint64_t    s_btn_down_ms   = 0;
static bool        s_btn_long_sent = false;
static btn_event_t s_btn_event     = BTN_EVT_NONE;

static inline uint8_t read_enc_ab(void) {
    uint32_t idr = GPIOB->IDR;
    uint8_t a = (idr & GPIO_IDR_ID2)  ? 2U : 0U; // PB2  (ENC_A)
    uint8_t b = (idr & GPIO_IDR_ID10) ? 1U : 0U; // PB10 (ENC_B)
    return a | b;
}

// 1 kHz hook from SysTick_Handler (overrides weak stub in bsp_clock.c)
void bsp_inputs_systick_1khz(void) {
    if (!s_enc_ready) return;

    uint8_t curr = read_enc_ab();
    if (curr != s_enc_prev_ab) {
        int8_t step = s_qdec_lut[(s_enc_prev_ab << 2) | curr];
        s_enc_prev_ab = curr;
        if (step != 0) {
            s_enc_raw_isr += step;
        }
    }
}

static void valve_apply_hw(bool open) {
    if (open && !s_valve_open) {
        s_io.valve_cnt++;
    }
    s_valve_open = open;
    bsp_solenoid_set(open);
    s_io.pb1_state = (GPIOB->ODR & GPIO_ODR_OD1) ? 1U : 0U;
}

void bsp_inputs_init(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    __DSB();

    // PB1: Q5 gate -> Output LOW, low speed, pull-down
    GPIOB->BSRR     = GPIO_BSRR_BR1;
    GPIOB->OTYPER  &= ~GPIO_OTYPER_OT1;
    GPIOB->OSPEEDR &= ~(3UL << (1 * 2));
    GPIOB->PUPDR    = (GPIOB->PUPDR & ~(3UL << (1 * 2))) | (2UL << (1 * 2));
    GPIOB->MODER    = (GPIOB->MODER & ~(3UL << (1 * 2))) | (1UL << (1 * 2));

    // PA15 (overrides JTDI) & PB11: Input, no pull (external RC)
    GPIOA->PUPDR &= ~(3UL << (15 * 2));
    GPIOA->MODER &= ~(3UL << (15 * 2));

    GPIOB->PUPDR &= ~(3UL << (11 * 2));
    GPIOB->MODER &= ~(3UL << (11 * 2));

    // PB2 & PB10: Input, internal pull-up
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3UL << (2 * 2)) | (3UL << (10 * 2)))) |
                   (1UL << (2 * 2)) | (1UL << (10 * 2));
    GPIOB->MODER &= ~((3UL << (2 * 2)) | (3UL << (10 * 2)));
    __DSB();

    delay_us(50);
    s_enc_prev_ab  = read_enc_ab();
    s_enc_raw_isr  = 0;
    s_enc_raw_last = 0;
    s_enc_ready    = true;

    SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~SYSCFG_EXTICR3_EXTI11_Msk) | SYSCFG_EXTICR3_EXTI11_PB;
    SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~SYSCFG_EXTICR4_EXTI15_Msk) | SYSCFG_EXTICR4_EXTI15_PA;
    __DSB();

    // PB11 falling, PA15 both edges
    EXTI->RTSR1 &= ~EXTI_RTSR1_RT11;
    EXTI->FTSR1 |=  EXTI_FTSR1_FT11;
    EXTI->RTSR1 |=  EXTI_RTSR1_RT15;
    EXTI->FTSR1 |=  EXTI_FTSR1_FT15;

    EXTI->PR1   = EXTI_PR1_PIF11 | EXTI_PR1_PIF15;
    EXTI->IMR1 |= EXTI_IMR1_IM11 | EXTI_IMR1_IM15;
    __DSB();

    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    NVIC_SetPriority(EXTI15_10_IRQn, BSP_NVIC_PRIO_EXTI_IO);
    NVIC_EnableIRQ(EXTI15_10_IRQn);

    bool trig_now = ((GPIOA->IDR & GPIO_IDR_ID15) == 0);
    bool btn_now  = ((GPIOB->IDR & GPIO_IDR_ID11) == 0);

    s_trig_stable   = trig_now;
    s_trig_prev     = trig_now;
    s_trig_raw_last = trig_now;
    s_trig_rearm    = trig_now;

    s_btn_stable    = btn_now;
    s_btn_raw_last  = btn_now;
    s_btn_long_sent = btn_now;

    s_last_tick_ms   = systick_millis();
    s_io.pa15_level  = trig_now ? 0U : 1U;
    s_io.pb11_level  = btn_now  ? 0U : 1U;
    s_io.enc_ab_bits = s_enc_prev_ab;
    s_io.pb1_state   = 0;
}

static void poll_trigger(uint64_t now_ms, bool raw_pressed) {
    if (raw_pressed != s_trig_raw_last) {
        s_trig_raw_last = raw_pressed;
        s_trig_edge_ms  = now_ms;
    }

    uint32_t hold_req = raw_pressed ? TRIG_DEBOUNCE_PRESS_MS : TRIG_DEBOUNCE_REL_MS;
    if ((now_ms - s_trig_edge_ms) >= hold_req) {
        s_trig_stable = raw_pressed;
        if (!s_trig_stable) {
            s_trig_rearm = false;
        }
    }
}

static void poll_button(uint64_t now_ms, bool raw_pressed) {
    if (raw_pressed != s_btn_raw_last) {
        s_btn_raw_last = raw_pressed;
        s_btn_edge_ms  = now_ms;
    }

    if ((now_ms - s_btn_edge_ms) >= BTN_DEBOUNCE_MS) {
        if (raw_pressed && !s_btn_stable) {
            s_btn_stable    = true;
            s_btn_down_ms   = now_ms;
            s_btn_long_sent = false;
        } else if (!raw_pressed && s_btn_stable) {
            s_btn_stable = false;
            if (!s_btn_long_sent) {
                s_btn_event = BTN_EVT_SHORT;
            }
        }
    }

    if (s_btn_stable && !s_btn_long_sent && (now_ms - s_btn_down_ms) >= BTN_LONG_PRESS_MS) {
        s_btn_long_sent = true;
        s_btn_event     = BTN_EVT_LONG;
    }
}

static void poll_encoder(void) {
    s_io.enc_ab_bits = read_enc_ab();

    int32_t raw   = s_enc_raw_isr;
    int32_t delta = raw - s_enc_raw_last;
    s_io.enc_raw  = raw;
    if (delta == 0) return;
    s_enc_raw_last = raw;

#if (ENC_INVERT_DIR == 1)
    delta = -delta;
#endif

    s_enc_rem += delta;
    int32_t clicks = s_enc_rem / ENC_COUNTS_PER_DETENT;
    if (clicks != 0) {
        s_enc_rem     %= ENC_COUNTS_PER_DETENT;
        s_enc_detents += clicks;
        s_io.enc_pos  += clicks;
    }
}

static void poll_uvlo(uint64_t now_ms, uint32_t vbat_mv) {
    bool trip_cond = s_io.uvlo ? (vbat_mv >= (BAT_UVLO_MV + UVLO_HYST_MV))
                               : (vbat_mv <  BAT_UVLO_MV);
    if (trip_cond) {
        if (!s_uvlo_timing) {
            s_uvlo_timing   = true;
            s_uvlo_start_ms = now_ms;
        } else if ((now_ms - s_uvlo_start_ms) >= UVLO_DEBOUNCE_MS) {
            s_io.uvlo     = !s_io.uvlo;
            s_uvlo_timing = false;
        }
    } else {
        s_uvlo_timing = false;
    }
}

void bsp_inputs_update(uint64_t now_ms, uint32_t vbat_mv) {
    uint32_t dt_ms = (uint32_t)(now_ms - s_last_tick_ms);
    s_last_tick_ms = now_ms;

    bool trig_raw = ((GPIOA->IDR & GPIO_IDR_ID15) == 0);
    bool btn_raw  = ((GPIOB->IDR & GPIO_IDR_ID11) == 0);

    s_io.pa15_level = trig_raw ? 0U : 1U;
    s_io.pb11_level = btn_raw  ? 0U : 1U;
    s_io.exti11_cnt = s_exti11_irq;
    s_io.exti15_cnt = s_exti15_irq;

    poll_trigger(now_ms, trig_raw);
    poll_button(now_ms, btn_raw);
    poll_encoder();
    poll_uvlo(now_ms, vbat_mv);

    bool trig_active = s_trig_stable && !s_trig_rearm;
    bool trig_rising = trig_active && !s_trig_prev;
    s_trig_prev      = trig_active;
    s_io.trig_active = trig_active;

    // Thermal integrator: +1x while OPEN, -3x while CLOSED
    if (s_valve_open) {
        s_io.heat_ms += dt_ms;
        if (s_io.heat_ms >= VALVE_MAX_HEAT_MS) {
            s_io.heat_ms = VALVE_MAX_HEAT_MS;
            s_io.vstate  = VSTATE_COOL;
            valve_apply_hw(false);
        }
    } else if (s_io.heat_ms > 0) {
        uint32_t cool = dt_ms * VALVE_COOL_MULT;
        s_io.heat_ms  = (s_io.heat_ms > cool) ? (s_io.heat_ms - cool) : 0;
    }

    s_io.cool_rem_ms = (s_io.vstate == VSTATE_COOL)
                     ? ((s_io.heat_ms + VALVE_COOL_MULT - 1UL) / VALVE_COOL_MULT)
                     : 0;

    if (!s_valve_enabled) {
        if (s_io.vstate != VSTATE_COOL || s_io.heat_ms == 0) {
            s_io.vstate = VSTATE_IDLE;
        }
        valve_apply_hw(false);
        return;
    }

#if (STEP1_UVLO_LOCK_VALVE == 1)
    if (s_io.uvlo) {
        if (s_io.vstate != VSTATE_COOL || s_io.heat_ms == 0) {
            s_io.vstate = VSTATE_IDLE;
        }
        valve_apply_hw(false);
        return;
    }
#endif

    bool want_open = false;

    switch (s_io.vstate) {
    case VSTATE_COOL:
        want_open = false;
        if (s_io.heat_ms == 0 && !trig_active) {
            s_io.vstate = VSTATE_IDLE;
        }
        break;

    case VSTATE_IDLE:
        if (s_io.mode == VALVE_MODE_HOLD) {
            if (trig_active) {
                s_io.vstate   = VSTATE_OPEN;
                s_state_ts_ms = now_ms;
                want_open     = true;
            }
        } else if (s_io.mode == VALVE_MODE_PULSE) {
            if (trig_rising) {
                s_io.vstate   = VSTATE_OPEN;
                s_state_ts_ms = now_ms;
                want_open     = true;
            }
        } else { // VALVE_MODE_SEQ
            if (trig_rising) {
                s_io.vstate   = VSTATE_PREFLOW;
                s_state_ts_ms = now_ms;
                want_open     = true;
            }
        }
        break;

    case VSTATE_PREFLOW:
        want_open = true;
        if ((now_ms - s_state_ts_ms) >= VALVE_PREFLOW_MS) {
            s_state_ts_ms = now_ms;
            s_io.vstate   = trig_active ? VSTATE_OPEN : VSTATE_POSTFLOW;
        }
        break;

    case VSTATE_OPEN:
        if (s_io.mode == VALVE_MODE_HOLD) {
            if (trig_active) {
                want_open = true;
            } else {
                s_io.vstate = VSTATE_IDLE;
            }
        } else if (s_io.mode == VALVE_MODE_PULSE) {
            if ((now_ms - s_state_ts_ms) < s_io.pulse_ms) {
                want_open = true;
            } else {
                s_io.vstate = VSTATE_IDLE;
            }
        } else { // VALVE_MODE_SEQ
            if (trig_active) {
                want_open = true;
            } else {
                s_io.vstate   = VSTATE_POSTFLOW;
                s_state_ts_ms = now_ms;
                want_open     = true;
            }
        }
        break;

    case VSTATE_POSTFLOW:
        if (trig_active) {
            s_io.vstate   = VSTATE_OPEN;
            s_state_ts_ms = now_ms;
            want_open     = true;
        } else if ((now_ms - s_state_ts_ms) < s_io.postflow_ms) {
            want_open = true;
        } else {
            s_io.vstate = VSTATE_IDLE;
        }
        break;
    }

    valve_apply_hw(want_open);
}

const io_state_t *bsp_inputs_get(void) {
    return &s_io;
}

int32_t bsp_enc_take_detents(void) {
    int32_t d = s_enc_detents;
    s_enc_detents = 0;
    return d;
}

btn_event_t bsp_btn_take_event(void) {
    btn_event_t e = s_btn_event;
    s_btn_event = BTN_EVT_NONE;
    return e;
}

void bsp_valve_next_mode(void) {
    if (s_io.vstate != VSTATE_COOL) {
        s_io.vstate = VSTATE_IDLE;
        valve_apply_hw(false);
    }
    if (s_trig_stable) {
        s_trig_rearm = true;
    }
    s_io.mode = (valve_mode_t)((s_io.mode + 1U) % VALVE_MODE_COUNT);
}

void bsp_valve_adjust_param(int32_t detents) {
    if (detents == 0) return;

    if (s_io.mode == VALVE_MODE_PULSE) {
        int32_t next = (int32_t)s_io.pulse_ms + detents * (int32_t)VALVE_PULSE_STEP_MS;
        if (next < (int32_t)VALVE_PULSE_MIN_MS) next = (int32_t)VALVE_PULSE_MIN_MS;
        if (next > (int32_t)VALVE_PULSE_MAX_MS) next = (int32_t)VALVE_PULSE_MAX_MS;
        s_io.pulse_ms = (uint32_t)next;
    } else if (s_io.mode == VALVE_MODE_SEQ) {
        int32_t idx = (int32_t)s_postflow_idx + detents;
        if (idx < 0) idx = 0;
        if (idx > 2) idx = 2;
        s_postflow_idx   = (uint8_t)idx;
        s_io.postflow_ms = s_postflow_opts[s_postflow_idx];
    }
}

void EXTI15_10_IRQHandler(void) {
    uint32_t pr = EXTI->PR1 & (EXTI_PR1_PIF11 | EXTI_PR1_PIF15);
    if (pr) {
        EXTI->PR1 = pr;
        __DSB();
        if (pr & EXTI_PR1_PIF11) s_exti11_irq++;
        if (pr & EXTI_PR1_PIF15) s_exti15_irq++;
    }
}

void bsp_valve_set_enable(bool enable) {
    s_valve_enabled = enable;
    if (!enable) {
        if (s_io.vstate != VSTATE_COOL) s_io.vstate = VSTATE_IDLE;
        valve_apply_hw(false);
    }
}
