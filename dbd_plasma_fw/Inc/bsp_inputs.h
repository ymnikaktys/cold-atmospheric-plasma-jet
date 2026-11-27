// bsp_inputs.h - PA15 trigger, PB11 btn, PB2/PB10 encoder, PB1 valve FSM (Rev 2.0 patched)

#ifndef BSP_INPUTS_H
#define BSP_INPUTS_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

#define ENC_COUNTS_PER_DETENT   4       // 4 = full-cycle, 2 = half-cycle
#define ENC_INVERT_DIR          0

#define TRIG_DEBOUNCE_PRESS_MS  15UL
#define TRIG_DEBOUNCE_REL_MS    3UL
#define BTN_DEBOUNCE_MS         20UL    // R4=1k + C6=100nF (tau=0.1ms)
#define BTN_LONG_PRESS_MS       700UL

// 0520D coil thermal model (6V @ 8.7V = 2.1x): 1x heat (lock 15s), 3x cool (5s)
#define VALVE_MAX_HEAT_MS       15000UL
#define VALVE_COOL_MULT         3UL
#define VALVE_PREFLOW_MS        150UL

#define VALVE_PULSE_MIN_MS      50UL
#define VALVE_PULSE_MAX_MS      1000UL
#define VALVE_PULSE_STEP_MS     25UL
#define VALVE_PULSE_DEFAULT_MS  150UL

#define STEP1_UVLO_LOCK_VALVE   1       // 0 for <6.6V bench PSU test
#define UVLO_DEBOUNCE_MS        200UL
#define UVLO_HYST_MV            150UL

typedef enum {
    VALVE_MODE_HOLD = 0,
    VALVE_MODE_PULSE,
    VALVE_MODE_SEQ,
    VALVE_MODE_COUNT
} valve_mode_t;

typedef enum {
    VSTATE_IDLE = 0,
    VSTATE_PREFLOW,
    VSTATE_OPEN,
    VSTATE_POSTFLOW,
    VSTATE_COOL
} valve_state_t;

typedef enum {
    BTN_EVT_NONE = 0,
    BTN_EVT_SHORT,
    BTN_EVT_LONG
} btn_event_t;

typedef struct {
    valve_mode_t  mode;
    valve_state_t vstate;
    uint32_t      pulse_ms;
    uint32_t      postflow_ms;
    uint32_t      heat_ms;
    uint32_t      cool_rem_ms;
    uint32_t      valve_cnt;
    uint32_t      exti15_cnt;
    uint32_t      exti11_cnt;
    int32_t       enc_pos;
    int32_t       enc_raw;
    uint8_t       pb1_state;    // Q5 gate (0=closed, 1=open)
    uint8_t       pa15_level;   // 1=idle, 0=pressed
    uint8_t       pb11_level;   // 1=idle, 0=pressed
    uint8_t       enc_ab_bits;  // [1]=PB2 (A), [0]=PB10 (B)
    bool          trig_active;
    bool          uvlo;
} io_state_t;

void bsp_inputs_init(void);
void bsp_inputs_update(uint64_t now_ms, uint32_t vbat_mv);
const io_state_t *bsp_inputs_get(void);

int32_t bsp_enc_take_detents(void);
btn_event_t bsp_btn_take_event(void);
void bsp_valve_next_mode(void);
void bsp_valve_adjust_param(int32_t detents);
void bsp_valve_set_enable(bool enable);

static inline void bsp_solenoid_set(bool open) {
    GPIOB->BSRR = open ? GPIO_BSRR_BS1 : GPIO_BSRR_BR1;
}

#endif // BSP_INPUTS_H
