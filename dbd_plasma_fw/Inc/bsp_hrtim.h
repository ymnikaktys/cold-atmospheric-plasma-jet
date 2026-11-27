// bsp_hrtim.h - HRTIM1 5.44 GHz: TIMA (PA8 SiC One-Shot), TIMB (PA10/PA11 Adaptive ZVS)

#ifndef BSP_HRTIM_H
#define BSP_HRTIM_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

// 170 MHz * 32 = 5.44 GHz (183.82 ps/tick, 5440 ticks/us)
#define HRTIM_TICKS_PER_US          5440UL

// TIMA (PA8 / CHA1): CMP1=128 (>= 0x60 RM0440 min), CMP2 = 128 + pulse_ticks
#define HRTIM_SIC_START_TICKS       128U
#define HRTIM_SIC_MIN_TICKS         54U     // ~10.0 ns
#define HRTIM_SIC_MAX_TICKS         109U    // ~20.0 ns
#define HRTIM_SIC_DEF_TICKS         76U     // ~14.0 ns

// TIMB (PA10/CHB1 = Q3, PA11/CHB2 = Q2)
#define HRTIM_ZVS_OVERLAP_TICKS     272U    // 50.0 ns
#define HRTIM_ZVS_OPEN_PER_TICKS    15768U  // 345.0 kHz (Step 2A)
#define HRTIM_ZVS_OPEN_HALF_TICKS   7884U   // 1.449 us

// Adaptive ZVS bounds in 0.01 us units (60 = 0.60 us, 300 = 3.00 us)
#define HRTIM_TMIN_MIN_X100         50U
#define HRTIM_TMIN_MAX_X100         110U
#define HRTIM_TMIN_DEF_X100         60U
#define HRTIM_TMIN_COMBAT_X100      90U

#define HRTIM_TMAX_MIN_X100         150U
#define HRTIM_TMAX_MAX_X100         400U
#define HRTIM_TMAX_DEF_X100         300U
#define HRTIM_TMAX_COMBAT_X100      165U

#define HRTIM_BURST_MIN_HW          20U
#define HRTIM_BURST_MAX_HW          120U
#define HRTIM_BURST_DEF_HW          60U

typedef struct {
    uint16_t t_q2_ticks;
    uint16_t t_q3_ticks;
    uint32_t t_q2_ns;
    uint32_t t_q3_ns;
    uint32_t freq_khz;
    uint32_t fb_cnt;
    uint32_t burst_cnt;
    uint32_t sic_cnt;
    bool     zvs_running;
    bool     fault_latched;
    bool     dll_ok;
} hrtim_stats_t;

void bsp_vtor_to_ccmram(void);
bool bsp_hrtim_init(void);
void bsp_hrtim_kill_all(void);

void bsp_hrtim_zvs_openloop_start(void);
bool bsp_hrtim_zvs_adaptive_start(uint16_t t_min_x100, uint16_t t_max_x100, uint16_t half_waves);
void bsp_hrtim_zvs_request_stop(void);
bool bsp_hrtim_sic_fire(uint16_t pulse_ticks);

void bsp_hrtim_get_stats(hrtim_stats_t *out);
void bsp_hrtim_reset_counters(void);

static inline uint16_t bsp_hrtim_us_x100_to_ticks(uint16_t us_x100) {
    return (uint16_t)(((uint32_t)us_x100 * 544UL + 5UL) / 10UL);
}

static inline uint32_t bsp_hrtim_ticks_to_ns(uint16_t ticks) {
    return ((uint32_t)ticks * 1000UL + 2720UL) / 5440UL;
}

#endif // BSP_HRTIM_H
