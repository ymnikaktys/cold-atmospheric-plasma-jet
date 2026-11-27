// bsp_clock.h
// 170 MHz PLL, SysTick & IWDG watchdog
// Author: kaktys

#ifndef BSP_CLOCK_H
#define BSP_CLOCK_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

#define BSP_SYSCLK_HZ           170000000UL
#define BSP_SYSCLK_MHZ          170UL
#define BSP_SYSTICK_FREQ_HZ     1000UL

// NVIC priorities (0 = highest, 15 = lowest)
#define BSP_NVIC_PRIO_OVP_FLT   0UL  // OVP (COMP1->HRTIM FLT4 / ADC1 AWD2) - instant PWM kill
#define BSP_NVIC_PRIO_HRTIM_MST 2UL  // ZVS zero-cross sync stop (CCM SRAM)
#define BSP_NVIC_PRIO_EXTI_IO   4UL  // EXTI15_10: PA15 fire trigger & PB11 enc btn
#define BSP_NVIC_PRIO_SYSTICK   6UL  // 1 ms tick & 1 kHz encoder poll (PB2/PB10)

#define BSP_CLK_TIMEOUT_HSI     50000UL
#define BSP_CLK_TIMEOUT_PWR     50000UL
#define BSP_CLK_TIMEOUT_FLASH   50000UL
#define BSP_CLK_TIMEOUT_PLL     100000UL
#define BSP_CLK_TIMEOUT_SWS     100000UL

typedef enum {
    BSP_CLK_OK = 0,
    BSP_CLK_ERR_PWR_VOS_TIMEOUT,
    BSP_CLK_ERR_FLASH_LATENCY_TIMEOUT,
    BSP_CLK_ERR_HSI_TIMEOUT,
    BSP_CLK_ERR_PLL_STOP_TIMEOUT,
    BSP_CLK_ERR_PLL_LOCK_TIMEOUT,
    BSP_CLK_ERR_SWS_SWITCH_TIMEOUT
} bsp_clk_status_t;

bsp_clk_status_t bsp_clock_init_170mhz(void);
void bsp_systick_init(void);
uint64_t systick_millis(void);
void delay_us(uint32_t us);

// IWDG watchdog (~1 ms tick from LSI/32, paused on SWD halt)
bool bsp_iwdg_was_reset(void);
void bsp_iwdg_init(uint32_t timeout_ms);

static inline void bsp_iwdg_kick(void) {
    IWDG->KR = 0xAAAAUL;
}

#endif // BSP_CLOCK_H
