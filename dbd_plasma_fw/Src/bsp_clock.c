// bsp_clock.c
// 170 MHz PLL bring-up, lock-free SysTick & IWDG watchdog
// Author: kaktys

#include "bsp_clock.h"

static volatile uint32_t g_systick_ms_low = 0;
static volatile uint32_t g_systick_ms_high = 0;
static bool s_iwdg_reset_flag = false;

// Empty fallback so bsp_clock.c builds even without bsp_inputs.c
__attribute__((weak)) void bsp_inputs_systick_1khz(void) {}

static inline void bsp_fpu_enable(void) {
    // Enable CP10 & CP11 (hardware float)
    SCB->CPACR |= (3UL << (10 * 2)) | (3UL << (11 * 2));
    __DSB();
    __ISB();
}

bsp_clk_status_t bsp_clock_init_170mhz(void) {
    uint32_t timeout;

    // Save IWDG reset flag before clearing all reset flags
    if (RCC->CSR & RCC_CSR_IWDGRSTF) {
        s_iwdg_reset_flag = true;
    }
    RCC->CSR |= RCC_CSR_RMVF;

    bsp_fpu_enable();
    NVIC_SetPriorityGrouping(3); // 4 bits preemption (0..15), 0 subpriority

    // Enable PWR clock & switch core regulator to Range 1 (VOS = 01b)
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    __DSB();

    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS_Msk) | (1UL << PWR_CR1_VOS_Pos);
    __DSB();

    timeout = BSP_CLK_TIMEOUT_PWR;
    while (PWR->SR2 & PWR_SR2_VOSF) {
        if (--timeout == 0) return BSP_CLK_ERR_PWR_VOS_TIMEOUT;
    }

    // Range 1 Boost Mode (R1MODE = 0), needed for >150 MHz on G4
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    __DSB();

    // Flash: 4 wait states + caches + prefetch for 170 MHz
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY_Msk) |
                 FLASH_ACR_LATENCY_4WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN |
                 FLASH_ACR_PRFTEN | FLASH_ACR_DBG_SWEN;
    __DSB();
    __ISB();

    timeout = BSP_CLK_TIMEOUT_FLASH;
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != FLASH_ACR_LATENCY_4WS) {
        if (--timeout == 0) return BSP_CLK_ERR_FLASH_LATENCY_TIMEOUT;
    }

    // Enable HSI16 and wait until ready
    RCC->CR |= RCC_CR_HSION;
    __DSB();

    timeout = BSP_CLK_TIMEOUT_HSI;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {
        if (--timeout == 0) return BSP_CLK_ERR_HSI_TIMEOUT;
    }

    // Stop PLL before changing dividers
    RCC->CR &= ~RCC_CR_PLLON;
    __DSB();

    timeout = BSP_CLK_TIMEOUT_PLL;
    while (RCC->CR & RCC_CR_PLLRDY) {
        if (--timeout == 0) return BSP_CLK_ERR_PLL_STOP_TIMEOUT;
    }

    // PLL: 16 MHz / 4 * 85 / 2 = 170 MHz (VCO = 340 MHz)
    RCC->PLLCFGR = (2UL << RCC_PLLCFGR_PLLSRC_Pos) | // HSI16
                   (3UL << RCC_PLLCFGR_PLLM_Pos)   | // /4
                   (85UL << RCC_PLLCFGR_PLLN_Pos)  | // *85
                   (0UL << RCC_PLLCFGR_PLLR_Pos)   | // /2
                   RCC_PLLCFGR_PLLREN;
    __DSB();

    // Start PLL and wait for lock
    RCC->CR |= RCC_CR_PLLON;
    __DSB();

    timeout = BSP_CLK_TIMEOUT_PLL;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
        if (--timeout == 0) return BSP_CLK_ERR_PLL_LOCK_TIMEOUT;
    }

    // RM0440 step-up: jump to AHB/2 (85 MHz) first so LDO doesn't dip
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk)) |
                RCC_CFGR_HPRE_DIV2  |
                RCC_CFGR_PPRE1_DIV1 |
                RCC_CFGR_PPRE2_DIV1;
    __DSB();

    // Switch SYSCLK to PLL
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    __DSB();
    __ISB();

    timeout = BSP_CLK_TIMEOUT_SWS;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) {
        if (--timeout == 0) return BSP_CLK_ERR_SWS_SWITCH_TIMEOUT;
    }

    // >1 us settle time at 85 MHz
    for (volatile uint32_t i = 0; i < 200; i++) {
        __NOP();
    }

    // Full speed: HCLK = 170 MHz (HPRE = /1)
    RCC->CFGR &= ~RCC_CFGR_HPRE_Msk;
    __DSB();
    __ISB();

    return BSP_CLK_OK;
}

void bsp_systick_init(void) {
    SysTick->CTRL = 0;
    SysTick->LOAD = (BSP_SYSCLK_HZ / BSP_SYSTICK_FREQ_HZ) - 1UL;
    SysTick->VAL  = 0;

    NVIC_SetPriority(SysTick_IRQn, BSP_NVIC_PRIO_SYSTICK);

    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
    __DSB();
    __ISB();
}

// Lock-free 64-bit read (never disables IRQs)
uint64_t systick_millis(void) {
    uint32_t hi1, lo, hi2;
    uint32_t guard = 10;

    do {
        hi1 = g_systick_ms_high;
        lo  = g_systick_ms_low;
        hi2 = g_systick_ms_high;
    } while ((hi1 != hi2) && (--guard > 0));

    return ((uint64_t)hi2 << 32) | lo;
}

// Polling microsecond delay using SysTick->VAL
void delay_us(uint32_t us) {
    if (us == 0) return;

    const uint32_t reload = SysTick->LOAD + 1UL;
    uint64_t total_ticks = (uint64_t)us * BSP_SYSCLK_MHZ;
    uint64_t elapsed = 0;
    uint32_t last_val = SysTick->VAL;
    uint32_t max_loops = (us * 256UL) + 1000UL;

    while ((elapsed < total_ticks) && (--max_loops > 0)) {
        uint32_t now_val = SysTick->VAL;
        if (now_val != last_val) {
            if (now_val < last_val) {
                elapsed += (last_val - now_val);
            } else {
                elapsed += (reload - now_val + last_val); // counter wrapped
            }
            last_val = now_val;
        }
    }
}

bool bsp_iwdg_was_reset(void) {
    return s_iwdg_reset_flag;
}

void bsp_iwdg_init(uint32_t timeout_ms) {
    if (timeout_ms < 20)   timeout_ms = 20;
    if (timeout_ms > 4095) timeout_ms = 4095;

    // Pause watchdog when halted in ST-Link debugger
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;

    IWDG->KR  = 0xCCCCUL; // start IWDG (enables LSI ~32 kHz)
    IWDG->KR  = 0x5555UL; // unlock PR & RLR
    IWDG->PR  = 3;        // /32 prescaler -> ~1 ms per tick
    IWDG->RLR = timeout_ms;

    uint32_t t = 100000;
    while (IWDG->SR && (--t > 0)) {
        __NOP();
    }
    IWDG->KR = 0xAAAAUL; // reload downcounter
}

void SysTick_Handler(void) {
    uint32_t next_low = g_systick_ms_low + 1UL;
    g_systick_ms_low = next_low;
    if (next_low == 0) {
        g_systick_ms_high++;
    }
    bsp_inputs_systick_1khz();
}
