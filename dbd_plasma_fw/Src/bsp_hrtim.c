// bsp_hrtim.c - HRTIM1 5.44 GHz, CCM SRAM VTOR, Adaptive ZVS Ping-Pong & SiC One-Shot

#include "bsp_hrtim.h"
#include "bsp_clock.h"

#define HRTIM_DLL_TIMEOUT   100000UL
#define CCM_ISR             __attribute__((section(".ccmram.text"), noinline, long_call, optimize("O2")))

extern uint32_t _siccmram;
extern uint32_t _sccmram;
extern uint32_t _eccmram;

// 128 words (512B aligned): 16 core + 102 STM32G474 IRQs
__attribute__((section(".ccmram.vtor"), aligned(512)))
static uint32_t s_ccm_vtor[128];

static volatile bool     s_dll_ok        = false;
static volatile bool     s_zvs_adaptive  = false;
static volatile bool     s_zvs_openloop  = false;
static volatile bool     s_zvs_stopping  = false;
static volatile bool     s_zvs_stop_req  = false;
static volatile bool     s_first_half    = false;
static volatile uint8_t  s_active_leg    = 0; // 0 = Q2 (OUT2/PA11), 1 = Q3 (OUT1/PA10)
static volatile uint16_t s_hw_rem        = 0; // 0 = continuous
static volatile uint16_t s_t_q2_ticks    = 0;
static volatile uint16_t s_t_q3_ticks    = 0;
static volatile uint32_t s_fb_cnt        = 0;
static volatile uint32_t s_burst_cnt     = 0;
static volatile uint32_t s_sic_cnt       = 0;
static volatile bool     s_fault_latched = false;

void bsp_vtor_to_ccmram(void) {
    // Copy .ccmram from Flash in case startup skips it
    const uint32_t *flash_src = &_siccmram;
    uint32_t       *ram_dst   = &_sccmram;
    while (ram_dst < &_eccmram) {
        *ram_dst++ = *flash_src++;
    }
    __DSB();

    // Always copy immutable vectors from FLASH_BASE (safe across soft-reset)
    const uint32_t *vtor_src = (const uint32_t *)FLASH_BASE;
    for (uint32_t i = 0; i < 128UL; i++) {
        s_ccm_vtor[i] = vtor_src[i];
    }
    SCB->VTOR = (uint32_t)s_ccm_vtor;
    __DSB();
    __ISB();
}

void HardFault_Handler(void) {
    if (RCC->APB2ENR & RCC_APB2ENR_HRTIM1EN) {
        HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
        HRTIM1->sMasterRegs.MCR  &= ~(HRTIM_MCR_TACEN | HRTIM_MCR_TBCEN);
    }
    if (RCC->AHB2ENR & RCC_AHB2ENR_GPIOBEN) {
        GPIOB->BSRR = GPIO_BSRR_BR1;
    }
    __DSB();
    while (1) {
        __NOP();
    }
}

bool bsp_hrtim_init(void) {
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR  |= RCC_APB2ENR_HRTIM1EN;
    __DSB();

    RCC->APB2RSTR |=  RCC_APB2RSTR_HRTIM1RST;
    __DSB();
    RCC->APB2RSTR &= ~RCC_APB2RSTR_HRTIM1RST;
    __DSB();

    // Initial DLL calibration (CAL and CALEN must not be set together - RM0440)
    HRTIM1->sCommonRegs.DLLCR = HRTIM_DLLCR_CAL;
    __DSB();

    uint32_t t = HRTIM_DLL_TIMEOUT;
    while (!(HRTIM1->sCommonRegs.ISR & HRTIM_ISR_DLLRDY)) {
        if (--t == 0) {
            s_dll_ok = false;
            return false;
        }
    }
    HRTIM1->sCommonRegs.ICR = HRTIM_ICR_DLLRDYC;

    // Periodic background cal: CALRTE=01b (2^17 / 170 MHz ~= 771 us)
    HRTIM1->sCommonRegs.DLLCR = HRTIM_DLLCR_CALEN | (1UL << HRTIM_DLLCR_CALRTE_Pos);
    __DSB();

    HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
    HRTIM1->sMasterRegs.MCR   = 0;
    __DSB();

    // EEV1 = COMP2_OUT (PA7/Q3), EEV2 = COMP4_OUT (PB0/Q2), Active High, Level, Sync (EEFxR1 blanking active)
    HRTIM1->sCommonRegs.EECR1 = (1UL << HRTIM_EECR1_EE1SRC_Pos) |
                                (0UL << HRTIM_EECR1_EE1POL_Pos) |
                                (0UL << HRTIM_EECR1_EE1SNS_Pos) |
                                (1UL << HRTIM_EECR1_EE2SRC_Pos) |
                                (0UL << HRTIM_EECR1_EE2POL_Pos) |
                                (0UL << HRTIM_EECR1_EE2SNS_Pos);

    // Faults disabled until Step 4 (COMP1 -> FLT4)
    HRTIM1->sCommonRegs.FLTINR1 = 0;
    HRTIM1->sCommonRegs.FLTINR2 = 0;
    HRTIM1->sCommonRegs.ICR     = HRTIM_ICR_FLT1C | HRTIM_ICR_FLT2C | HRTIM_ICR_FLT3C |
                                  HRTIM_ICR_FLT4C | HRTIM_ICR_FLT5C | HRTIM_ICR_FLT6C;

    // TIMA (PA8 / CHA1): SiC non-retriggerable one-shot, FAULT1 = 10b (force LOW)
    HRTIM_Timerx_TypeDef *tima = &HRTIM1->sTimerxRegs[0];
    tima->TIMxCR   = HRTIM_TIMCR_PREEN;
    tima->PERxR    = 1000U;
    tima->CMP1xR   = HRTIM_SIC_START_TICKS;
    tima->CMP2xR   = HRTIM_SIC_START_TICKS + HRTIM_SIC_DEF_TICKS;
    tima->SETx1R   = HRTIM_SET1R_CMP1;
    tima->RSTx1R   = HRTIM_RST1R_CMP2;
    tima->OUTxR    = (2UL << HRTIM_OUTR_FAULT1_Pos);
    tima->FLTxR    = 0;
    tima->TIMxDIER = 0;
    tima->TIMxICR  = 0xFFFFFFFFUL;

    // TIMB (PA10/CHB1 = Q3, PA11/CHB2 = Q2): DTEN=0 (50 ns overlap), FAULT1/2 = 10b (force LOW)
    HRTIM_Timerx_TypeDef *timb = &HRTIM1->sTimerxRegs[1];
    timb->TIMxCR   = HRTIM_TIMCR_CONT | HRTIM_TIMCR_PREEN;
    timb->REPxR    = 0;
    timb->PERxR    = HRTIM_ZVS_OPEN_PER_TICKS;
    timb->CMP1xR   = HRTIM_ZVS_OVERLAP_TICKS;
    timb->CMP2xR   = bsp_hrtim_us_x100_to_ticks(HRTIM_TMIN_DEF_X100);
    timb->SETx1R   = 0;
    timb->RSTx1R   = 0;
    timb->SETx2R   = 0;
    timb->RSTx2R   = 0;
    timb->RSTxR    = 0;
    timb->EEFxR1   = 0;
    timb->CPT1xCR  = 0;
    timb->CPT2xCR  = 0;
    timb->OUTxR    = (2UL << HRTIM_OUTR_FAULT1_Pos) | (2UL << HRTIM_OUTR_FAULT2_Pos);
    timb->FLTxR    = 0;
    timb->TIMxDIER = 0;
    timb->TIMxICR  = 0xFFFFFFFFUL;

    HRTIM1->sCommonRegs.CR2 = HRTIM_CR2_TASWU | HRTIM_CR2_TBSWU;
    __DSB();

    // PA8 (CHA1), PA10 (CHB1), PA11 (CHB2) -> AF13 Very High Speed (outputs idle LOW via ODISR)
    GPIOA->OTYPER  &= ~(GPIO_OTYPER_OT8 | GPIO_OTYPER_OT10 | GPIO_OTYPER_OT11);
    GPIOA->PUPDR   &= ~((3UL << (8 * 2)) | (3UL << (10 * 2)) | (3UL << (11 * 2)));
    GPIOA->OSPEEDR  = (GPIOA->OSPEEDR & ~((3UL << (8 * 2)) | (3UL << (10 * 2)) | (3UL << (11 * 2)))) |
                      (3UL << (8 * 2)) | (3UL << (10 * 2)) | (3UL << (11 * 2));

    uint32_t afr1 = GPIOA->AFR[1];
    afr1 &= ~((0xFUL << ((8 - 8) * 4)) | (0xFUL << ((10 - 8) * 4)) | (0xFUL << ((11 - 8) * 4)));
    afr1 |=  (13UL << ((8 - 8) * 4)) | (13UL << ((10 - 8) * 4)) | (13UL << ((11 - 8) * 4));
    GPIOA->AFR[1] = afr1;

    uint32_t moder_a = GPIOA->MODER;
    moder_a = (moder_a & ~(3UL << (8 * 2)))  | (2UL << (8 * 2));
    moder_a = (moder_a & ~(3UL << (10 * 2))) | (2UL << (10 * 2));
    moder_a = (moder_a & ~(3UL << (11 * 2))) | (2UL << (11 * 2));
    GPIOA->MODER = moder_a;
    __DSB();

    NVIC_ClearPendingIRQ(HRTIM1_FLT_IRQn);
    NVIC_SetPriority(HRTIM1_FLT_IRQn, BSP_NVIC_PRIO_OVP_FLT);
    NVIC_EnableIRQ(HRTIM1_FLT_IRQn);

    NVIC_ClearPendingIRQ(HRTIM1_TIMB_IRQn);
    NVIC_SetPriority(HRTIM1_TIMB_IRQn, BSP_NVIC_PRIO_HRTIM_MST);
    NVIC_EnableIRQ(HRTIM1_TIMB_IRQn);

    s_dll_ok = true;
    return true;
}

void bsp_hrtim_kill_all(void) {
    HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
    HRTIM1->sMasterRegs.MCR  &= ~(HRTIM_MCR_TACEN | HRTIM_MCR_TBCEN);

    HRTIM_Timerx_TypeDef *tima = &HRTIM1->sTimerxRegs[0];
    HRTIM_Timerx_TypeDef *timb = &HRTIM1->sTimerxRegs[1];

    timb->TIMxDIER = 0;
    tima->TIMxDIER = 0;
    __DSB();
    NVIC_ClearPendingIRQ(HRTIM1_TIMB_IRQn);

    tima->SETx1R  = 0;
    tima->RSTx1R  = HRTIM_RST1R_SRT;
    tima->RSTx1R  = 0;
    tima->TIMxICR = 0xFFFFFFFFUL;

    timb->SETx1R  = 0;
    timb->SETx2R  = 0;
    timb->RSTx1R  = HRTIM_RST1R_SRT;
    timb->RSTx2R  = HRTIM_RST2R_SRT;
    timb->RSTx1R  = 0;
    timb->RSTx2R  = 0;
    timb->RSTxR   = 0;
    timb->TIMxICR = 0xFFFFFFFFUL;

    s_zvs_adaptive = false;
    s_zvs_openloop = false;
    s_zvs_stopping = false;
    s_zvs_stop_req = false;
    __DSB();
}

void bsp_hrtim_zvs_openloop_start(void) {
    if (!s_dll_ok || s_fault_latched || s_zvs_openloop) return;

    bsp_hrtim_kill_all();

    HRTIM_Timerx_TypeDef *timb = &HRTIM1->sTimerxRegs[1];

    // Q2 (OUT2/PA11): SET @ PER, RST @ CMP1 (half + 50 ns)
    // Q3 (OUT1/PA10): SET @ CMP2 (half), RST @ CMP3 (50 ns)
    timb->TIMxCR   = HRTIM_TIMCR_CONT | HRTIM_TIMCR_PREEN;
    timb->PERxR    = HRTIM_ZVS_OPEN_PER_TICKS;
    timb->CMP1xR   = HRTIM_ZVS_OPEN_HALF_TICKS + HRTIM_ZVS_OVERLAP_TICKS;
    timb->CMP2xR   = HRTIM_ZVS_OPEN_HALF_TICKS;
    timb->CMP3xR   = HRTIM_ZVS_OVERLAP_TICKS;
    timb->EEFxR1   = 0;
    timb->CPT1xCR  = 0;
    timb->CPT2xCR  = 0;
    timb->RSTxR    = 0;
    timb->TIMxDIER = 0;

    HRTIM1->sCommonRegs.CR2 = HRTIM_CR2_TBSWU | HRTIM_CR2_TBRST;
    __DSB();
    timb->TIMxICR = 0xFFFFFFFFUL;

    // Initial state: Q2 HIGH, Q3 LOW
    timb->SETx2R = HRTIM_SET2R_PER  | HRTIM_SET2R_SST;
    timb->RSTx2R = HRTIM_RST2R_CMP1;
    timb->SETx1R = HRTIM_SET1R_CMP2;
    timb->RSTx1R = HRTIM_RST1R_CMP3 | HRTIM_RST1R_SRT;

    s_zvs_openloop = true;
    HRTIM1->sCommonRegs.OENR = HRTIM_OENR_TB1OEN | HRTIM_OENR_TB2OEN;
    HRTIM1->sMasterRegs.MCR |= HRTIM_MCR_TBCEN;
    __DSB();
}

bool bsp_hrtim_zvs_adaptive_start(uint16_t t_min_x100, uint16_t t_max_x100, uint16_t half_waves) {
    if (!s_dll_ok || s_fault_latched) return false;
    if (s_zvs_adaptive || s_zvs_openloop) return false;

    if (t_min_x100 < HRTIM_TMIN_MIN_X100) t_min_x100 = HRTIM_TMIN_MIN_X100;
    if (t_min_x100 > HRTIM_TMIN_MAX_X100) t_min_x100 = HRTIM_TMIN_MAX_X100;
    if (t_max_x100 < HRTIM_TMAX_MIN_X100) t_max_x100 = HRTIM_TMAX_MIN_X100;
    if (t_max_x100 > HRTIM_TMAX_MAX_X100) t_max_x100 = HRTIM_TMAX_MAX_X100;

    uint16_t t_min_ticks = bsp_hrtim_us_x100_to_ticks(t_min_x100);
    uint16_t t_max_ticks = bsp_hrtim_us_x100_to_ticks(t_max_x100);
    if (t_max_ticks <= (t_min_ticks + 544U)) {
        t_max_ticks = t_min_ticks + 544U;
    }

    HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
    HRTIM1->sMasterRegs.MCR  &= ~(HRTIM_MCR_TACEN | HRTIM_MCR_TBCEN);

    HRTIM_Timerx_TypeDef *timb = &HRTIM1->sTimerxRegs[1];
    timb->TIMxDIER = 0;
    timb->TIMxCR   = HRTIM_TIMCR_CONT | HRTIM_TIMCR_PREEN;
    timb->REPxR    = 0;

    // 1 TIMB cycle = 1 half-wave: CMP1=50ns overlap/ISR, CMP2=blanking, PER=fallback
    timb->CMP1xR = HRTIM_ZVS_OVERLAP_TICKS;
    timb->CMP2xR = t_min_ticks;
    timb->PERxR  = t_max_ticks;

    // Blanking 0010b: block EEV1 & EEV2 from reset/roll-over until CMP2
    timb->EEFxR1 = (2UL << HRTIM_EEFR1_EE1FLTR_Pos) |
                   (2UL << HRTIM_EEFR1_EE2FLTR_Pos);

    timb->CPT1xCR = HRTIM_CPT1CR_EXEV1CPT;
    timb->CPT2xCR = HRTIM_CPT2CR_EXEV2CPT;

    // Force Q3 LOW, Q2 HIGH
    timb->SETx1R = 0;
    timb->SETx2R = 0;
    timb->RSTx1R = HRTIM_RST1R_SRT;
    timb->RSTx2R = 0;
    timb->SETx2R = HRTIM_SET2R_SST;
    timb->RSTx1R = 0;
    timb->SETx2R = 0;
    timb->RSTxR  = 0;

    // TBSWU loads preload regs; TBRST triggers hardware reset so EEFxR1 blanking arms on Cycle 0
    HRTIM1->sCommonRegs.CR2 = HRTIM_CR2_TBSWU | HRTIM_CR2_TBRST;
    __DSB();
    timb->TIMxICR = 0xFFFFFFFFUL;
    NVIC_ClearPendingIRQ(HRTIM1_TIMB_IRQn);

    s_active_leg   = 0;
    s_hw_rem       = half_waves;
    s_first_half   = true;
    s_zvs_stop_req = false;
    s_zvs_stopping = false;
    s_zvs_adaptive = true;
    if (half_waves > 0) {
        s_fb_cnt = 0;
    }

    timb->TIMxDIER = HRTIM_TIMDIER_CMP1IE;
    __DSB();

    HRTIM1->sCommonRegs.OENR = HRTIM_OENR_TB1OEN | HRTIM_OENR_TB2OEN;
    HRTIM1->sMasterRegs.MCR |= HRTIM_MCR_TBCEN;
    __DSB();
    return true;
}

void bsp_hrtim_zvs_request_stop(void) {
    if (s_zvs_openloop) {
        bsp_hrtim_kill_all();
    } else if (s_zvs_adaptive) {
        s_zvs_stop_req = true;
    }
}

bool bsp_hrtim_sic_fire(uint16_t pulse_ticks) {
    if (!s_dll_ok || s_fault_latched || s_zvs_adaptive || s_zvs_openloop) {
        return false;
    }

    if (pulse_ticks < HRTIM_SIC_MIN_TICKS) pulse_ticks = HRTIM_SIC_MIN_TICKS;
    if (pulse_ticks > HRTIM_SIC_MAX_TICKS) pulse_ticks = HRTIM_SIC_MAX_TICKS;

    HRTIM_Timerx_TypeDef *tima = &HRTIM1->sTimerxRegs[0];

    HRTIM1->sMasterRegs.MCR &= ~HRTIM_MCR_TACEN;
    tima->CMP1xR  = HRTIM_SIC_START_TICKS;
    tima->CMP2xR  = (uint16_t)(HRTIM_SIC_START_TICKS + pulse_ticks);
    tima->SETx1R  = HRTIM_SET1R_CMP1;
    tima->RSTx1R  = HRTIM_RST1R_CMP2 | HRTIM_RST1R_SRT;
    tima->CNTxR   = 0;
    tima->TIMxICR = 0xFFFFFFFFUL;

    HRTIM1->sCommonRegs.CR2 = HRTIM_CR2_TASWU;
    __DSB();

    HRTIM1->sCommonRegs.OENR = HRTIM_OENR_TA1OEN;
    HRTIM1->sMasterRegs.MCR |= HRTIM_MCR_TACEN;
    __DSB();

    // CONT=0 one-shot starts on software reset trigger
    HRTIM1->sCommonRegs.CR2 = HRTIM_CR2_TARST;
    __DSB();

    s_sic_cnt++;
    return true;
}

void bsp_hrtim_get_stats(hrtim_stats_t *out) {
    uint16_t q2  = s_t_q2_ticks;
    uint16_t q3  = s_t_q3_ticks;
    uint32_t per = (uint32_t)q2 + (uint32_t)q3;

    out->t_q2_ticks    = q2;
    out->t_q3_ticks    = q3;
    out->t_q2_ns       = bsp_hrtim_ticks_to_ns(q2);
    out->t_q3_ns       = bsp_hrtim_ticks_to_ns(q3);
    out->freq_khz      = (q2 > 100U && q3 > 100U) ? ((5440000UL + (per / 2UL)) / per) : 0UL;
    out->fb_cnt        = s_fb_cnt;
    out->burst_cnt     = s_burst_cnt;
    out->sic_cnt       = s_sic_cnt;
    out->zvs_running   = s_zvs_adaptive || s_zvs_openloop;
    out->fault_latched = s_fault_latched;
    out->dll_ok        = s_dll_ok;
}

void bsp_hrtim_reset_counters(void) {
    s_fb_cnt     = 0;
    s_burst_cnt  = 0;
    s_sic_cnt    = 0;
    s_t_q2_ticks = 0;
    s_t_q3_ticks = 0;
}

// --- 0-WS CCM SRAM ISRs ---

CCM_ISR void HRTIM1_TIMB_IRQHandler(void) {
    HRTIM_Timerx_TypeDef *timb = &HRTIM1->sTimerxRegs[1];
    uint32_t isr = timb->TIMxISR;

    timb->TIMxICR = isr & (HRTIM_TIMICR_CMP1C | HRTIM_TIMICR_REPC | HRTIM_TIMICR_RSTC |
                           HRTIM_TIMICR_CPT1C | HRTIM_TIMICR_CPT2C);

    // Final synchronous zero-cross stop completed
    if (s_zvs_stopping) {
        if (isr & (HRTIM_TIMISR_RST | HRTIM_TIMISR_REP)) {
            uint16_t dur;
            if (isr & HRTIM_TIMISR_REP) {
                s_fb_cnt++;
                dur = (uint16_t)timb->PERxR;
            } else {
                dur = (s_active_leg == 0) ? (uint16_t)timb->CPT1xR : (uint16_t)timb->CPT2xR;
            }
            if (s_active_leg == 0) s_t_q2_ticks = dur;
            else                   s_t_q3_ticks = dur;

            HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
            HRTIM1->sMasterRegs.MCR  &= ~HRTIM_MCR_TBCEN;

            timb->TIMxDIER = 0;
            timb->SETx1R   = 0;
            timb->SETx2R   = 0;
            timb->RSTx1R   = 0;
            timb->RSTx2R   = 0;
            timb->RSTxR    = 0;

            s_zvs_stopping = false;
            s_zvs_adaptive = false;
            s_zvs_stop_req = false;
            s_burst_cnt++;
        }
        return;
    }

    if (!(isr & HRTIM_TIMISR_CMP1)) {
        return;
    }

    // Latch duration of the half-wave that just finished
    if (s_first_half) {
        s_first_half = false;
    } else if (s_active_leg == 1) {
        if (isr & HRTIM_TIMISR_REP) {
            s_fb_cnt++;
            s_t_q2_ticks = (uint16_t)timb->PERxR;
        } else if (isr & HRTIM_TIMISR_CPT1) {
            s_t_q2_ticks = (uint16_t)timb->CPT1xR;
        }
    } else {
        if (isr & HRTIM_TIMISR_REP) {
            s_fb_cnt++;
            s_t_q3_ticks = (uint16_t)timb->PERxR;
        } else if (isr & HRTIM_TIMISR_CPT2) {
            s_t_q3_ticks = (uint16_t)timb->CPT2xR;
        }
    }

    bool stop_now = s_zvs_stop_req;
    if (s_hw_rem > 0) {
        if (s_hw_rem <= 1U) {
            stop_now = true;
        } else {
            s_hw_rem--;
        }
    }

    if (stop_now) {
        timb->SETx1R = 0;
        timb->SETx2R = 0;
        if (s_active_leg == 0) {
            timb->RSTx1R = 0;
            timb->RSTx2R = HRTIM_RST2R_EXTVNT1 | HRTIM_RST2R_PER;
            timb->RSTxR  = HRTIM_RSTR_EXTEVNT1;
        } else {
            timb->RSTx2R = 0;
            timb->RSTx1R = HRTIM_RST1R_EXTVNT2 | HRTIM_RST1R_PER;
            timb->RSTxR  = HRTIM_RSTR_EXTEVNT2;
        }
        s_zvs_stopping = true;
        timb->TIMxICR  = HRTIM_TIMICR_RSTC | HRTIM_TIMICR_REPC;
        timb->TIMxDIER = HRTIM_TIMDIER_RSTIE | HRTIM_TIMDIER_REPIE;
        return;
    }

    // Arm next leg inside blanked window (t < CMP2)
    if (s_active_leg == 0) {
        timb->SETx2R = 0;
        timb->RSTx1R = 0;
        timb->SETx1R = HRTIM_SET1R_EXTVNT1 | HRTIM_SET1R_PER;
        timb->RSTx2R = HRTIM_RST2R_CMP1;
        timb->RSTxR  = HRTIM_RSTR_EXTEVNT1;
        s_active_leg = 1;
    } else {
        timb->SETx1R = 0;
        timb->RSTx2R = 0;
        timb->SETx2R = HRTIM_SET2R_EXTVNT2 | HRTIM_SET2R_PER;
        timb->RSTx1R = HRTIM_RST1R_CMP1;
        timb->RSTxR  = HRTIM_RSTR_EXTEVNT2;
        s_active_leg = 0;
    }
}

CCM_ISR void HRTIM1_FLT_IRQHandler(void) {
    HRTIM1->sCommonRegs.ODISR = HRTIM_ODISR_TA1ODIS | HRTIM_ODISR_TB1ODIS | HRTIM_ODISR_TB2ODIS;
    HRTIM1->sMasterRegs.MCR  &= ~(HRTIM_MCR_TACEN | HRTIM_MCR_TBCEN);
    GPIOB->BSRR               = GPIO_BSRR_BR1;

    HRTIM1->sCommonRegs.ICR = HRTIM_ICR_FLT1C | HRTIM_ICR_FLT2C | HRTIM_ICR_FLT3C |
                              HRTIM_ICR_FLT4C | HRTIM_ICR_FLT5C | HRTIM_ICR_FLT6C;
    s_zvs_adaptive  = false;
    s_zvs_openloop  = false;
    s_zvs_stopping  = false;
    s_fault_latched = true;
}
