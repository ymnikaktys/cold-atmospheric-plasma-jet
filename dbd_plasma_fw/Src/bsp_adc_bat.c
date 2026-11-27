// bsp_adc_bat.c - ADC1 @ 42.5 MHz (HCLK/4), VREFINT VDDA comp, 1/8 EMA

#include "bsp_adc_bat.h"
#include "bsp_clock.h"

#define VREFINT_CAL_ADDR        ((const volatile uint16_t *)0x1FFF75AAUL) // 3.0V, 30C (DS12288)
#define ADC_CH_BAT              1UL     // PA0
#define ADC_CH_VREFINT          18UL
#define ADC_TIMEOUT             50000UL
#define BAT_SAMPLE_PERIOD_MS    20ULL

static bat_telemetry_t s_bat = {0};
static uint64_t s_last_sample_ms = 0;
static uint32_t s_vbat_ema_x8    = 0;
static uint32_t s_vdda_ema_x8    = 0;
static bool     s_ema_seeded     = false;

static bool adc1_read_ch(uint32_t ch, uint16_t *out) {
    ADC1->SQR1 = (0UL << ADC_SQR1_L_Pos) | (ch << ADC_SQR1_SQ1_Pos);
    ADC1->ISR  = ADC_ISR_EOC | ADC_ISR_EOS;
    ADC1->CR  |= ADC_CR_ADSTART;

    uint32_t t = ADC_TIMEOUT;
    while (!(ADC1->ISR & ADC_ISR_EOC)) {
        if (--t == 0) return false;
    }

    *out = (uint16_t)(ADC1->DR & 0x0FFFUL);
    return true;
}

static uint32_t compute_vdda_mv(uint16_t raw_vref) {
    uint16_t vref_cal = *VREFINT_CAL_ADDR;
    if (raw_vref >= 1100U && raw_vref <= 2600U && vref_cal >= 1400U && vref_cal <= 1900U) {
        return (3000UL * (uint32_t)vref_cal + (raw_vref / 2UL)) / raw_vref;
    }
    return BAT_VDDA_FALLBACK_MV;
}

static uint32_t compute_vbat_mv(uint16_t raw_bat, uint32_t vdda_mv) {
    // max num = 4095 * 3600 * 59 = 8.7e8, fits in uint32_t
    const uint32_t den = 4095UL * BAT_DIV_DEN;
    uint32_t num = (uint32_t)raw_bat * vdda_mv * BAT_DIV_NUM;
    int32_t calc = (int32_t)((num + (den / 2UL)) / den) + BAT_CAL_OFFSET_MV;
    return (calc > 0) ? (uint32_t)calc : 0UL;
}

static void bat_sample_now(void) {
    uint16_t raw_vref, raw_bat;
    if (!adc1_read_ch(ADC_CH_VREFINT, &raw_vref)) return;
    if (!adc1_read_ch(ADC_CH_BAT, &raw_bat))      return;

    s_bat.raw_vref = raw_vref;
    s_bat.raw_bat  = raw_bat;

    uint32_t vdda_mv = compute_vdda_mv(raw_vref);
    uint32_t vbat_mv = compute_vbat_mv(raw_bat, vdda_mv);

    if (!s_ema_seeded) {
        s_vdda_ema_x8 = vdda_mv << 3;
        s_vbat_ema_x8 = vbat_mv << 3;
        s_ema_seeded  = true;
    } else {
        s_vdda_ema_x8 = s_vdda_ema_x8 - (s_vdda_ema_x8 >> 3) + vdda_mv;
        s_vbat_ema_x8 = s_vbat_ema_x8 - (s_vbat_ema_x8 >> 3) + vbat_mv;
    }

    s_bat.vdda_mv = (s_vdda_ema_x8 + 4UL) >> 3;
    s_bat.vbat_mv = (s_vbat_ema_x8 + 4UL) >> 3;
}

bool bsp_adc_bat_init(void) {
    uint32_t t;

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_ADC12EN;
    __DSB();

    // PA0 -> Analog, no pull
    GPIOA->PUPDR &= ~(3UL << (0 * 2));
    GPIOA->MODER |=  (3UL << (0 * 2));

    if (ADC1->CR & ADC_CR_ADEN) {
        ADC1->CR |= ADC_CR_ADDIS;
        t = ADC_TIMEOUT;
        while (ADC1->CR & ADC_CR_ADEN) {
            if (--t == 0) { s_bat.ok = false; return false; }
        }
    }

    // HCLK/4 = 42.5 MHz + VREFINT
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE_Msk) |
                        (3UL << ADC_CCR_CKMODE_Pos) |
                        ADC_CCR_VREFEN;
    __DSB();

    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |=  ADC_CR_ADVREGEN;
    delay_us(30); // t_ADCVREG_STUP >= 20 us

    ADC1->DIFSEL = 0;
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |=  ADC_CR_ADCAL;
    t = ADC_TIMEOUT;
    while (ADC1->CR & ADC_CR_ADCAL) {
        if (--t == 0) { s_bat.ok = false; return false; }
    }
    delay_us(2); // >= 4 ADC clocks before ADEN

    ADC1->CFGR  = ADC_CFGR_OVRMOD;
    // 640.5 cycles (~15 us) for VREFINT & 32k divider
    ADC1->SMPR1 = (ADC1->SMPR1 & ~ADC_SMPR1_SMP1_Msk)  | (7UL << ADC_SMPR1_SMP1_Pos);
    ADC1->SMPR2 = (ADC1->SMPR2 & ~ADC_SMPR2_SMP18_Msk) | (7UL << ADC_SMPR2_SMP18_Pos);

    ADC1->ISR  = ADC_ISR_ADRDY;
    ADC1->CR  |= ADC_CR_ADEN;
    t = ADC_TIMEOUT;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) {
        if (--t == 0) { s_bat.ok = false; return false; }
    }

    // Discard 1st conversion, seed EMA with 4x average
    uint16_t dummy;
    (void)adc1_read_ch(ADC_CH_VREFINT, &dummy);

    uint32_t sum_vref = 0, sum_bat = 0;
    for (uint8_t i = 0; i < 4; i++) {
        uint16_t rv = 0, rb = 0;
        if (!adc1_read_ch(ADC_CH_VREFINT, &rv) || !adc1_read_ch(ADC_CH_BAT, &rb)) {
            s_bat.ok = false;
            return false;
        }
        sum_vref += rv;
        sum_bat  += rb;
    }

    s_bat.raw_vref = (uint16_t)((sum_vref + 2UL) >> 2);
    s_bat.raw_bat  = (uint16_t)((sum_bat  + 2UL) >> 2);
    s_bat.vdda_mv  = compute_vdda_mv(s_bat.raw_vref);
    s_bat.vbat_mv  = compute_vbat_mv(s_bat.raw_bat, s_bat.vdda_mv);
    s_vdda_ema_x8  = s_bat.vdda_mv << 3;
    s_vbat_ema_x8  = s_bat.vbat_mv << 3;
    s_ema_seeded   = true;

    s_last_sample_ms = systick_millis();
    s_bat.ok = true;
    return true;
}

void bsp_adc_bat_update(uint64_t now_ms) {
    if (!s_bat.ok) return;
    if ((now_ms - s_last_sample_ms) >= BAT_SAMPLE_PERIOD_MS) {
        s_last_sample_ms = now_ms;
        bat_sample_now();
    }
}

const bat_telemetry_t *bsp_adc_bat_get(void) {
    return &s_bat;
}
