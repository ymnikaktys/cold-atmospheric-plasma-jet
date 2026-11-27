// bsp_adc_bat.h - 2S LiHV VBAT & live VDDA telemetry (ADC1_IN1 + VREFINT)

#ifndef BSP_ADC_BAT_H
#define BSP_ADC_BAT_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

// PA0 divider: R3 = 100k, R1 = 47.5k -> (147.5 / 47.5) = 59 / 19
#define BAT_DIV_NUM             59UL
#define BAT_DIV_DEN             19UL
#define BAT_CAL_OFFSET_MV       0
#define BAT_VDDA_FALLBACK_MV    3233UL  // measured MP2315 rail

#define BAT_UVLO_MV             6600UL
#define BAT_FULL_MV             8700UL

typedef struct {
    uint32_t vbat_mv;
    uint32_t vdda_mv;
    uint16_t raw_bat;
    uint16_t raw_vref;
    bool     ok;
} bat_telemetry_t;

bool bsp_adc_bat_init(void);
void bsp_adc_bat_update(uint64_t now_ms);
const bat_telemetry_t *bsp_adc_bat_get(void);

#endif // BSP_ADC_BAT_H
