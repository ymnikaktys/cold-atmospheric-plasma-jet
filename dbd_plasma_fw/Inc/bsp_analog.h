// bsp_analog.h - ZVS zero-cross comparators: COMP2 (PA7 -> EEV1), COMP4 (PB0 -> EEV2)

#ifndef BSP_ANALOG_H
#define BSP_ANALOG_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>

// Inverted vs 1/4 VREFINT (~0.303V, ~3.33V at drains): 1 = drain low (ZVS ok)
void bsp_analog_zvs_init(void);

static inline bool bsp_comp2_is_zvs(void) {
    return (COMP2->CSR & COMP_CSR_VALUE) != 0UL;
}

static inline bool bsp_comp4_is_zvs(void) {
    return (COMP4->CSR & COMP_CSR_VALUE) != 0UL;
}

#endif // BSP_ANALOG_H
