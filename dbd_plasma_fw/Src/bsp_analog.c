// bsp_analog.c - COMP2 (PA7) & COMP4 (PB0) setup for adaptive ZVS (Rev 2.0 patched)

#include "bsp_analog.h"
#include "bsp_clock.h"

void bsp_analog_zvs_init(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    __DSB();

    // Analog no-pull: PA7+PC4 (DRAIN2), PB0+PA2 (DRAIN1), PA1 (Step 4 COMP1 OVP)
    GPIOA->PUPDR &= ~((3UL << (1 * 2)) | (3UL << (2 * 2)) | (3UL << (7 * 2)));
    GPIOA->MODER |=  ((3UL << (1 * 2)) | (3UL << (2 * 2)) | (3UL << (7 * 2)));

    GPIOB->PUPDR &= ~(3UL << (0 * 2));
    GPIOB->MODER |=  (3UL << (0 * 2));

    GPIOC->PUPDR &= ~(3UL << (4 * 2));
    GPIOC->MODER |=  (3UL << (4 * 2));
    __DSB();

    // INPSEL=0 (PA7/PB0), INMSEL=0 (1/4 VREFINT ~0.303V), HYST=10mV, POL=1 (active HIGH on ZVS)
    // Blanking handled in HRTIM Timer B EEFR1
    const uint32_t zvs_csr = (0UL << COMP_CSR_INPSEL_Pos) |
                             (0UL << COMP_CSR_INMSEL_Pos) |
                             (1UL << COMP_CSR_HYST_Pos)   |
                             COMP_CSR_POLARITY            |
                             COMP_CSR_SCALEN              |
                             COMP_CSR_BRGEN               |
                             COMP_CSR_EN;

    COMP2->CSR = zvs_csr;   // Q3 drain (PA7) -> HRTIM1 EEV1
    COMP4->CSR = zvs_csr;   // Q2 drain (PB0) -> HRTIM1 EEV2
    COMP1->CSR = 0;         // PA1 -> HRTIM1 FLT4 (Step 4)
    __DSB();

    delay_us(250);          // t_START_SCALER <= 200 us (DS12288)
}
