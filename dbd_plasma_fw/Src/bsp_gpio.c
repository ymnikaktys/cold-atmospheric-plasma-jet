// bsp_gpio.c
// Safe startup pin states & EMC analog lockdown (Rev 1.2 patched upper header)
// Author: kaktys

#include "bsp_gpio.h"

void bsp_gpio_emc_init(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    __DSB();

    // --- GPIOA ---
    // Actively clamp gate driver inputs LOW (0V) before switching MODER
    GPIOA->BSRR = GPIO_BSRR_BR8  | // PA8:  SiC driver UCC27511 IN+ -> 0V
                  GPIO_BSRR_BR10 | // PA10: ZVS driver UCC27524 INB -> 0V
                  GPIO_BSRR_BR11;  // PA11: ZVS driver UCC27524 INA -> 0V

    GPIOA->OTYPER  &= ~(GPIO_OTYPER_OT8 | GPIO_OTYPER_OT10 | GPIO_OTYPER_OT11);
    GPIOA->OSPEEDR &= ~((3UL << (8 * 2)) | (3UL << (10 * 2)) | (3UL << (11 * 2)));

    // Keep SWD on AF0: PA13 (SWDIO) pull-up, PA14 (SWCLK) pull-down
    GPIOA->AFR[1] &= ~((0xFUL << ((13 - 8) * 4)) | (0xFUL << ((14 - 8) * 4)));
    GPIOA->PUPDR   = (1UL << (13 * 2)) | (2UL << (14 * 2));

    // Unused/analog pins (incl. PA0, PA1, PA2, PA4, PA7) -> Analog (11b), No-Pull
    uint32_t moder_a = 0xFFFFFFFFUL;
    moder_a = (moder_a & ~(3UL << (8 * 2)))  | (1UL << (8 * 2));  // PA8:  Out LOW
    moder_a = (moder_a & ~(3UL << (10 * 2))) | (1UL << (10 * 2)); // PA10: Out LOW
    moder_a = (moder_a & ~(3UL << (11 * 2))) | (1UL << (11 * 2)); // PA11: Out LOW
    moder_a = (moder_a & ~(3UL << (13 * 2))) | (2UL << (13 * 2)); // PA13: SWDIO
    moder_a = (moder_a & ~(3UL << (14 * 2))) | (2UL << (14 * 2)); // PA14: SWCLK
    GPIOA->MODER = moder_a;

    // --- GPIOB ---
    // PB1: Q5 (AO3400A) gas solenoid gate -> Output LOW + internal Pull-Down (backs up 10k R46)
    // PB0 stays strictly Analog (Hi-Z) for future Step 3 ZVS_DRAIN1 jumper (COMP4_INP)
    GPIOB->BSRR    = GPIO_BSRR_BR1;
    GPIOB->OTYPER  &= ~GPIO_OTYPER_OT1;
    GPIOB->OSPEEDR &= ~(3UL << (1 * 2));
    GPIOB->PUPDR   = (2UL << (1 * 2));

    uint32_t moder_b = 0xFFFFFFFFUL;
    moder_b = (moder_b & ~(3UL << (1 * 2))) | (1UL << (1 * 2)); // PB1: Out LOW
    GPIOB->MODER = moder_b;

    // --- GPIOC ---
    // PC6: OLED_RST (active LOW via 33R R10) — hold OLED in clean reset until bsp_oled_init()
    // PC4 stays strictly Analog (Hi-Z) for future Step 3 solder bridge to PA7 (COMP2_INP)
    GPIOC->BSRR    = GPIO_BSRR_BR6;
    GPIOC->OTYPER  &= ~GPIO_OTYPER_OT6;
    GPIOC->OSPEEDR &= ~(3UL << (6 * 2));
    GPIOC->PUPDR   = 0x00000000UL;

    uint32_t moder_c = 0xFFFFFFFFUL;
    moder_c = (moder_c & ~(3UL << (6 * 2))) | (1UL << (6 * 2)); // PC6: Out LOW
    GPIOC->MODER = moder_c;

    __DSB();
    __ISB();
}
