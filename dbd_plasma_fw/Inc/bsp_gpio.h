// bsp_gpio.h
// Safe boot pin lockdown (power gates clamped LOW, unused pins in Analog)
// Author: kaktys

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include "stm32g4xx.h"

void bsp_gpio_emc_init(void);

#endif // BSP_GPIO_H
