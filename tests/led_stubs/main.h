#ifndef LED_MAIN_STUB_H
#define LED_MAIN_STUB_H
#include "stm32g4xx_hal.h"
extern GPIO_TypeDef led_test_gpio;
#define LED_DATA_TIMER_Pin 2U
#define LED_DATA_TIMER_GPIO_Port (&led_test_gpio)
#endif
