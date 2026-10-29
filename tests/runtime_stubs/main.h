#ifndef RUNTIME_TEST_MAIN_H
#define RUNTIME_TEST_MAIN_H
#include "stm32g4xx_hal.h"
#define CS_SCREEN1_Pin 1U
#define CS_SCREEN2_Pin 2U
#define CS_SCREEN3_Pin 4U
#define OLED_DC_Pin 8U
#define OLED_RST_Pin 16U
#define EF_HALL_Pin 32U
#define ROT_A_GPIO_Pin 64U
#define ROT_B_GPIO_Pin 4096U
#define J2_HALL_Pin 128U
#define BUTTON1_Pin 256U
#define BUTTON2_Pin 512U
#define ROCKER_SWITCH_Pin 1024U
#define ROT_BTN_Pin 2048U
void board_status_led_off(void);
void board_status_led_toggle(void);
#endif
