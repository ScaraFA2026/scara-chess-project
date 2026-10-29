#ifndef SYSTEM_TEST_MAIN_H
#define SYSTEM_TEST_MAIN_H
#include "stm32g4xx_hal.h"
#define CS_SCREEN1_Pin 1U
#define CS_SCREEN2_Pin 2U
#define CS_SCREEN3_Pin 4U
#define OLED_DC_Pin 8U
#define OLED_RST_Pin 16U
#define J0_HALL_Pin 32U
#define J1_HALL_Pin 64U
#define J2_HALL_Pin 128U
#define BUTTON1_Pin 256U
#define BUTTON2_Pin 512U
#define ROCKER_SWITCH_Pin 1024U
#define ROT_BTN_Pin 2048U

#define CS_J0_ENCODER_Pin 4096U
#define CS_J1_ENCODER_Pin 8192U
#define J0_HALL_GPIO_Port GPIOA
#define J1_HALL_GPIO_Port GPIOC
#define J2_HALL_GPIO_Port GPIOC
#define STEP_J2_EN_GPIO_Port GPIOB
#define STEP_J2_EN_Pin 1U
#define DIR_J2_GPIO_Port GPIOB
#define DIR_J2_Pin 2U
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin 4U
#define CS_J2_SETUP_GPIO_Port GPIOC
#define CS_J2_SETUP_Pin 16384U
#define STEP_EF_CS_GPIO_Port GPIOA
#define STEP_EF_CS_Pin 32768U
#define STEP_EF_EN_GPIO_Port GPIOB
#define STEP_EF_EN_Pin 16U
#define STEP_EF_DIR_GPIO_Port GPIOB
#define STEP_EF_DIR_Pin 32U
#define EF_HALL_GPIO_Port GPIOC
#define EF_HALL_Pin 64U
#define LED_DATA_TIMER_GPIO_Port GPIOA
#define LED_DATA_TIMER_Pin 8U
#define ROT_A_GPIO_Port GPIOB
#define ROT_A_Pin 64U
#define ROT_B_GPIO_Port GPIOB
#define ROT_B_Pin 128U
#define ROT_A_GPIO_Pin ROT_A_Pin
#define ROT_B_GPIO_Pin ROT_B_Pin
extern TIM_HandleTypeDef htim4;
UART_HandleTypeDef *board_uart_handle(void);
void board_status_led_off(void);
void board_status_led_toggle(void);
#endif
