/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

#include "stm32g4xx_nucleo.h"
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RCC_OSC32_IN_Pin GPIO_PIN_14
#define RCC_OSC32_IN_GPIO_Port GPIOC
#define RCC_OSC32_OUT_Pin GPIO_PIN_15
#define RCC_OSC32_OUT_GPIO_Port GPIOC
#define RCC_OSC_IN_Pin GPIO_PIN_0
#define RCC_OSC_IN_GPIO_Port GPIOF
#define RCC_OSC_OUT_Pin GPIO_PIN_1
#define RCC_OSC_OUT_GPIO_Port GPIOF
#define STEP_J2_Pin GPIO_PIN_0
#define STEP_J2_GPIO_Port GPIOC
#define DIR_J2_Pin GPIO_PIN_1
#define DIR_J2_GPIO_Port GPIOC
#define J2_HALL_Pin GPIO_PIN_2
#define J2_HALL_GPIO_Port GPIOC
#define J1_HALL_Pin GPIO_PIN_3
#define J1_HALL_GPIO_Port GPIOC
#define EF_HALL_Pin GPIO_PIN_5
#define EF_HALL_GPIO_Port GPIOC
#define LED_DATA_TIMER_Pin GPIO_PIN_1
#define LED_DATA_TIMER_GPIO_Port GPIOA
#define J0_HALL_Pin GPIO_PIN_4
#define J0_HALL_GPIO_Port GPIOA
#define STEP_J2_EN_Pin GPIO_PIN_6
#define STEP_J2_EN_GPIO_Port GPIOA
#define STEP_EF_EN_Pin GPIO_PIN_10
#define STEP_EF_EN_GPIO_Port GPIOB
#define STEP_EF_Pin GPIO_PIN_7
#define STEP_EF_GPIO_Port GPIOA
#define EF_HALL_Pin GPIO_PIN_5
#define EF_HALL_GPIO_Port GPIOC
#define BUTTON1_Pin GPIO_PIN_0
#define BUTTON1_GPIO_Port GPIOB
#define BUTTON2_Pin GPIO_PIN_1
#define BUTTON2_GPIO_Port GPIOB
#define STEP_EF_DIR_Pin GPIO_PIN_2
#define STEP_EF_DIR_GPIO_Port GPIOB
#define STEP_EF_EN_Pin GPIO_PIN_10
#define STEP_EF_EN_GPIO_Port GPIOB
#define ROCKER_SWITCH_Pin GPIO_PIN_11
#define ROCKER_SWITCH_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin GPIO_PIN_12
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define CS_J0_ENCODER_Pin GPIO_PIN_6
#define CS_J0_ENCODER_GPIO_Port GPIOC
#define CS_J1_ENCODER_Pin GPIO_PIN_7
#define CS_J1_ENCODER_GPIO_Port GPIOC
#define CS_J2_SETUP_Pin GPIO_PIN_8
#define CS_J2_SETUP_GPIO_Port GPIOC
#define CS_SCREEN1_Pin GPIO_PIN_9
#define CS_SCREEN1_GPIO_Port GPIOC
#define CS_SCREEN2_Pin GPIO_PIN_8
#define CS_SCREEN2_GPIO_Port GPIOA
#define CS_SCREEN3_Pin GPIO_PIN_9
#define CS_SCREEN3_GPIO_Port GPIOA
#define OLED_DC_Pin GPIO_PIN_10
#define OLED_DC_GPIO_Port GPIOA
#define T_SWDIO_Pin GPIO_PIN_13
#define T_SWDIO_GPIO_Port GPIOA
#define T_SWCLK_Pin GPIO_PIN_14
#define T_SWCLK_GPIO_Port GPIOA
#define STEP_EF_CS_Pin GPIO_PIN_15
#define STEP_EF_CS_GPIO_Port GPIOA
#define OLED_RST_Pin GPIO_PIN_11
#define OLED_RST_GPIO_Port GPIOC
#define T_SWO_Pin GPIO_PIN_3
#define T_SWO_GPIO_Port GPIOB
#define ROT_BTN_Pin GPIO_PIN_5
#define ROT_BTN_GPIO_Port GPIOB
#define ROT_A_GPIO_Pin GPIO_PIN_6
#define ROT_A_GPIO_GPIO_Port GPIOB
#define ROT_B_GPIO_Pin GPIO_PIN_7
#define ROT_B_GPIO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
