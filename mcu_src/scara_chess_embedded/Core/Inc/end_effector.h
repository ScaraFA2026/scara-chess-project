/*
 * end_effector.h
 *
 *  Created on: Oct 9, 2026
 *      Author: nithin
 */


#ifndef INC_END_EFFECTOR_H_
#define INC_END_EFFECTOR_H_

#include <stdbool.h>
#include <stdio.h>
#include "main.h"
#include "TMC2240.h"
#include "stm32g4xx_hal_spi.h"
#include "stm32g4xx_hal_def.h"
#include "stm32g4xx_hal_gpio.h"

//#define STEP_EN_ON 1
//#define STEP_EN_OFF 0

//#define ELECTRO_MAGNET_ON 1
//#define ELECTRO_MAGNET_OFF 0

#define TMC_CS_GPIO_Port CS_J2_SETUP_GPIO_Port
#define TMC_CS_Pin CS_J2_SETUP_Pin

enum modeSwitchRes_t{
	BUSY,
	SUCCESS,
	ERROR,
};

typedef struct __EndEffector{

	SPI_HandleTypeDef spi_bus;
//	GPIO_TypeDef* stepper_cs_gpio_x;
//	uint16_t stepper_setup_cs;

	GPIO_TypeDef* electromagnet_gpio_x;
	uint16_t electromagnet_pin;

	GPIO_TypeDef* dir_gpio_x;
	uint16_t dir_pin;

	GPIO_Typedef* step_en_gpio_x;
	uint16_t step_en_pin;

	//TODO: Research the necessary pins for timer channel here

}EndEffector_t;

bool tmc2240_test_spi();

modeSwitchRes_t switch_tmc_oled_spi_mode(SPI_HandleTypeDef* spi_bus);

EndEffector_t* end_effector_init(SPI_HandleTypeDef spi_bus,
								GPIO_TypeDef* electromagnet_gpio_x,uint16_t electromagnet_pin,
								GPIO_Typedef* step_en_gpio_x,uint16_t step_en_pin,
								GPIO_TypeDef* dir_gpio_x,uint16_t dir_pin);

#endif /* INC_END_EFFECTOR_H_ */
