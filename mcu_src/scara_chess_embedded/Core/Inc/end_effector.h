/*
 * end_effector.h
 *
 *  Created on: Oct 9, 2026
 *      Author: nithin
 */

/*
 * NOTE: This uses the macros defined in main.h for the direction, step enable, and electromagnet pins
 * If they are not defined and this is being used as a library #define your pins and change it in
 * end_effector_init()!!!!
 */

#ifndef INC_END_EFFECTOR_H_
#define INC_END_EFFECTOR_H_

#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include "main.h"
#include "TMC2240.h"
#include "stm32g4xx_hal_spi.h"
#include "stm32g4xx_hal_def.h"
#include "stm32g4xx_hal_gpio.h"
#include "stm32g4xx.h"

//#define STEP_EN_ON 1
//#define STEP_EN_OFF 0

//#define ELECTRO_MAGNET_ON 1
//#define ELECTRO_MAGNET_OFF 0

#define TMC_CS_GPIO_Port 		CS_J2_SETUP_GPIO_Port
#define TMC_CS_Pin 				CS_J2_SETUP_Pin


//Default PARAMETERS for Lead Screw and Stepper Motor
#define MOTOR_MICROSTEPS        16U
#define MOTOR_STEPS_PER_REV  	400U
#define MOTOR_RATED_MA       	650U
#define LEAD_SCREW_LEAD_MM      8U


//TMC Driver Configs
#define TMC_ID                  0U
#define TMC_CURRENT_RANGE       0U
#define TMC_GLOBAL_SCALE       	148U
#define TMC_RUN_SCALE          	31U
#define TMC_HOLD_SCALE         	31U

//Directions for spinning motor
#define CW_DIR 					GPIO_PIN_RESET
#define CCW_DIR					GPIO_PIN_SET

enum Res_t{
	BUSY,
	DONE,
	ERR,
};

typedef struct __EndEffector{

	//SPI Communication with TMC2240
	SPI_HandleTypeDef* spi_bus;

//====================================
//  I think the TMC2240 library handles this...
//	GPIO_TypeDef* stepper_cs_gpio_x;
//	uint16_t stepper_setup_cs;
//=====================================

	//Toggling the Electromagnet (for picking/dropping peice)
	GPIO_TypeDef* electromagnet_gpio_x;
	uint16_t electromagnet_pin;

	//Direction of Stepper Motor Spin (TMC2240)
	GPIO_TypeDef* dir_gpio_x;
	uint16_t dir_pin;

	//Enable/Disable Stepping of Motor (TMC2240)
	GPIO_TypeDef* step_en_gpio_x;
	uint16_t step_en_pin;

	//HALL Effect pin for Detecting "Zero Height"
	GPIO_TypeDef* hall_gpio_x;
	uint16_t hall_pin;

	TIM_HandleTypeDef* htim;
	uint32_t step_ch;

	//TODO: How to handle if end-effector is busy?? (Callback Potentially?)
	//	bool busy;
}EndEffector_t;


//==========================================	INTERFACE BEGIN	=================================//
//Res_t switch_tmc_oled_spi_mode(SPI_HandleTypeDef* spi_bus); (IDK if I need this function)

EndEffector_t* end_effector_init(SPI_HandleTypeDef* spi_bus,TIM_HandleTypeDef* tim_ch,uint32_t step_ch);

void end_effector_configure_tmc_regs(EndEffector_t* ef);

enum Res_t spin_motor(EndEffector_t *ef,uint32_t num_steps, GPIO_PinState dir);

//TODO currently it is relative build absolute height with hall
bool end_effector_move_z(EndEffector_t* ef,float dist_mm);

bool distance_to_steps(float distance_mm,uint32_t *steps);

bool end_effector_check_busy(EndEffector_t* ef);

bool end_effector_magnetize(EndEffector_t* ef);

bool end_effector_demagnetize(EndEffector_t* ef);

bool end_effector_destroy(EndEffector_t* ef,bool block);

//==========================================	INTERFACE END	=================================//

//==========================================	TESTING BEGIN	=================================//

//@brief test tmc2240 spi by probing device version through ioin register
bool tmc2240_test_spi(SPI_HandleTypeDef spi_bus);

//@brief probe step pin with oscope and check waveform should show 50% duty cycle at 1kHz
void ef_pwm_waveform_test(EndEffector_t* ef);

//==========================================	 TESTING END	=================================//
#endif /* INC_END_EFFECTOR_H_ */
