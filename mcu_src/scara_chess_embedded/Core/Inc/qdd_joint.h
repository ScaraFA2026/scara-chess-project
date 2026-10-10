/*
 * qdd_joints.h
 *
 *  Created on: Oct 9, 2026
 *      Author: nithin
 */

#ifndef INC_QDD_JOINT_H_
#define INC_QDD_JOINT_H_

#include <stdbool.h>
#include "moteus.h"
#include <stdlib.h>
#include <stdio.h>

#define REVOLUTIONS_S 	1.0f
#define MAX_TORQUE		2.0f

enum modeSwitchRes_t{
	BUSY,
	SUCCESS,
	ERROR,
};


typedef struct __QDDJoint{

	moteus_motor_t * motor;
	FDCAN_HandleTypeDef *hfdcan;

	GPIO_TypeDef* encoder_gpio_type;
	uint16_t encoder_pin;

	GPIO_TypeDef* hall_gpio_type;
	uint16_t hall_pin;

	uint8_t gear_ratio;
	//float offset;

	bool calibrated;
	bool is_busy;
}QDDJoint_t;


QDDJoint_t* joint_init(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id,
					GPIO_TypeDef* encoder_gpio_type, uint16_t encoder_pin,
					GPIO_TypeDef* hall_gpio_type, uint16_t hall_pin,
					uint8_t gear_ratio);


void calibrate(QDDJoint_t* joint);

bool read_pos(QDDJoint_t* joint, float* res);

bool send_pos_block(QDDJoint_t* joint,float target_rev);

HAL_StatusTypeDef send_pos_non_block(QDDJoint_t* joint,float target_rev);

bool check_joint_busy(QDDJoint_t* joint);

bool joint_apply_torque(QDDJoint_t* joint, float torque_nm);

bool check_calibrated(QDDJoint_t* joint);

bool joint_stop(QDDJoint_t* joint);

void print_joint_state(QDDJoint_t* joint);

void joint_destroy(QDDJoint_t* joint);

#endif /* INC_QDD_JOINT_H_ */
