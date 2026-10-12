/*
 * qdd_joints.h
 *
 *  Created on: Oct 9, 2026
 *      Author: nithin
 */
//TODO Instead of Revolutions take joint angles for a function interface...

#ifndef INC_QDD_JOINT_H_
#define INC_QDD_JOINT_H_

#include <stdbool.h>
#include "moteus.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

#define REVOLUTIONS_S 	0.0f
#define MAX_TORQUE		2.0f

#define QDD_POS_TOL_REV    0.01f
#define QDD_VEL_TOL_REV_S  0.05f

typedef struct __QDDJoint{

	moteus_motor_t * motor;
	FDCAN_HandleTypeDef *hfdcan;

	GPIO_TypeDef* encoder_gpio_type;
	uint16_t encoder_pin;

	GPIO_TypeDef* hall_gpio_type;
	uint16_t hall_pin;

	uint8_t gear_ratio;
	//float offset;

	float target_rev;
	bool calibrated;
	bool is_busy;
}QDDJoint_t;


QDDJoint_t* qdd_joint_init(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id,
					GPIO_TypeDef* encoder_gpio_type, uint16_t encoder_pin,
					GPIO_TypeDef* hall_gpio_type, uint16_t hall_pin,
					uint8_t gear_ratio);


void qdd_calibrate(QDDJoint_t* joint);

bool qdd_read_pos(QDDJoint_t* joint, float* res);

bool qdd_send_pos_block(QDDJoint_t* joint,float target_rev);

HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t* joint,float target_rev);

bool qdd_check_joint_busy(QDDJoint_t* joint);

bool qdd_joint_apply_torque(QDDJoint_t* joint, float torque_nm);

bool qdd_check_calibrated(QDDJoint_t* joint);

bool qdd_joint_stop(QDDJoint_t* joint);

void qdd_print_joint_state(QDDJoint_t* joint);

void qdd_joint_destroy(QDDJoint_t* joint);

#endif /* INC_QDD_JOINT_H_ */
