/*
 * scara.h
 *
 *  Created on: Oct 11, 2026
 *      Author: nithin
 */

#ifndef INC_SCARA_H_
#define INC_SCARA_H_

#include "qdd_joint.h"
#include "end_effector.h"
#include "main.h"

#define QDD_POS_TOL_REV    0.01f
#define QDD_VEL_TOL_REV_S  0.05f

#define QDD_J0_ID 		1
#define QDD_J1_ID 		2

#define J0_GEAR_RATIO 	1
#define J1_GEAR_RATIO  	1

#define J0_HOLD_TORQUE  5
#define J1_HOLD_TORQUE  5

typedef struct __Scara{
	QDDJoint_t* 	j0;
	QDDJoint_t* 	j1;
	EndEffector_t*	ef;
}Scara_t;

Scara_t* scara_init();

void scara_destroy(Scara_t* scara);

void scara_calibrate(Scara_t* scara);

bool scara_busy(Scara_t* scara);

bool move_to_pos_non_block(Scara_t* scara,float j0_angle,float j1_angle, float ef_pos);

bool move_to_pos_block(Scara_t* scara,float j0_angle,float j1_angle, float ef_pos);

bool pick_peice(Scara_t* scara);

bool place_peice(Scara_t* scara);

#endif /* INC_SCARA_H_ */
