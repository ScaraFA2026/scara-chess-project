/*
 * ece445_breadboard_demo.h
 *
 *  Created on: Oct 11, 2026
 *      Author: nithin
 */

#ifndef INC_SCARA_FSM_H_
#define INC_SCARA_FSM_H_

#include "scara.h"
#include "stm32g4xx_hal_fdcan.h"

//CAN IDs
#define J0_CAN_ID 				0
#define J1_CAN_ID				1
#define START_CALIB_ID			2
#define CALIB_FINISH_ID 		3
#define JOINT_POS_CMD   		4
#define JOINT_MOVES_FINISHED	5

typedef enum state{
	WAIT,
	CALIBRATION,
	READY,
	PICK,
	PLACE,
	RETURN_HOME,
	BAD_STATE
}State_t;

State_t arm_state = WAIT;


void run_fsm();


#endif /* INC_SCARA_FSM_H_ */
