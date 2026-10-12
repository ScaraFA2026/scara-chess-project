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
#include "oled.h"
#include "string.h"
//CAN IDs
#define START_CALIB_ID			3
#define CALIB_FINISH_ID 		4
#define JOINT_POS_CMD   		5
#define JOINT_MOVES_FINISHED	6
#define IN_BAD_STATE			7
//OLED
#define APP_OLED 				OLED_1
#define CALIB_PENDING 			0
#define JOINT_DONE_PENDING		1
#define NO_PENDING 				0xFF

typedef enum state{
	WAIT,
	CALIBRATION,
	READY,
	PICK,
	PLACE,
	RETURN_HOME,
	BAD_STATE
}State_t;



bool FDCAN_PollRx();
HAL_StatusTypeDef CAN_SendRTR(uint32_t can_id);

float convert_to_float(uint8_t* data);

void OLED_ShowPosition(const char* title,float j0_angle,float j1_angle,float ef_dist_mm);
void OLED_ShowStatus(const char* status);
void OLED_Init(void);

void run_fsm();


#endif /* INC_SCARA_FSM_H_ */
