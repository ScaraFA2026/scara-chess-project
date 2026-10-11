/*
 * ece445_breadboard_demo.h
 *
 *  Created on: Oct 11, 2026
 *      Author: nithin
 */

#ifndef INC_ECE445_BREADBOARD_DEMO_H_
#define INC_ECE445_BREADBOARD_DEMO_H_

typedef enum state{
	CALIBRATION,
	READY,
	PICK,
	PLACE,
	RETURN_HOME
}State_t;

State_t arm_state = CALIBRATION;


#endif /* INC_ECE445_BREADBOARD_DEMO_H_ */
