#include "qdd_joint.h"

//TODO Call moteus_can_init(hfdcan) somewhere maybe in a joints init function...
//Idea is to create a stm state classifier and in calibrate state we initialize

QDDJoint_t* joint_init(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id,
					GPIO_TypeDef* encoder_gpio_type, uint16_t encoder_pin,
					GPIO_TypeDef* hall_gpio_type, uint16_t hall_pin,
					uint8_t gear_ratio){

	QDDJoint_t* joint = malloc(sizeof(QDDJoint_t));

	joint->motor = moteus_init(hfdcan,motor_id);

	if(!joint->motor){
		printf("Motor INIT Error");
		//TODO call error handler
		return NULL;
	}


	joint->encoder_gpio_type = encoder_gpio_type;
	joint->hall_gpio_type = hall_gpio_type;

	joint->encoder_pin = encoder_pin;
	joint->hall_pin = hall_pin;

	joint->gear_ratio = gear_ratio;
	joint->calibrated = 0;

	joint->is_busy = 0;

	return joint;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    moteus_fdcan_rx_callback(hfdcan);
}


void calibrate(QDDJoint_t* joint){
	//TODO find joint offset

	//TODO utilize moteus_set_rezero to rezero motor to joint offset

	//TODO find/load joint encoder LUT

	//TODO decide if I need to store joint offset or not in the QDDJoint_t struct

	//For Now to Mock a Calibration make the motor rotate once slowly
	float target_rev = (float)joint->gear_ratio;
	send_pos_block(joint,target_rev);

	target_rev = 0.0f;
	send_pos_block(joint,target_rev);

	joint->calibrated = 1;
}

bool read_pos(QDDJoint_t* joint, float* pos){
	//TODO read from the actual Encoder as well
	//TODO Handle if the position divided by the gear ratio is completely off from the encoder

	const moteus_result_t* r = moteus_set_query(joint->motor);
	if(!r){
		//TODO Call Error Function
		return false;
	}
	else{
		*pos = r->position / (float)joint->gear_ratio;
		return true;
	}

}

bool send_pos_block(QDDJoint_t* joint, float target_rev){
	moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
	cmd.position = target_rev;
	cmd.velocity = REVOLUTIONS_S;
	cmd.max_torque = MAX_TORQUE;

	const moteus_result_t* r = moteus_set_position(joint->motor,&cmd);
	if(r){
		printf("Command Sent. Current Position %.3f\n",r->position);
		return true;
	}else{
		printf("Command Failed on Motor: %d\n",joint->motor->id);
		return false;
	}
}

HAL_StatusTypeDef send_pos_non_block(QDDJoint_t* joint, float target_rev){
	moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
	cmd.position = target_rev;
	cmd.velocity = REVOLUTIONS_S;
	cmd.max_torque = MAX_TORQUE;

	HAL_StatusTypeDef res = moteus_begin_position(joint->motor,&cmd);
	return res;
}

bool check_joint_busy(QDDJoint_t* joint){
	if (moteus_poll(joint->motor) && joint->is_busy) {
	    printf("Position: %.3f\n", joint->motor->result.position);
	    joint->is_busy = 0;
	}

	return joint->is_busy;
}

bool joint_apply_torque(QDDJoint_t* joint, float torque_nm){
    const moteus_result_t* r = moteus_set_torque(joint->motor, torque_nm);
    if (r) {
        printf("Torque applied. Measured: %.3f Nm\n", r->torque);
        return true;
    } else {
    	printf("Command failed: %s\n", moteus_error_str(joint->motor->last_error));
    	return false;
    }
}

bool check_calibrated(QDDJoint_t* joint){
	return joint->calibrated;
}

bool joint_stop(QDDJoint_t* joint){
    const moteus_result_t* r = moteus_set_stop(joint->motor);
    if (r) {
        printf("Motor stopped.\n");
        return true;
    }
    printf("Stop Failed. \n");
    return false;
}

void print_joint_state(QDDJoint_t* joint)
{
    const moteus_result_t* r = moteus_set_query(joint->motor);
    if (r) {
        printf("Mode: %s\n", moteus_mode_str(r->mode));
        printf("Position: %.3f rev\n", r->position);
        printf("Velocity: %.3f rev/s\n", r->velocity);
        printf("Torque: %.3f Nm\n", r->torque);
        printf("Voltage: %.1f V\n", r->voltage);
        printf("Temperature: %.1f C\n", r->temperature);

        if (r->fault != MOTEUS_FAULT_NONE) {
            printf("FAULT: %s\n", moteus_fault_str(r->fault));
        }
    } else {
        printf("Query failed: %s\n", moteus_error_str(joint->motor->last_error));
    }
}

void joint_destroy(QDDJoint_t* joint){
	moteus_deinit(joint->motor);
	free(joint);
}

