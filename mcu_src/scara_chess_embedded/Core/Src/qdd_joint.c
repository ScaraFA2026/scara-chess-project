#include "qdd_joint.h"

//TODO Call moteus_can_init(hfdcan) somewhere maybe in a joints init function...
//Idea is to create a stm state classifier and in calibrate state we initialize

QDDJoint_t* qdd_joint_init(FDCAN_HandleTypeDef *hfdcan, uint32_t motor_id,
					GPIO_TypeDef* encoder_gpio_type, uint16_t encoder_pin,
					GPIO_TypeDef* hall_gpio_type, uint16_t hall_pin,
					uint8_t gear_ratio){



	QDDJoint_t* joint = malloc(sizeof(QDDJoint_t));

	joint->motor = moteus_init(hfdcan,motor_id);

	if(!joint->motor){
		printf("Motor INIT Error");
		//TODO call error handler
		free(joint);
		return NULL;
	}


	joint->encoder_gpio_type = encoder_gpio_type;
	joint->hall_gpio_type = hall_gpio_type;

	joint->encoder_pin = encoder_pin;
	joint->hall_pin = hall_pin;

	joint->gear_ratio = gear_ratio;
	joint->calibrated = 0;

	joint->is_busy = 0;

//	moteus_set_auto_recover(joint->motor, true);
	return joint;
}

// IDK IF I NEED THIS FUNCTION
//modeSwitchRes_t switch_as5048a_spi_mode(SPI_HandleTypeDef* spi_bus){
//	if (HAL_SPI_GetState(spi_bus) != HAL_SPI_STATE_READY)
//	{
//		printf("SPI is busy!\n");
//		return BUSY;
//	}
//
//	HAL_GPIO_WritePin(CS_J0_ENCODER_GPIO_Port,CS_J0_ENCODER_Pin,GPIO_PIN_SET);
//	HAL_GPIO_WritePin(CS_J1_ENCODER_GPIO_Port,CS_J1_ENCODER_Pin,GPIO_PIN_SET);
//	HAL_GPIO_WritePin(TMC_CS_GPIO_Port,TMC_CS_Pin,GPIO_PIN_SET);
//
//	spi_bus->Init.Mode = SPI_MODE_MASTER;
//	spi_bus->Init.Direction = SPI_DIRECTION_2LINES;
//	spi_bus->Init.DataSize = SPI_DATASIZE_16BIT;
//
//	spi_bus->Init.CLKPolarity = SPI_POLARITY_LOW;
//	spi_bus->Init.CLKPhase = SPI_PHASE_2EDGE;
//
//	spi_bus->Init.NSS = SPI_NSS_SOFT;
//	spi_bus->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
//	spi_bus->Init.FirstBit = SPI_FIRSTBIT_MSB;
//	spi_bus->Init.TIMode = SPI_TIMODE_DISABLE;
//	spi_bus->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
//
//	spi_bus->Init.CRCPolynomial = 7;
//	spi_bus->Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
//	spi_bus->Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
//
//	if (HAL_SPI_Init(&spi_bus) != HAL_OK)
//	{
//	  printf("Failed to Switch to AS5048a SPI Config \n");
//	  Error_Handler();
//	}
//}


#include "tests.h"
#if !PCB_TEST_MODE && !ARM_TEST_MODE
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    moteus_fdcan_rx_callback(hfdcan);
}
#endif


void qdd_calibrate(QDDJoint_t* joint){
	//TODO find joint offset

	//TODO utilize moteus_set_rezero to rezero motor to joint offset

	//TODO find/load joint encoder LUT

	//TODO decide if I need to store joint offset or not in the QDDJoint_t struct

	//For Now to Mock a Calibration make the motor rotate once slowly
	qdd_joint_stop(joint);
	for (int i = 0; i < 50; i++) {
		qdd_send_pos_block(joint, 0.5f);
		HAL_Delay(20);
	}
	for (int i = 0; i < 50; i++) {
		qdd_send_pos_block(joint, 0.0f);
		HAL_Delay(20);
	}
	qdd_joint_stop(joint);
	joint->calibrated = 1;
}

bool qdd_read_pos(QDDJoint_t* joint, float* pos){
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

bool qdd_send_pos_block(QDDJoint_t* joint, float target_rev){
	moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
	cmd.position = target_rev;
	cmd.velocity = REVOLUTIONS_S;
	cmd.max_torque = MAX_TORQUE;

	const moteus_result_t* r = moteus_set_position(joint->motor,&cmd);
	if (r && r->mode == MOTEUS_MODE_POSITION) {
		printf("Pos=%.3f\r\n", r->position);
		return true;
	}
	if (r) {
		printf("Motor %d not in position mode: Mode=%s Fault=%s\r\n",
		       joint->motor->id, moteus_mode_str(r->mode), moteus_fault_str(r->fault));
	} else {
		printf("Command Failed on Motor: %d\r\n", joint->motor->id);
	}
	return false;
}



HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t* joint, float target_rev){
    moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
    cmd.position   = target_rev;
    cmd.velocity   = 0.0f;
    cmd.max_torque = MAX_TORQUE;

    HAL_StatusTypeDef res = moteus_begin_position(joint->motor, &cmd);
    if (res == HAL_OK) {
        joint->target_rev = target_rev;
        joint->is_busy = 1;
    }
    return res;
}

bool qdd_check_joint_busy(QDDJoint_t* joint){
    if (!joint->is_busy) return false;

    const moteus_result_t* r = moteus_set_query(joint->motor);
    if (r == NULL) return true;   /* no reply this time, check again next loop */

    if (fabsf(r->position - joint->target_rev) < QDD_POS_TOL_REV &&
        fabsf(r->velocity) < QDD_VEL_TOL_REV_S) {
        joint->is_busy = 0;
    }
    return joint->is_busy;
}

bool qdd_joint_apply_torque(QDDJoint_t* joint, float torque_nm){
    const moteus_result_t* r = moteus_set_torque(joint->motor, torque_nm);
    if (r) {
        printf("Torque applied. Measured: %.3f Nm\n", r->torque);
        return true;
    } else {
    	printf("Command failed: %s\n", moteus_error_str(joint->motor->last_error));
    	return false;
    }
}

bool qdd_check_calibrated(QDDJoint_t* joint){
	return joint->calibrated;
}

bool qdd_joint_stop(QDDJoint_t* joint){
    const moteus_result_t* r = moteus_set_stop(joint->motor);
    if (r) {
        printf("Motor stopped.\n");
        return true;
    }
    printf("Stop Failed. \n");
    return false;
}

void qdd_print_joint_state(QDDJoint_t* joint)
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

void qdd_joint_destroy(QDDJoint_t* joint){
	moteus_deinit(joint->motor);
	free(joint);
}

