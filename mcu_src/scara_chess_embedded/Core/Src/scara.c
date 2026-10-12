/*
 * scara.c
 *
 *  Created on: Oct 11, 2026
 *      Author: nithin
 */
#include "scara.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi3;
extern TIM_HandleTypeDef htim1;

Scara_t* scara_init(void)
{
    Scara_t* scara = calloc(1, sizeof(Scara_t));   /* zeroed: j0/j1/ef start NULL */
    if (scara == NULL) {
        printf("scara_init: out of memory\r\n");
        return NULL;
    }

    scara->j0 = qdd_joint_init(&hfdcan1, QDD_J0_ID,
            CS_J0_ENCODER_GPIO_Port, CS_J0_ENCODER_Pin,
            J0_HALL_GPIO_Port, J0_HALL_Pin,
            J0_GEAR_RATIO);
    if (scara->j0 == NULL) {
        printf("scara_init: failed to initialize j0 qdd joint\r\n");
        goto fail;
    }

    scara->j1 = qdd_joint_init(&hfdcan1, QDD_J1_ID,
            CS_J1_ENCODER_GPIO_Port, CS_J1_ENCODER_Pin,
            J1_HALL_GPIO_Port, J1_HALL_Pin,
            J1_GEAR_RATIO);
    if (scara->j1 == NULL) {
        printf("scara_init: failed to initialize j1 qdd joint\r\n");
        goto fail;
    }

    scara->ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    if (scara->ef == NULL) {
        printf("scara_init: failed to initialize end-effector\r\n");
        goto fail;
    }

    return scara;

	fail:
		if (scara->j0) qdd_joint_destroy(scara->j0);
		if (scara->j1) qdd_joint_destroy(scara->j1);
		free(scara);
		return NULL;
}

void scara_calibrate(Scara_t* scara){
	qdd_calibrate(scara->j0);
	qdd_calibrate(scara->j1);
}

bool scara_check_busy(Scara_t* scara){
	bool j0_busy = qdd_check_joint_busy(scara->j0);
	bool j1_busy = qdd_check_joint_busy(scara->j1);
	bool ef_busy = end_effector_check_busy(scara->ef);

	return j0_busy || j1_busy || ef_busy;
}

bool move_to_pos_block(Scara_t* scara, float j0_angle,float j1_angle, float ef_dist_mm){
	bool res_j0 = qdd_send_pos_block(scara->j0, j0_angle);
	bool res_j1 = qdd_send_pos_block(scara->j1,j1_angle);
	bool res_ef = end_effector_move_z(scara->ef,ef_dist_mm);

	if(!res_j0){
		printf("Failed to Move J0 \r\n");
		return false;
	}

	if(!res_j1){
		printf("Failed to Move J1 \r\n");
		return false;
	}

	if(!res_ef){
		printf("Failed to Move End-effector on Z-axis \r\n");
		return false;
	}

	while(end_effector_check_busy(scara->ef)) continue;

	return true;
}

bool scara_busy(Scara_t* scara){
	bool j0_busy = qdd_check_joint_busy(scara->j0);
	bool j1_busy = qdd_check_joint_busy(scara->j1);
	bool ef_busy = end_effector_check_busy(scara->ef);

	return j0_busy || j1_busy || ef_busy;
}

bool move_to_pos_non_block(Scara_t* scara, float j0_angle,float j1_angle, float ef_dist_mm){
	HAL_StatusTypeDef res_j0 = qdd_send_pos_non_block(scara->j0, j0_angle);
	HAL_StatusTypeDef res_j1 = qdd_send_pos_non_block(scara->j1,j1_angle);
	bool res_ef 			= end_effector_move_z(scara->ef,ef_dist_mm);

	if(res_j0 != HAL_OK){
		printf("Failed to Move J0 \r\n");
		return false;
	}

	if(res_j1 != HAL_OK){
		printf("Failed to Move J1 \r\n");
		return false;
	}
	if(!res_ef){
		printf("Failed to Move End-effector on Z-axis \r\n");
		return false;
	}
	return true;
}

bool pick_peice(Scara_t* scara){
	return end_effector_magnetize(scara->ef);
}

bool place_peice(Scara_t* scara){
	return end_effector_demagnetize(scara->ef);
}

void scara_destroy(Scara_t* scara){
	qdd_joint_destroy(scara->j0);
	qdd_joint_destroy(scara->j1);
	end_effector_destroy(scara->ef,true);
	free(scara);
}
