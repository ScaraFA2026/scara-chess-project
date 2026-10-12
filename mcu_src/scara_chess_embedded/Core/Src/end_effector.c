/*
 * end_effector.c
 *
 *  Created on: Oct 10, 2026
 *      Author: nithin
 */
#include "end_effector.h"


bool tmc2240_test_spi(SPI_HandleTypeDef spi_bus){
	if (HAL_SPI_GetState(&spi_bus) != HAL_SPI_STATE_READY)
	{
	    printf("SPI is busy!\n");
	    return false;
	}

	uint32_t ioin = (uint32_t)tmc2240_readRegister(0, TMC2240_IOIN);
	uint8_t version = (uint8_t)(ioin >> 24);

	if (version == 0x40) {
	    printf("SPI COMMUNICATION TMC2240 PASS!!!\n");
		return true;
	} else {
		printf("SPI COMMUNICATION TMC2240 FAILED :( \n");
		printf("we got ioin as %lu\n",ioin);
		return false;
	}

}

// IDK IF I NEED THIS FUNCTION
//Res_t switch_tmc_oled_spi_mode(SPI_HandleTypeDef* spi_bus){
//	if (HAL_SPI_GetState(spi_bus) != HAL_SPI_STATE_READY)
//	{
//		printf("SPI is busy!\n");
//		return BUSY;
//	}
//	//TODO Make Every SPI2 CS Pin High
//
//	HAL_GPIO_WritePin(CS_J0_ENCODER_GPIO_Port,CS_J0_ENCODER_Pin,GPIO_PIN_SET);
//	HAL_GPIO_WritePin(CS_J1_ENCODER_GPIO_Port,CS_J1_ENCODER_Pin,GPIO_PIN_SET);
//	HAL_GPIO_WritePin(TMC_CS_GPIO_Port,TMC_CS_Pin,GPIO_PIN_SET);
//
//	spi_bus->Init.Mode = SPI_MODE_MASTER;
//	spi_bus->Init.Direction = SPI_DIRECTION_2LINES;
//	spi_bus->Init.DataSize = SPI_DATASIZE_8BIT;
//
//	spi_bus->Init.CLKPolarity = SPI_POLARITY_HIGH;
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
//	  printf("Failed to Switch to TMC SPI Config.\n");
//	  Error_Handler();
//	  return ERR;
//	}
//	return DONE;
//}




enum Res_t spin_motor(EndEffector_t *ef,uint32_t num_steps, GPIO_PinState dir){

    if (ef == NULL || ef->htim == NULL || num_steps == 0 || num_steps > 65536U)
    {
    	printf("Invalid end-effector type, or invalid timer handler or invalid step count \n");
        return ERR;
    }

    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

    if ((tim->CR1 & TIM_CR1_CEN) != 0U)
    {
    	printf("Stepper Motor is Busy\n");
        return BUSY;
    }

    if (HAL_TIM_PWM_Stop(htim, ef->step_ch) != HAL_OK)
    {
    	printf("Failed to stop stepper motor \n");
        return ERR;
    }

    // Enable hardware one-pulse mode
    tim->CR1 |= TIM_CR1_OPM;

    // Set the number of PWM periods
    tim->RCR = num_steps - 1;
    htim->Init.RepetitionCounter = num_steps - 1;

    // Reload the timer's internal repetition counter
    if (HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
    {
    	printf("Failed to generate timer handler information update");
        return ERR;
    }


    __HAL_TIM_SET_COUNTER(htim, 0);


    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);


    //TODO: Ensure TMC2240 direction setup time is met here

    // Start hardware STEP generation
    if (HAL_TIM_PWM_Start(htim, ef->step_ch) != HAL_OK)
    {
    	printf("Failed to run stepper motor \n");
        return ERR;
    }

    printf("Running stepper motor \n");
    return DONE;
}

bool distance_to_steps(float distance_mm,uint32_t *steps)
{
    if (steps == NULL || !isfinite(distance_mm))
        return false;


    float steps_per_mm = ((float)MOTOR_STEPS_PER_REV * (float)MOTOR_MICROSTEPS) / LEAD_SCREW_LEAD_MM;


    float total_steps = fabsf(distance_mm) * steps_per_mm;

    // TIM1 RCR supports up to 65536 periods per burst
    if (total_steps > 65536.0f){
    	printf("TIM1 doesn't support more than 65536 periods, requested distance too much");
        return false;
    }

    // Round to the nearest full STEP pulse
    *steps = (uint32_t)lroundf(total_steps);

    return true;
}

bool end_effector_move_z(EndEffector_t* ef,float dist_mm){
	enum Res_t r_spin;
	uint32_t steps = 0;
	bool r_dist_to_steps = distance_to_steps(dist_mm,&steps);

	if(!r_dist_to_steps)return false;

	GPIO_PinState dir = dist_mm < 0.0f ? CCW_DIR : CW_DIR;
	r_spin = spin_motor(ef,steps,dir);

	while(r_spin == BUSY){
		printf("Motor on End-Effector is busy\n");
		r_spin =  spin_motor(ef,steps,CW_DIR);
	}
	if(r_spin == ERR){
		printf("Failed to start spinning motor");
		return false;
	}

	return true;
}

bool end_effector_magnetize(EndEffector_t* ef){
	//TODO: Implement Magnetize Logic
	return true;
}

bool end_effector_demagnetize(EndEffector_t* ef){
	//TODO: Implement De-magnetize Logic
	return true;
}

EndEffector_t* end_effector_init(SPI_HandleTypeDef* spi_bus,TIM_HandleTypeDef* tim_ch,uint32_t step_ch){


	bool tmc_spi_test_pass = false;
	EndEffector_t* ef = malloc(sizeof(EndEffector_t));


	ef->spi_bus = spi_bus;

	ef->dir_gpio_x = DIR_J2_GPIO_Port;
	ef->dir_pin = DIR_J2_Pin;

	ef->step_en_gpio_x = STEP_EN_GPIO_Port;
	ef->step_en_pin = STEP_EN_Pin;

	ef->electromagnet_gpio_x = ELECTRO_MAGNET_TOGGLE_GPIO_Port;
	ef->electromagnet_pin = ELECTRO_MAGNET_TOGGLE_Pin;

	ef->hall_gpio_x = J2_HALL_GPIO_Port;
	ef->hall_pin = J2_HALL_Pin;

	ef->htim = tim_ch;
	ef->step_ch = step_ch;


	//Disable TMC Driver starting configs
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);



	tmc2240_initCache();

	tmc_spi_test_pass = tmc2240_test_spi(*spi_bus);

	if(!tmc_spi_test_pass){
		printf("Failed to init end-effector, Failed To Communicate with TMC2240 SPI Periph\n");
		free(ef);
		return NULL;
	}

	end_effector_configure_tmc_regs(ef);

	//Enable TMC Driver, Configs are done
	HAL_GPIO_WritePin(ef->step_en_gpio_x, ef->step_en_pin,GPIO_PIN_RESET);

	return ef;
}
bool end_effector_check_busy(EndEffector_t* ef){
    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

	if((tim->CR1 & TIM_CR1_CEN) != 0U){
		return true;
	}

	return false;
}
void end_effector_configure_tmc_regs(EndEffector_t* ef){

	//Turn Off Driver (Note Driver needs to be turned on explicitly after this function call)s
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);

	//Set motor current (~400mA RMS, 12k RREF)
    tmc2240_fieldWrite(TMC_ID, TMC2240_GLOBALSCALER_FIELD, 148);

    //Set holding current equal to running current
    tmc2240_fieldWrite(
        TMC_ID, TMC2240_IHOLD_FIELD, 31
    );

    //Configure 16 microsteps
    tmc2240_fieldWrite(TMC_ID, TMC2240_MRES_FIELD, 4);

    // Enable chopper (SpreadCycle)
    tmc2240_fieldWrite(TMC_ID, TMC2240_TOFF_FIELD, 5);

    printf("TMC2240 configured\r\n");

}
bool end_effector_destroy(EndEffector_t* ef,bool block){
    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

	if(!block && (tim->CR1 & TIM_CR1_CEN) != 0U){
		printf("end-effector motor busy \r\n");
		return false;
	}

	while((tim->CR1 & TIM_CR1_CEN) != 0U){
		continue;
	}

	//Disable driver
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);

	free(ef);
	return true;
}
void ef_pwm_waveform_test(EndEffector_t* ef){
	if(HAL_TIM_PWM_Start(ef->htim,ef->step_ch) != HAL_OK){
		printf("Failed to start end-effector pwm for nema14\n");
	}
}

void end_ef_pwm_waveform_test(EndEffector_t* ef){
	if(HAL_TIM_PWM_Stop(ef->htim,ef->step_ch) != HAL_OK){
		printf("Failed to stop end-effector pwm for nema14\n");
	}
}
