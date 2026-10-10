/*
 * end_effector.c
 *
 *  Created on: Oct 10, 2026
 *      Author: nithin
 */
#include "end_effector.h"


bool tmc2240_test_spi(SPI_HandleTypeDef spi_bus){
	if (HAL_SPI_GetState(spi_bus) != HAL_SPI_STATE_READY)
	{
	    printf("SPI is busy!\n");
	    return false;
	}

	uint32_t ioin = (uint32_t)tmc2240_readRegister(0, TMC2240_IOIN);
	uint8_t version = (uint8_t)(ioin >> 24);

	if (version == 0x40) {
	    printf("SPI COMMUNICATION TMC2240 SUCCESS!!!");
		return true;
	} else {
		printf("SPI COMMUNICATION TMC2240 FAILED :(");
		return false;
	}

}

modeSwitchRes_t switch_tmc_oled_spi_mode(SPI_HandleTypeDef* spi_bus){
	if (HAL_SPI_GetState(spi_bus) != HAL_SPI_STATE_READY)
	{
		printf("SPI is busy!\n");
		return BUSY;
	}
	//TODO Make Every SPI2 CS Pin High

	HAL_GPIO_WritePin(CS_J0_ENCODER_GPIO_Port,CS_J0_ENCODER_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(CS_J1_ENCODER_GPIO_Port,CS_J1_ENCODER_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(TMC_CS_GPIO_Port,TMC_CS_Pin,GPIO_PIN_SET);

	spi_bus->Init.Mode = SPI_MODE_MASTER;
	spi_bus->Init.Direction = SPI_DIRECTION_2LINES;
	spi_bus->Init.DataSize = SPI_DATASIZE_8BIT;

	spi_bus->Init.CLKPolarity = SPI_POLARITY_HIGH;
	spi_bus->Init.CLKPhase = SPI_PHASE_2EDGE;

	spi_bus->Init.NSS = SPI_NSS_SOFT;
	spi_bus->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
	spi_bus->Init.FirstBit = SPI_FIRSTBIT_MSB;
	spi_bus->Init.TIMode = SPI_TIMODE_DISABLE;
	spi_bus->Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;

	spi_bus->Init.CRCPolynomial = 7;
	spi_bus->Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
	spi_bus->Init.NSSPMode = SPI_NSS_PULSE_DISABLE;

	if (HAL_SPI_Init(&spi_bus) != HAL_OK)
	{
	  printf("Failed to Switch to TMC SPI Config.\n");
	  Error_Handler();
	  return ERROR;
	}
	return SUCCESS;
}

EndEffector_t* end_effector_init(SPI_HandleTypeDef spi_bus,
		GPIO_TypeDef* electromagnet_gpio_x,uint16_t electromagnet_pin,
		GPIO_Typedef* step_en_gpio_x,uint16_t step_en_pin,
		GPIO_TypeDef* dir_gpio_x,uint16_t dir_pin){

	modeSwitch_t r = switch_tmc_spi_mode(spi_bus);
	bool tmc_spi_test_pass = false;
	EndEffector_t* ef = malloc(sizeof(EndEffector_t));

	while(r == BUSY){
		r = switch_tmc_oled_spi_mode(&spi_bus);
	}
	if(r == ERROR){
		printf("Failed To initialize End Effector, unable to switch to TMC2240 SPI Mode\n");
		free(ef);
		return NULL;
	}

	tmc2240_initCache();
	tmc_spi_test_pass = tmc2240_test_spi(spi_bus);
	if(!tmc_spi_test_pass){
		printf("Failed to init end-effector, Failed To Communicate with TMC2240 SPI Periph\n");
	}

	ef->spi_bus = spi_bus;

	ef->dir_gpio_x = dir_gpio_x;
	ef->dir_pin = dir_pin;

	ef->step_en_gpio_x = step_en_gpio_x;
	ef->step_en_pin = step_en_pin;

	ef->electromagnet_gpio_x = electromagnet_gpio_x;
	ef->electromagnet_pin = electromagnet_pin;

	return ef;
}
