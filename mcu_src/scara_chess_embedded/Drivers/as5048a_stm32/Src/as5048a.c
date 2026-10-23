/*
 * Adapted from vmmaniar/bldc-foc-driver encoder_as5048a.c.
 * Copyright (c) 2026 Vansh Mehul Maniar. MIT license; see ../LICENSE.
 * Local HAL transport, per-sensor state, valid NOP, receive parity, and CS timing.
 */
#include "as5048a.h"

static uint8_t parity(uint16_t value)
{
    value ^= value >> 8;
    value ^= value >> 4;
    value ^= value >> 2;
    value ^= value >> 1;
    return value & 1U;
}

static void cs_gap(void)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = SystemCoreClock / 1000000U;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        /* 1 us satisfies the specified 350 ns CS setup/high interval. */
    }
}

HAL_StatusTypeDef as5048a_transfer(As5048a *sensor, uint16_t command, uint16_t *response)
{
    HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_RESET);
    cs_gap();
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        sensor->spi, (uint8_t *)&command, (uint8_t *)response, 1U, 2U);
    HAL_GPIO_WritePin(sensor->cs_port, sensor->cs_pin, GPIO_PIN_SET);
    cs_gap();
    return status;
}

HAL_StatusTypeDef as5048a_read(As5048a *sensor, uint16_t address, uint16_t *value)
{
    uint16_t command = (address & 0x3FFFU) | 0x4000U;
    if (parity(command)) {
        command |= 0x8000U;
    }
    uint16_t ignored;
    HAL_StatusTypeDef status = as5048a_transfer(sensor, command, &ignored);
    if (status != HAL_OK) {
        return status;
    }
    status = as5048a_transfer(sensor, 0x0000U, value);
    if (status != HAL_OK) {
        return status;
    }
    if (parity(*value) ||
        (address != AS5048A_ERROR_REGISTER && (*value & 0x4000U))) {
        return HAL_ERROR;
    }
    return HAL_OK;
}
