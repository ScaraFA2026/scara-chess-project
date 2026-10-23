#ifndef AS5048A_H
#define AS5048A_H

#include "stm32g4xx_hal.h"
#include <stdbool.h>

#define AS5048A_ERROR_REGISTER 0x0001U
#define AS5048A_ZERO_HIGH_REGISTER 0x0016U
#define AS5048A_ZERO_LOW_REGISTER 0x0017U

typedef struct {
    /* SPI bus configured for mode 1, 16-bit words, MSB first. */
    SPI_HandleTypeDef *spi;
    /* Port carrying this sensor's active-low chip select. */
    GPIO_TypeDef *cs_port;
    /* Chip-select pin mask within cs_port. */
    uint16_t cs_pin;
} As5048a;

/**
 * @ brief : Transfer one raw SPI frame with chip-select setup and recovery gaps.
 *           Initialize the DWT cycle counter before using this driver.
 * @ param sensor: Sensor bus and chip-select configuration.
 * @ param command: Full 16-bit command, including its parity bit.
 * @ param response: Receives the previous command's response.
 * @ return : HAL transfer status.
 */
HAL_StatusTypeDef as5048a_transfer(As5048a *sensor, uint16_t command, uint16_t *response);

/**
 * @ brief : Read a register using a command followed by NOP; check response parity.
 *           Error-register reads preserve the expected error flag in the response.
 * @ param sensor: Sensor bus and chip-select configuration.
 * @ param address: Register address in the 14-bit address space.
 * @ param value: Receives the full response including parity and error flag.
 * @ return : HAL_OK for a valid response, or HAL_ERROR/bus failure.
 */
HAL_StatusTypeDef as5048a_read(As5048a *sensor, uint16_t address, uint16_t *value);

#endif
