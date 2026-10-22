#ifndef TMC2240_PORT_H
#define TMC2240_PORT_H
#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
/* Single foreground owner; no SPI transactions from interrupts. Mode 3, 8-bit. */
void tmc2240_port_bind(SPI_HandleTypeDef *bus);
bool tmc2240_port_read(uint8_t reg, uint32_t *value);
bool tmc2240_port_write(uint8_t reg, uint32_t value);
bool tmc2240_port_write_checked(uint8_t reg, uint32_t value, uint32_t readback_mask);
uint8_t tmc2240_port_status(void);
HAL_StatusTypeDef tmc2240_port_error(void);
#endif
