#ifndef TMC2240_PORT_H
#define TMC2240_PORT_H
#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
/* All devices share one foreground bus owner; never transact from interrupts.
 * A complete pipelined register read keeps its own CS context. Mode 3, 8-bit. */
typedef struct {
    SPI_HandleTypeDef *bus;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    HAL_StatusTypeDef last_error;
    uint8_t last_status;
} tmc2240_device_t;
void tmc2240_device_init(tmc2240_device_t *, SPI_HandleTypeDef *, GPIO_TypeDef *, uint16_t);
bool tmc2240_device_read(tmc2240_device_t *, uint8_t reg, uint32_t *value);
bool tmc2240_device_write(tmc2240_device_t *, uint8_t reg, uint32_t value);
bool tmc2240_device_write_checked(tmc2240_device_t *, uint8_t reg, uint32_t value, uint32_t mask);
/* Compatibility endpoint is permanently the J2/Z chip select. */
void tmc2240_port_bind(SPI_HandleTypeDef *bus);
bool tmc2240_port_read(uint8_t reg, uint32_t *value);
bool tmc2240_port_write(uint8_t reg, uint32_t value);
bool tmc2240_port_write_checked(uint8_t reg, uint32_t value, uint32_t readback_mask);
uint8_t tmc2240_port_status(void);
HAL_StatusTypeDef tmc2240_port_error(void);
#endif
