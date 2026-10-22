#ifndef AS5048A_H
#define AS5048A_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "control_types.h"
#define AS5048A_LUT_MAX 33
/* LUT correction is measured sensor error in revolutions, indexed by raw count.
 * Endpoints 0 and 16384 have equal correction to preserve wrap continuity. */
typedef struct {
    bool valid;
    uint16_t zero_raw;
    int8_t direction;
    float zero_joint_rev, min_joint_rev, max_joint_rev;
    uint8_t lut_count;
    uint16_t lut_raw[AS5048A_LUT_MAX];
    float lut_correction_rev[AS5048A_LUT_MAX];
} as5048a_calibration_t;
typedef struct {
    SPI_HandleTypeDef *bus;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin, raw, diagnostics, error_flags;
    uint32_t sample_ms, sequence, error_count;
    bool valid, mapped_valid;
    float joint_rev;
    motion_result_t result;
    as5048a_calibration_t calibration;
} as5048a_t;
/* SPI2 is owned by caller: mode 1, 16-bit, MSB first, <=10 MHz. */
void as5048a_init(as5048a_t *, SPI_HandleTypeDef *, GPIO_TypeDef *, uint16_t);
motion_result_t as5048a_sample(as5048a_t *, uint32_t now_ms);
motion_result_t as5048a_configure(as5048a_t *, const as5048a_calibration_t *);
motion_result_t as5048a_map(const as5048a_calibration_t *, uint16_t raw, float *joint_rev);
bool as5048a_even_parity(uint16_t word);
uint16_t as5048a_read_command(uint16_t address);
motion_result_t as5048a_decode(uint16_t response, uint16_t *data);
#endif
