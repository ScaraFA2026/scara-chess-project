#include "as5048a.h"
#include <math.h>
#include <string.h>

bool as5048a_even_parity(uint16_t w) {
    w ^= w >> 8; w ^= w >> 4; w ^= w >> 2; w ^= w >> 1;
    return !(w & 1);
}
uint16_t as5048a_read_command(uint16_t addr) {
    uint16_t word = 0x4000 | (addr & 0x3fff);
    return as5048a_even_parity(word) ? word : word | 0x8000;
}
motion_result_t as5048a_decode(uint16_t word, uint16_t *data) {
    if (!data || !as5048a_even_parity(word)) return MOTION_COMM;
    if (word & 0x4000) return MOTION_DEVICE_FAULT;
    *data = word & 0x3fff;
    return MOTION_OK;
}
void as5048a_init(as5048a_t *s, SPI_HandleTypeDef *bus, GPIO_TypeDef *port, uint16_t pin) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->bus = bus; s->cs_port = port; s->cs_pin = pin; s->joint_rev = NAN;
    s->result = MOTION_NOT_CONFIGURED;
    /* CS ownership and startup level belong to board initialization. */
}
static bool calibration_valid(const as5048a_calibration_t *c) {
    if (!c || !c->valid || c->zero_raw >= 16384 || (c->direction != 1 && c->direction != -1) ||
        !isfinite(c->zero_joint_rev) || !isfinite(c->min_joint_rev) || !isfinite(c->max_joint_rev) ||
        c->max_joint_rev <= c->min_joint_rev || c->max_joint_rev - c->min_joint_rev >= 1.0f ||
        c->zero_joint_rev < c->min_joint_rev - 1.0f || c->zero_joint_rev > c->max_joint_rev + 1.0f ||
        c->lut_count > AS5048A_LUT_MAX || c->lut_count == 1) return false;
    /* The published float coordinate must retain the sensor's raw resolution. */
    const float coordinates[] = {c->zero_joint_rev, c->min_joint_rev, c->max_joint_rev};
    for (unsigned i = 0; i < 3; ++i) {
        float magnitude = fabsf(coordinates[i]);
        if (nextafterf(magnitude, INFINITY) - magnitude > 1.0f / 16384.0f) return false;
    }
    if (c->lut_count) {
        if (c->lut_raw[0] != 0 || c->lut_raw[c->lut_count - 1] != 16384 ||
            c->lut_correction_rev[0] != c->lut_correction_rev[c->lut_count - 1]) return false;
        for (unsigned i = 0; i < c->lut_count; ++i) {
            if (!isfinite(c->lut_correction_rev[i])) return false;
            if (i && (c->lut_raw[i] <= c->lut_raw[i - 1] ||
                (double)c->lut_raw[i] / 16384 + ((double)c->lut_correction_rev[i] - c->lut_correction_rev[0]) <=
                (double)c->lut_raw[i - 1] / 16384 + ((double)c->lut_correction_rev[i - 1] - c->lut_correction_rev[0]))) return false;
        }
    }
    return true;
}
static double corrected(const as5048a_calibration_t *c, uint16_t raw) {
    double out = (double)raw / 16384;
    for (unsigned i = 1; i < c->lut_count; ++i) {
        if (raw <= c->lut_raw[i]) {
            double t = (double)(raw - c->lut_raw[i - 1]) / (c->lut_raw[i] - c->lut_raw[i - 1]);
            /* A constant LUT offset cancels against zero_raw. Remove it before
             * interpolation so it cannot erase the 14-bit angle resolution. */
            out += ((double)c->lut_correction_rev[i - 1] - c->lut_correction_rev[0]) +
                   t * ((double)c->lut_correction_rev[i] - c->lut_correction_rev[i - 1]);
            break;
        }
    }
    return out;
}
motion_result_t as5048a_map(const as5048a_calibration_t *c, uint16_t raw, float *joint) {
    if (!joint) return MOTION_INVALID;
    *joint = NAN;
    if (raw >= 16384) return MOTION_INVALID;
    if (!calibration_valid(c)) return MOTION_NOT_CONFIGURED;
    double v = c->zero_joint_rev + c->direction * (corrected(c, raw) - corrected(c, c->zero_raw));
    /* Select the only full-turn branch inside the explicitly calibrated interval. */
    v += ceil(c->min_joint_rev - v);
    if (!isfinite(v) || v < c->min_joint_rev || v > c->max_joint_rev) return MOTION_INVALID;
    *joint = v; return MOTION_OK;
}
motion_result_t as5048a_configure(as5048a_t *s, const as5048a_calibration_t *c) {
    if (!s || !c) return MOTION_INVALID;
    s->mapped_valid = false; s->joint_rev = NAN;
    /* Do not retain an old mapping after a rejected replacement calibration. */
    if (!calibration_valid(c)) { s->calibration.valid = false; return MOTION_NOT_CONFIGURED; }
    s->calibration = *c; s->mapped_valid = false; s->joint_rev = NAN;
    return MOTION_OK;
}
static motion_result_t transfer(as5048a_t *s, uint16_t tx, uint16_t *rx) {
    if (!s->bus || !s->cs_port || !s->cs_pin || s->bus->Init.DataSize != SPI_DATASIZE_16BIT ||
        s->bus->Init.CLKPolarity != SPI_POLARITY_LOW || s->bus->Init.CLKPhase != SPI_PHASE_2EDGE ||
        s->bus->Init.FirstBit != SPI_FIRSTBIT_MSB) return MOTION_NOT_CONFIGURED;
    if (HAL_SPI_GetState(s->bus) != HAL_SPI_STATE_READY) return MOTION_BUSY;
    HAL_GPIO_WritePin(s->cs_port, s->cs_pin, GPIO_PIN_RESET);
    /* CS setup/hold and high time exceed AS5048A minimums at <=170 MHz CPU. */
    for (volatile unsigned i = 0; i < 60; ++i) { __NOP(); }
    /* HAL uses millisecond ticks: one tick can expire during a normal word
     * crossing SysTick. Two ticks retain a bounded full-tick opportunity. */
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(s->bus, (uint8_t *)&tx, (uint8_t *)rx, 1, 2);
    for (volatile unsigned i = 0; i < 60; ++i) { __NOP(); }
    HAL_GPIO_WritePin(s->cs_port, s->cs_pin, GPIO_PIN_SET);
    for (volatile unsigned i = 0; i < 170; ++i) { __NOP(); }
    return result == HAL_OK ? MOTION_OK : MOTION_COMM;
}
static motion_result_t read_register(as5048a_t *s, uint16_t addr, uint16_t *data) {
    uint16_t ignored, result;
    motion_result_t r = transfer(s, as5048a_read_command(addr), &ignored);
    if (r != MOTION_OK) return r;
    r = transfer(s, 0, &result); /* NOP clocks the response to the preceding read. */
    if (r != MOTION_OK) return r;
    /* The clear-error reply still carries EF (datasheet Fig. 25). Its cause
     * bits are valid if parity is sound; ordinary reads must still reject EF. */
    if (addr == 1) {
        if (!data || !as5048a_even_parity(result)) return MOTION_COMM;
        *data = result & 7;
        return MOTION_OK;
    }
    return as5048a_decode(result, data);
}
motion_result_t as5048a_sample(as5048a_t *s, uint32_t now) {
    if (!s) return MOTION_INVALID;
    s->valid = false; s->mapped_valid = false; s->joint_rev = NAN;
    uint16_t diag, raw;
    motion_result_t r = read_register(s, 0x3ffd, &diag);
    if (r == MOTION_OK) {
        s->diagnostics = diag;
        if (!(diag & 0x100) || (diag & 0xe00)) r = MOTION_DEVICE_FAULT;
    }
    if (r == MOTION_OK) r = read_register(s, 0x3fff, &raw);
    if (r != MOTION_OK) {
        if (r == MOTION_DEVICE_FAULT) {
            uint16_t errors;
            if (read_register(s, 1, &errors) == MOTION_OK) s->error_flags = errors & 7;
        }
        s->error_count++; s->result = r; return r;
    }
    s->raw = raw; s->valid = true; s->sample_ms = now; s->sequence++; s->result = MOTION_OK;
    s->mapped_valid = as5048a_map(&s->calibration, raw, &s->joint_rev) == MOTION_OK;
    return MOTION_OK; /* Raw communication success does not assert calibrated accuracy. */
}
