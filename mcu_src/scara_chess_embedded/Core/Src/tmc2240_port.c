#include "main.h"
#include "TMC2240.h"
#include "tmc2240_port.h"
#include <string.h>

static tmc2240_device_t legacy = {.last_error = HAL_ERROR};

void tmc2240_device_init(tmc2240_device_t *d, SPI_HandleTypeDef *bus, GPIO_TypeDef *port, uint16_t pin) {
    if (d) *d = (tmc2240_device_t){.bus = bus, .cs_port = port, .cs_pin = pin, .last_error = HAL_ERROR};
}
void tmc2240_port_bind(SPI_HandleTypeDef *handle) {
    legacy.bus = handle;
    legacy.cs_port = CS_J2_SETUP_GPIO_Port;
    legacy.cs_pin = CS_J2_SETUP_Pin;
}
HAL_StatusTypeDef tmc2240_port_error(void) { return legacy.last_error; }
uint8_t tmc2240_port_status(void) { return legacy.last_status; }

static bool exchange(tmc2240_device_t *d, uint8_t data[5]) {
    uint8_t rx[5];
    if (!d) return false;
    SPI_HandleTypeDef *bus = d->bus;
    if (!bus || !d->cs_port || !d->cs_pin || (d->cs_pin & (d->cs_pin - 1U)) ||
        bus->Init.DataSize != SPI_DATASIZE_8BIT ||
        bus->Init.CLKPolarity != SPI_POLARITY_HIGH || bus->Init.CLKPhase != SPI_PHASE_2EDGE ||
        bus->Init.FirstBit != SPI_FIRSTBIT_MSB || HAL_SPI_GetState(bus) != HAL_SPI_STATE_READY) {
        d->last_error = HAL_ERROR;
        return false;
    }
    HAL_GPIO_WritePin(d->cs_port, d->cs_pin, GPIO_PIN_RESET);
    /* Include one tick of quantization margin for HAL's millisecond timeout. */
    d->last_error = HAL_SPI_TransmitReceive(bus, data, rx, 5, 2);
    HAL_GPIO_WritePin(d->cs_port, d->cs_pin, GPIO_PIN_SET);
    /* >1 us CS high at the supported 170 MHz CPU, including the direct GPIO write. */
    for (volatile unsigned i = 0; i < 170; ++i) { __NOP(); }
    if (d->last_error != HAL_OK) return false;
    d->last_status = rx[0];
    memcpy(data, rx, sizeof(rx));
    return true;
}
bool tmc2240_device_read(tmc2240_device_t *d, uint8_t reg, uint32_t *value) {
    if (!d) return false;
    if (reg > 0x7f || !value) { d->last_error = HAL_ERROR; return false; }
    uint8_t first[5] = { reg, 0, 0, 0, 0 }, second[5] = { reg, 0, 0, 0, 0 };
    if (!exchange(d, first) || !exchange(d, second)) return false;
    *value = ((uint32_t)second[1] << 24) | ((uint32_t)second[2] << 16) |
             ((uint32_t)second[3] << 8) | second[4];
    return true;
}
bool tmc2240_device_write(tmc2240_device_t *d, uint8_t reg, uint32_t value) {
    if (!d) return false;
    if (reg > 0x7f) { d->last_error = HAL_ERROR; return false; }
    uint8_t frame[5] = { reg | 0x80, value >> 24, value >> 16, value >> 8, value };
    return exchange(d, frame);
}
bool tmc2240_device_write_checked(tmc2240_device_t *d, uint8_t reg, uint32_t value, uint32_t mask) {
    if (!d) return false;
    uint32_t actual;
    if (!tmc2240_device_write(d, reg, value) || !tmc2240_device_read(d, reg, &actual)) return false;
    if ((actual & mask) != (value & mask)) { d->last_error = HAL_ERROR; return false; }
    return true;
}
bool tmc2240_port_read(uint8_t reg, uint32_t *value) { return tmc2240_device_read(&legacy, reg, value); }
bool tmc2240_port_write(uint8_t reg, uint32_t value) { return tmc2240_device_write(&legacy, reg, value); }
bool tmc2240_port_write_checked(uint8_t reg, uint32_t value, uint32_t mask) {
    return tmc2240_device_write_checked(&legacy, reg, value, mask);
}

TMC2240BusType tmc2240_getBusType(uint16_t icID) { (void)icID; return IC_BUS_SPI; }
void tmc2240_readWriteSPI(uint16_t icID, uint8_t *data, size_t len) {
    if (icID != 0 || !data || len != 5 || !exchange(&legacy, data)) {
        legacy.last_error = HAL_ERROR;
        if (data && len == 5) memset(data, 0, 5);
    }
}
bool tmc2240_readWriteUART(uint16_t id, uint8_t *data, size_t wr, size_t rd) {
    (void)id; (void)data; (void)wr; (void)rd; return false;
}
uint8_t tmc2240_getNodeAddress(uint16_t id) { (void)id; return 0; }
