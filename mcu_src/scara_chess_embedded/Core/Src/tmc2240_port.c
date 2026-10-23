#include "main.h"
#include "TMC2240.h"
#include "tmc2240_port.h"
#include <string.h>

static SPI_HandleTypeDef *bus;
static HAL_StatusTypeDef last_error = HAL_ERROR;
static uint8_t last_status;

void tmc2240_port_bind(SPI_HandleTypeDef *handle) { bus = handle; }
HAL_StatusTypeDef tmc2240_port_error(void) { return last_error; }
uint8_t tmc2240_port_status(void) { return last_status; }

static bool exchange(uint8_t data[5]) {
    uint8_t rx[5];
    if (!bus || bus->Init.DataSize != SPI_DATASIZE_8BIT ||
        bus->Init.CLKPolarity != SPI_POLARITY_HIGH || bus->Init.CLKPhase != SPI_PHASE_2EDGE ||
        bus->Init.FirstBit != SPI_FIRSTBIT_MSB ||
        HAL_SPI_GetState(bus) != HAL_SPI_STATE_READY) {
        last_error = HAL_ERROR;
        return false;
    }
    HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_RESET);
    /* Include one tick of quantization margin for HAL's millisecond timeout. */
    last_error = HAL_SPI_TransmitReceive(bus, data, rx, 5, 2);
    HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_SET);
    /* >1 us CS high at the supported 170 MHz CPU, including the direct GPIO write. */
    for (volatile unsigned i = 0; i < 170; ++i) { __NOP(); }
    if (last_error != HAL_OK) return false;
    last_status = rx[0];
    memcpy(data, rx, sizeof(rx));
    return true;
}
bool tmc2240_port_read(uint8_t reg, uint32_t *value) {
    if (reg > 0x7f || !value) { last_error = HAL_ERROR; return false; }
    uint8_t first[5] = { reg, 0, 0, 0, 0 }, second[5] = { reg, 0, 0, 0, 0 };
    if (!exchange(first) || !exchange(second)) return false;
    *value = ((uint32_t)second[1] << 24) | ((uint32_t)second[2] << 16) |
             ((uint32_t)second[3] << 8) | second[4];
    return true;
}
bool tmc2240_port_write(uint8_t reg, uint32_t value) {
    if (reg > 0x7f) { last_error = HAL_ERROR; return false; }
    uint8_t frame[5] = { reg | 0x80, value >> 24, value >> 16, value >> 8, value };
    return exchange(frame);
}
bool tmc2240_port_write_checked(uint8_t reg, uint32_t value, uint32_t mask) {
    uint32_t actual;
    if (!tmc2240_port_write(reg, value) || !tmc2240_port_read(reg, &actual)) return false;
    if ((actual & mask) != (value & mask)) { last_error = HAL_ERROR; return false; }
    return true;
}

TMC2240BusType tmc2240_getBusType(uint16_t icID) { (void)icID; return IC_BUS_SPI; }
void tmc2240_readWriteSPI(uint16_t icID, uint8_t *data, size_t len) {
    if (icID != 0 || !data || len != 5 || !exchange(data)) {
        last_error = HAL_ERROR;
        if (data && len == 5) memset(data, 0, 5);
    }
}
bool tmc2240_readWriteUART(uint16_t id, uint8_t *data, size_t wr, size_t rd) {
    (void)id; (void)data; (void)wr; (void)rd; return false;
}
uint8_t tmc2240_getNodeAddress(uint16_t id) { (void)id; return 0; }
