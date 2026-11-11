#include "tests.h"
#if !PCB_TEST_MODE && !ARM_TEST_MODE
#include "end_effector_port.h"
#include "TMC2240.h"
#include <string.h>

static SPI_HandleTypeDef *bus;
static bool spi_ok[2];

void end_effector_port_init(SPI_HandleTypeDef *spi)
{
    bus = spi;
    spi_ok[0] = spi_ok[1] = spi != NULL;
    HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEP_EF_CS_GPIO_Port, STEP_EF_CS_Pin, GPIO_PIN_SET);
}

bool end_effector_port_ok(unsigned id)
{
    return id < 2 && spi_ok[id];
}

TMC2240BusType tmc2240_getBusType(uint16_t id)
{
    (void)id;
    return IC_BUS_SPI;
}

void tmc2240_readWriteSPI(uint16_t id, uint8_t *data, size_t length)
{
    if (id >= 2 || data == NULL || length != 5 || bus == NULL) {
        spi_ok[0] = spi_ok[1] = false;
        HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(STEP_EF_CS_GPIO_Port, STEP_EF_CS_Pin, GPIO_PIN_SET);
        return;
    }
    GPIO_TypeDef *port = id == 0 ? CS_J2_SETUP_GPIO_Port : STEP_EF_CS_GPIO_Port;
    uint16_t pin = id == 0 ? CS_J2_SETUP_Pin : STEP_EF_CS_Pin;
    uint8_t received[5];
    if (!spi_ok[id]) {
        memset(data, 0, length);
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
        return;
    }
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(bus, data, received, 5, 2);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    spi_ok[id] = status == HAL_OK;
    if (spi_ok[id]) memcpy(data, received, 5);
    else memset(data, 0, 5);
}

bool tmc2240_readWriteUART(uint16_t id, uint8_t *data, size_t write_size, size_t read_size)
{
    (void)id; (void)data; (void)write_size; (void)read_size;
    return false;
}

uint8_t tmc2240_getNodeAddress(uint16_t id)
{
    (void)id;
    return 0;
}
#endif
