#include "tests.h"
#if PCB_TEST_MODE
#include "stepper_test.h"
#include "TMC2240.h"
#include <string.h>

extern SPI_HandleTypeDef hspi3;
static bool spi_ok[2] = {true, true};

bool stepper_test_spi_ok(unsigned id)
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
    if (id >= 2) return;
    if (length != 5 || !spi_ok[id]) {
        spi_ok[id] = false;
        memset(data, 0, length);
        return;
    }
    GPIO_TypeDef *port = id == 0 ? CS_J2_SETUP_GPIO_Port : STEP_EF_CS_GPIO_Port;
    uint16_t pin = id == 0 ? CS_J2_SETUP_Pin : STEP_EF_CS_Pin;
    uint8_t received[5];
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, data, received, 5, 2);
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

