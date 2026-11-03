
#include "tests.h"
#if !PCB_TEST_MODE && !ARM_TEST_MODE
#include "main.h"
#include "stm32g4xx_hal_spi.h"
#include "TMC2240.h"
#include <string.h>
#include <stdbool.h>
#define TMC_CS_GPIO_Port CS_J2_SETUP_GPIO_Port
#define TMC_CS_Pin CS_J2_SETUP_Pin

//  Assumptions:
//  - SPI3 is used
//  - One TMC2240 (icID = 0)


extern SPI_HandleTypeDef hspi3;


TMC2240BusType tmc2240_getBusType(uint16_t icID)
{
    (void)icID;
    return IC_BUS_SPI;
}


void tmc2240_readWriteSPI(uint16_t icID,
                          uint8_t *data,
                          size_t dataLength)
{
    if (icID != 0 || dataLength != 5) {
        Error_Handler();
        return;
    }

    uint8_t tx[5];
    uint8_t rx[5];

    memcpy(tx, data, 5);

    // Select TMC2240
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port,
                      TMC_CS_Pin,
                      GPIO_PIN_RESET);

    // Send and receive one 40-bit SPI frame
    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(
            &hspi3,
            tx,
            rx,
            5,
            100
        );

    // Deselect TMC2240
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port,
                      TMC_CS_Pin,
                      GPIO_PIN_SET);

    if (status != HAL_OK) {
        Error_Handler();
        return;
    }

    // Pass the received data back to the library
    memcpy(data, rx, 5);
}
//===========================================UART INTERFACE=====================================//

// Unused UART callbacks.
// Needed for linking with the current combined
// SPI/UART TMC2240 implementation.

bool tmc2240_readWriteUART(uint16_t icID,
                           uint8_t *data,
                           size_t writeLength,
                           size_t readLength)
{
    (void)icID;
    (void)data;
    (void)writeLength;
    (void)readLength;
    return false;
}

uint8_t tmc2240_getNodeAddress(uint16_t icID)
{
    (void)icID;
    return 0;
}
#endif
