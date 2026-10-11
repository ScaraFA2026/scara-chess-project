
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



TMC2240BusType tmc2240_getBusType(uint16_t icID)
{
    (void)icID;
    return IC_BUS_SPI;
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
