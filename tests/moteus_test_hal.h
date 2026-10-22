#ifndef TEST_MOTEUS_HAL_H
#define TEST_MOTEUS_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { unsigned unused; } FDCAN_HandleTypeDef;
typedef struct { unsigned unused; } GPIO_TypeDef;
typedef struct { uint32_t Identifier, RxFrameType, IdType; } FDCAN_RxHeaderTypeDef;
#define FDCAN_DATA_FRAME 0
#define FDCAN_REMOTE_FRAME 1
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
#endif
