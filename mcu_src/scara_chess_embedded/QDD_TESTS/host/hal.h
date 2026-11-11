#ifndef QDD_HOST_HAL_H
#define QDD_HOST_HAL_H
#include <stdint.h>
typedef struct { int unused; } FDCAN_HandleTypeDef;
typedef struct { unsigned slot; uint32_t pins; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull; } GPIO_InitTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Identifier, DataLength, RxFrameType; } FDCAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
#define FDCAN_RX_FIFO0 0U
#define FDCAN_DATA_FRAME 0U
#define GPIO_MODE_INPUT 0U
#define GPIO_PULLUP 1U
#define GPIO_PULLDOWN 2U
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
void HAL_GPIO_Init(GPIO_TypeDef *, GPIO_InitTypeDef *);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
#endif
