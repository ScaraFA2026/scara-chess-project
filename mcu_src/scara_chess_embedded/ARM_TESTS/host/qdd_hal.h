#ifndef ARM_QDD_HOST_HAL_H
#define ARM_QDD_HOST_HAL_H
#include <stdint.h>
typedef struct { int unused; } FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, DataLength, RxFrameType;
} FDCAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
#define FDCAN_RX_FIFO0 0U
#define FDCAN_DATA_FRAME 0U
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t,
                                      FDCAN_RxHeaderTypeDef *, uint8_t *);
#endif
