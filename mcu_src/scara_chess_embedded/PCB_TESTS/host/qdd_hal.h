#ifndef QDD_HOST_HAL_H
#define QDD_HOST_HAL_H
#include <stdint.h>

typedef struct {
    /* Placeholder handle; no hardware is accessed by this check. */
    int unused;
} FDCAN_HandleTypeDef;
typedef struct {
    /* CAN identifier supplied to the driver API. */
    uint32_t Identifier;
    /* Encoded CAN payload size supplied to the driver API. */
    uint32_t DataLength;
    /* Data/remote frame classification supplied to the driver API. */
    uint32_t RxFrameType;
} FDCAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
#endif
