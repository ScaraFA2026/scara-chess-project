#ifndef FSM_HOST_HAL_H
#define FSM_HOST_HAL_H
/* The real FSM is compiled unchanged. These declarations replace the board
 * and peripheral headers; actuator results remain under test control. */
#define __MAIN_H
#define INC_SCARA_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "end_effector_config.h"

typedef struct { unsigned id; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { unsigned id; } FDCAN_HandleTypeDef;
typedef struct { unsigned id; } SPI_HandleTypeDef;
typedef struct { unsigned id; } TIM_HandleTypeDef;
extern GPIO_TypeDef host_gpio_a, host_gpio_b, host_gpio_c;
#define GPIOA (&host_gpio_a)
#define GPIOB (&host_gpio_b)
#define GPIOC (&host_gpio_c)
#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_1 (1U << 1)
#define GPIO_PIN_3 (1U << 3)
#define GPIO_PIN_4 (1U << 4)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PULLUP 1U
#define GPIO_NOPULL 0U
#define BUTTON1_GPIO_Port GPIOB
#define BUTTON1_Pin GPIO_PIN_0
#define BUTTON2_GPIO_Port GPIOB
#define BUTTON2_Pin GPIO_PIN_1
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin GPIO_PIN_12
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_REMOTE_FRAME 1U
#define FDCAN_RX_FIFO1 1U
#define FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST 1U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_FD_CAN 1U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_NO_TX_EVENTS 0U
#define FDCAN_DLC_BYTES_0 0U
#define FDCAN_DLC_BYTES_1 1U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_DLC_BYTES_24 12U
#define FDCAN_DLC_BYTES_32 13U
#define FDCAN_DLC_BYTES_64 15U

typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, RxTimestamp, FilterIndex, IsFilterMatchingFrame;
} FDCAN_RxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;

uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t,
                                        FDCAN_RxHeaderTypeDef *, uint8_t *);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *,
                                              FDCAN_TxHeaderTypeDef *, uint8_t *);
bool host_fdcan_get_flag(void);
void host_fdcan_clear_flag(void);
#define __HAL_FDCAN_GET_FLAG(handle, flag) host_fdcan_get_flag()
#define __HAL_FDCAN_CLEAR_FLAG(handle, flag) host_fdcan_clear_flag()
/* Scara adapter doubles exercise the production FSM, not motor drivers. */
typedef struct { unsigned id; } Scara_t;
Scara_t *scara_init(void);
void scara_run(Scara_t *);
bool scara_home_start(Scara_t *);
bool scara_homed(const Scara_t *);
bool scara_failed(const Scara_t *);
bool scara_joints_settled(const Scara_t *);
bool scara_move_joints(Scara_t *, float, float);
bool scara_move_height(Scara_t *, float);
bool scara_pickup(Scara_t *, float, float, float);
bool scara_place(Scara_t *, float, float);
bool scara_ef_busy(Scara_t *);
void scara_halt(Scara_t *);
bool scara_targets_valid(float, float);
float scara_height(const Scara_t *);
void end_effector_tick(void);
#endif
