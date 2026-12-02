#ifndef GAME_HOST_HAL_H
#define GAME_HOST_HAL_H
#define __MAIN_H
#include <stdint.h>
#include <stdio.h>

typedef struct { uint32_t ODR, IDR; } GPIO_TypeDef;
extern GPIO_TypeDef gpio_a, gpio_b, gpio_c;
#define GPIOA (&gpio_a)
#define J0_HALL_GPIO_Port GPIOA
#define J0_HALL_Pin (1U << 4)
#define J1_HALL_GPIO_Port GPIOC
#define J1_HALL_Pin (1U << 3)
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin (1U << 12)
#define CS_J2_SETUP_Pin (1U << 0)
#define CS_SCREEN1_Pin (1U << 8)
#define STEP_EF_CS_Pin (1U << 15)
#define CS_SCREEN2_Pin (1U << 9)
#define CS_SCREEN3_Pin (1U << 10)
#define GPIOB (&gpio_b)
#define GPIOC (&gpio_c)
#define EF_HALL_GPIO_Port GPIOC
#define EF_HALL_Pin (1U << 5)
#define J2_HALL_GPIO_Port GPIOC
#define J2_HALL_Pin (1U << 2)
#define DIR_J2_GPIO_Port GPIOC
#define DIR_J2_Pin (1U << 1)
#define STEP_J2_EN_GPIO_Port GPIOA
#define STEP_J2_EN_Pin (1U << 6)
#define STEP_EF_DIR_GPIO_Port GPIOB
#define STEP_EF_DIR_Pin (1U << 2)
#define STEP_EF_EN_GPIO_Port GPIOB
#define STEP_EF_EN_Pin (1U << 10)
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t Pin, Mode, Pull; } GPIO_InitTypeDef;
#define GPIO_MODE_INPUT 0U
#define GPIO_PULLUP 1U
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
void HAL_GPIO_Init(GPIO_TypeDef *, GPIO_InitTypeDef *);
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
    uint32_t IdType;
    /* Encoded CAN payload size supplied to the driver API. */
    uint32_t DataLength;
    /* Data/remote frame classification supplied to the driver API. */
    uint32_t RxFrameType;
    uint32_t FDFormat;
    uint32_t BitRateSwitch;
} FDCAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_RX_FIFO0 0U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_FD_CAN 1U
#define FDCAN_BRS_ON 1U
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t,
                                       FDCAN_RxHeaderTypeDef *, uint8_t *);
#endif

typedef struct { volatile uint32_t CR1, DIER, SR, EGR, CNT, PSC, ARR, RCR, CCR; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t OCMode, Pulse, OCPolarity, OCNPolarity; } TIM_OC_InitTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern RCC_TypeDef mock_rcc;
#define RCC (&mock_rcc)
#define RCC_CFGR_PPRE1 (7U << 8)
#define RCC_CFGR_PPRE2 (7U << 11)
typedef enum { TIM1_UP_TIM16_IRQn, TIM3_IRQn } IRQn_Type;
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_IT_UPDATE 1U
#define TIM_FLAG_UPDATE 1U
#define TIM_CR1_CEN 1U
#define TIM_CR1_OPM 8U
#define TIM_EGR_UG 1U
#define TIM_OCMODE_PWM2 7U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_HIGH 0U
#define RESET 0U
#define __HAL_TIM_DISABLE_IT(h,b) ((h)->Instance->DIER &= ~(b))
#define __HAL_TIM_ENABLE_IT(h,b) ((h)->Instance->DIER |= (b))
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT = (v))
#define __HAL_TIM_CLEAR_FLAG(h,b) ((h)->Instance->SR &= ~(b))
#define __HAL_TIM_GET_FLAG(h,b) ((h)->Instance->SR & (b))
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *, TIM_OC_InitTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
void HAL_NVIC_SetPriority(IRQn_Type, uint32_t, uint32_t);
void HAL_NVIC_EnableIRQ(IRQn_Type);
typedef struct { unsigned IdType,FilterIndex,FilterType,FilterConfig,FilterID1,FilterID2; } FDCAN_FilterTypeDef;
#define FDCAN_FILTER_RANGE 0
#define FDCAN_FILTER_TO_RXFIFO1 1
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, FDCAN_FilterTypeDef *);
#endif
