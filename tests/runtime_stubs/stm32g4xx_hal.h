#ifndef RUNTIME_TEST_HAL_H
#define RUNTIME_TEST_HAL_H
#include <stdint.h>
#define STM32G4xx_HAL_FDCAN_H
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t value; } GPIO_TypeDef;
typedef struct { uint32_t unused; } SPI_HandleTypeDef;
typedef struct { uint32_t unused; } FDCAN_HandleTypeDef;
typedef struct { uint32_t CR1,CCER,BDTR,CNT,DIER; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t APB2ENR,APB1ENR1,CRRCR,CCIPR; } RCC_TypeDef;
typedef struct { uint32_t CR,SR,DR; } RNG_TypeDef;
typedef struct { uint32_t DEMCR; } CoreDebug_Type;
typedef struct { uint32_t CYCCNT,CTRL; } DWT_Type;
typedef struct { uint32_t IdType,FilterIndex,FilterType,FilterConfig,FilterID1,FilterID2; } FDCAN_FilterTypeDef;
typedef struct { uint32_t Identifier,IdType,RxFrameType,FDFormat,DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct { uint32_t Identifier,IdType,TxFrameType,DataLength,ErrorStateIndicator,BitRateSwitch,FDFormat,TxEventFifoControl; } FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
extern GPIO_TypeDef fake_gpio[3];
extern TIM_TypeDef fake_tim, fake_tim3;
extern uint32_t fake_primask;
extern RCC_TypeDef fake_rcc;
extern RNG_TypeDef fake_rng;
extern CoreDebug_Type fake_core;
extern DWT_Type fake_dwt;
extern uint32_t SystemCoreClock;
#define GPIOA (&fake_gpio[0])
#define GPIOB (&fake_gpio[1])
#define GPIOC (&fake_gpio[2])
#define TIM1 (&fake_tim)
#define TIM3 (&fake_tim3)
#define __get_PRIMASK() (fake_primask)
#define __disable_irq() ((void)(fake_primask=1U))
#define __set_PRIMASK(p) ((void)(fake_primask=(p)))
#define RCC (&fake_rcc)
#define RNG (&fake_rng)
#define CoreDebug (&fake_core)
#define DWT (&fake_dwt)
#define RCC_APB2ENR_TIM1EN 1U
#define RCC_APB1ENR1_TIM3EN 2U
#define TIM_CCER_CC2E 16U
#define TIM_CR1_CEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_BDTR_MOE 1U
#define RCC_CRRCR_HSI48ON 1U
#define RCC_CRRCR_HSI48RDY 2U
#define RCC_CCIPR_CLK48SEL 3U
#define RNG_CR_RNGEN 1U
#define RNG_SR_DRDY 1U
#define RNG_SR_CECS 2U
#define RNG_SR_SECS 4U
#define RNG_SR_CEIS 8U
#define RNG_SR_SEIS 16U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define MODIFY_REG(r,m,v) ((r)=((r)&~(m))|(v))
#define __HAL_RCC_RNG_CLK_ENABLE() ((void)0)
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->CNT)
#define __HAL_FDCAN_GET_FLAG(h,f) (0U)
#define __HAL_FDCAN_CLEAR_FLAG(h,f) ((void)(h),(void)(f))
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_FILTER_MASK 0U
#define FDCAN_FILTER_TO_RXFIFO1 1U
#define FDCAN_FILTER_TO_RXFIFO0 0U
#define FDCAN_REJECT 0U
#define FDCAN_ACCEPT_IN_RX_FIFO0 1U
#define FDCAN_REJECT_REMOTE 0U
#define FDCAN_RX_FIFO1 1U
#define FDCAN_RX_FIFO0 0U
#define FDCAN_RX_FIFO_BLOCKING 0U
#define FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST 1U
#define FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST 2U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_FD_CAN 1U
#define FDCAN_DLC_BYTES_64 15U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_NO_TX_EVENTS 0U
#define TIM_CHANNEL_ALL 0U
#define LED_GREEN 0U
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef*,uint16_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef*,uint32_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef*,uint32_t);
void BSP_LED_Off(unsigned);
void BSP_LED_Toggle(unsigned);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef*,FDCAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef*,uint32_t,uint32_t,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef*,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef*,uint32_t,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef*);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef*,uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef*,uint32_t,FDCAN_RxHeaderTypeDef*,uint8_t*);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef*,FDCAN_TxHeaderTypeDef*,uint8_t*);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef*,FDCAN_ProtocolStatusTypeDef*);
#endif
