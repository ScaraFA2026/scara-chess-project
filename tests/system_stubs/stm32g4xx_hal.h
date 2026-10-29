#ifndef SYSTEM_TEST_HAL_H
#define SYSTEM_TEST_HAL_H
#include <stdint.h>
#define STM32G4xx_HAL_FDCAN_H
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
/* Full-system tests substitute the decoded UART frame boundary. Actual UART
 * registers, COBS framing and interrupt callbacks have their own HAL tests. */
typedef struct { unsigned unused; } UART_HandleTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct {
  uint32_t odr, idr;
} GPIO_TypeDef;
typedef struct {
  uint32_t DataSize, CLKPolarity, CLKPhase, FirstBit;
} SPI_InitTypeDef;
typedef struct {
  void *Instance;
  SPI_InitTypeDef Init;
} SPI_HandleTypeDef;
typedef struct {
  uint32_t unused;
} FDCAN_HandleTypeDef;
typedef struct {
  uint32_t CR1, BDTR, CCMR1, CCER, ARR, CCR1, RCR, CNT, SR, SMCR, DIER, PSC,
      CCR2, EGR;
} TIM_TypeDef;
typedef struct {
  uint32_t Prescaler, Period, RepetitionCounter;
} TIM_InitTypeDef;
typedef struct {
  uint32_t Request, Mode, Direction, PeriphDataAlignment, MemDataAlignment,
      MemInc, PeriphInc;
} DMA_InitTypeDef;
typedef struct {
  DMA_InitTypeDef Init;
} DMA_HandleTypeDef;
typedef struct {
  TIM_TypeDef *Instance;
  TIM_InitTypeDef Init;
  DMA_HandleTypeDef *hdma[4];
  uint32_t Channel;
} TIM_HandleTypeDef;
typedef struct {
  uint32_t APB2ENR, APB1ENR1, CRRCR, CCIPR, CFGR;
} RCC_TypeDef;
typedef struct {
  uint32_t CR, SR, DR;
} RNG_TypeDef;
typedef struct {
  uint32_t DEMCR;
} CoreDebug_Type;
typedef struct {
  uint32_t CYCCNT, CTRL;
} DWT_Type;
typedef struct {
  uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
  uint32_t Identifier, IdType, RxFrameType, FDFormat, DataLength, BitRateSwitch;
} FDCAN_RxHeaderTypeDef;
typedef struct {
  uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator,
      BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef struct {
  uint32_t BusOff;
} FDCAN_ProtocolStatusTypeDef;
extern GPIO_TypeDef fake_gpio[3];
extern TIM_TypeDef fake_tim, fake_tim2, fake_tim3, fake_tim4;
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
#define TIM2 (&fake_tim2)
#define TIM3 (&fake_tim3)
#define RCC (&fake_rcc)
#define RNG (&fake_rng)
#define CoreDebug (&fake_core)
#define DWT (&fake_dwt)
#define RCC_APB1ENR1_TIM3EN 1U
#define RCC_APB2ENR_TIM1EN 1U
#define TIM_CR1_CEN 1U
#define TIM_CCER_CC1E 1U
#define TIM_BDTR_MOE 32768U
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
#define MODIFY_REG(r, m, v) ((r) = ((r) & ~(m)) | (v))
#define __HAL_RCC_RNG_CLK_ENABLE() ((void)0)
#define __HAL_TIM_GET_COUNTER(t) ((t)->Instance->CNT)
#define __HAL_FDCAN_GET_FLAG(h, f) (0U)
#define __HAL_FDCAN_CLEAR_FLAG(h, f) ((void)(h), (void)(f))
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
#define FDCAN_BRS_OFF 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_DLC_BYTES_12 9U
#define FDCAN_DLC_BYTES_16 10U
#define FDCAN_DLC_BYTES_20 11U
#define FDCAN_DLC_BYTES_24 12U
#define FDCAN_DLC_BYTES_32 13U
#define FDCAN_DLC_BYTES_48 14U
#define FDCAN_DLC_BYTES_64 15U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_NO_TX_EVENTS 0U
#define TIM_CHANNEL_ALL 0U
#define LED_GREEN 0U
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_Encoder_Stop(TIM_HandleTypeDef *, uint32_t);
void BSP_LED_Off(unsigned);
void BSP_LED_Toggle(unsigned);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *,
                                         FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t,
                                               uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *,
                                                  uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *,
                                                      uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t,
                                         FDCAN_RxHeaderTypeDef *, uint8_t *);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *,
                                                FDCAN_TxHeaderTypeDef *,
                                                uint8_t *);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *,
                                              FDCAN_ProtocolStatusTypeDef *);

typedef struct {
  uint32_t Pin, Mode, Pull, Speed, Alternate;
} GPIO_InitTypeDef;
#define RCC_CFGR_PPRE1 0x700
#define TIM_CHANNEL_2 4
#define TIM_CR1_URS 4
#define TIM_CR1_ARPE 128
#define TIM_CCMR1_OC2PE 0x800
#define TIM_CCMR1_OC2M 0x01007000
#define TIM_OCMODE_FORCED_INACTIVE 0x40
#define TIM_CCER_CC2E 16
#define TIM_EGR_UG 1
#define TIM_DIER_UIE 1
#define __get_PRIMASK() (fake_primask)
#define __disable_irq() ((void)(fake_primask = 1))
#define __set_PRIMASK(p) ((void)(fake_primask = (p)))
uint32_t HAL_RCC_GetPCLK1Freq(void);
#define RCC_CFGR_PPRE2 0x3800
#define TIM_CHANNEL_1 0
#define TIM_CR1_OPM 8
#define TIM_CR1_DIR 16
#define TIM_CR1_CMS 96
#define TIM_CCMR1_OC1M 0x10070
#define TIM_CCMR1_CC1S 3
#define TIM_OCMODE_PWM2 0x70
#define TIM_CCER_CC1P 2
#define TIM_EVENTSOURCE_UPDATE 1
#define TIM_FLAG_UPDATE 1
#define SPI_DATASIZE_8BIT 8
#define SPI_DATASIZE_16BIT 16
#define SPI_POLARITY_LOW 0
#define SPI_POLARITY_HIGH 1
#define SPI_PHASE_2EDGE 1
#define SPI_FIRSTBIT_MSB 0
#define HAL_SPI_STATE_READY 0
#define GPIO_MODE_OUTPUT_PP 1
#define DMA_REQUEST_TIM2_CH2 1
#define DMA_NORMAL 0
#define DMA_MEMORY_TO_PERIPH 1
#define DMA_PDATAALIGN_HALFWORD 1
#define DMA_MDATAALIGN_HALFWORD 1
#define DMA_MINC_ENABLE 1
#define DMA_PINC_DISABLE 0
#define TIM_DMA_ID_CC2 1
#define TIM_DIER_CC2DE 512
#define TIM_FLAG_CC2 4
#define HAL_TIM_ACTIVE_CHANNEL_2 2
#define GPIO_AF1_TIM2 1
#define GPIO_MODE_AF_PP 2
HAL_StatusTypeDef HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *, uint32_t,
                                        const uint32_t *, uint16_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop_DMA(TIM_HandleTypeDef *, uint32_t);
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *);
#define GPIO_NOPULL 0
#define GPIO_SPEED_FREQ_LOW 0
#define __NOP() ((void)0)
#define __HAL_TIM_SET_COUNTER(t, x) ((t)->Instance->CNT = (x))
#define __HAL_TIM_CLEAR_FLAG(t, f) ((t)->Instance->SR &= ~(f))
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
void HAL_GPIO_Init(GPIO_TypeDef *, GPIO_InitTypeDef *);
int HAL_SPI_GetState(SPI_HandleTypeDef *);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *,
                                          uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *, uint32_t);
void HAL_Delay(uint32_t);
#endif
