#ifndef LED_HAL_STUB_H
#define LED_HAL_STUB_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t level, mode; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct { uint32_t Request, Mode, Direction, PeriphDataAlignment, MemDataAlignment, MemInc, PeriphInc; } DMA_InitTypeDef;
typedef struct { DMA_InitTypeDef Init; } DMA_HandleTypeDef;
typedef struct { uint32_t CR1, DIER, PSC, ARR, CCR2, CNT, EGR, SR; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; uint32_t Channel; DMA_HandleTypeDef *hdma[2]; } TIM_HandleTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern TIM_TypeDef led_test_tim2;
extern RCC_TypeDef led_test_rcc;
extern uint32_t led_test_primask;
#define TIM2 (&led_test_tim2)
#define RCC (&led_test_rcc)
#define RCC_CFGR_PPRE1 0x700
#define TIM_CHANNEL_2 4U
#define HAL_TIM_ACTIVE_CHANNEL_2 2U
#define TIM_DMA_ID_CC2 1U
#define TIM_DIER_CC2DE 0x400U
#define TIM_CR1_CEN 1U
#define TIM_CR1_OPM 8U
#define TIM_EGR_UG 1U
#define TIM_FLAG_UPDATE 1U
#define TIM_FLAG_CC2 4U
#define DMA_REQUEST_TIM2_CH2 57U
#define DMA_NORMAL 0U
#define DMA_MEMORY_TO_PERIPH 1U
#define DMA_PDATAALIGN_HALFWORD 2U
#define DMA_MDATAALIGN_HALFWORD 2U
#define DMA_MINC_ENABLE 1U
#define DMA_PINC_DISABLE 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_AF1_TIM2 1U
#define __get_PRIMASK() (led_test_primask)
#define __disable_irq() ((void)(led_test_primask = 1U))
#define __set_PRIMASK(p) ((void)(led_test_primask = (p)))
#define __HAL_TIM_CLEAR_FLAG(t, f) ((t)->Instance->SR &= ~(f))
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
void HAL_GPIO_Init(GPIO_TypeDef *, GPIO_InitTypeDef *);
HAL_StatusTypeDef HAL_TIM_PWM_Start_DMA(TIM_HandleTypeDef *, uint32_t, const uint32_t *, uint16_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop_DMA(TIM_HandleTypeDef *, uint32_t);
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *);
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *);
#endif
