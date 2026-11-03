#ifndef ARM_J2_HOST_HAL_H
#define ARM_J2_HOST_HAL_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
typedef struct { uint32_t pins; } GPIO_TypeDef;
extern GPIO_TypeDef gpio_a, gpio_b, gpio_c;
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define GPIOC (&gpio_c)
#define STEP_J2_EN_GPIO_Port GPIOA
#define STEP_J2_EN_Pin (1U << 6)
#define STEP_EF_EN_GPIO_Port GPIOB
#define STEP_EF_EN_Pin (1U << 10)
#define DIR_J2_GPIO_Port GPIOC
#define DIR_J2_Pin (1U << 1)
#define CS_J2_SETUP_GPIO_Port GPIOC
#define CS_J2_SETUP_Pin (1U << 8)
#define CS_SCREEN1_Pin (1U << 9)
#define STEP_EF_CS_Pin (1U << 15)
#define CS_SCREEN2_Pin (1U << 8)
#define CS_SCREEN3_Pin (1U << 9)
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t CR1, PSC, ARR, RCR, EGR, CNT, SR, DIER; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { int unused; } SPI_HandleTypeDef;
typedef struct { uint32_t OCMode, Pulse, OCPolarity, OCNPolarity; } TIM_OC_InitTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern RCC_TypeDef rcc;
#define RCC (&rcc)
#define RCC_CFGR_PPRE2 1U
#define TIM_IT_UPDATE 1U
#define TIM_CR1_CEN 1U
#define TIM_CR1_OPM 8U
#define TIM_FLAG_UPDATE 1U
#define TIM_EGR_UG 1U
#define TIM_CHANNEL_1 0U
#define TIM_OCMODE_PWM2 1U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_HIGH 0U
#define TIM1_UP_TIM16_IRQn 1U
#define RESET 0U
#define __HAL_TIM_DISABLE_IT(h,f) ((h)->Instance->DIER &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,f) ((h)->Instance->DIER |= (f))
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT = (v))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_GET_FLAG(h,f) ((h)->Instance->SR & (f))
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t m) { (void)m; }
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *, TIM_OC_InitTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
void HAL_NVIC_SetPriority(unsigned, unsigned, unsigned);
void HAL_NVIC_EnableIRQ(unsigned);
#endif
