#ifndef END_EFFECTOR_HOST_HAL_H
#define END_EFFECTOR_HOST_HAL_H
/* Replace STM32 register/HAL access only; production headers and TMC code are
 * compiled unchanged. The peripheral values model this board's pin mapping. */
#define __MAIN_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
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
#define STEP_EF_DIR_GPIO_Port GPIOB
#define STEP_EF_DIR_Pin (1U << 2)
#define CS_J2_SETUP_GPIO_Port GPIOC
#define CS_J2_SETUP_Pin (1U << 8)
#define STEP_EF_CS_GPIO_Port GPIOA
#define STEP_EF_CS_Pin (1U << 15)
#define CS_SCREEN1_GPIO_Port GPIOC
#define CS_SCREEN1_Pin (1U << 9)
#define CS_SCREEN2_GPIO_Port GPIOA
#define CS_SCREEN2_Pin (1U << 8)
#define CS_SCREEN3_GPIO_Port GPIOA
#define CS_SCREEN3_Pin (1U << 9)
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin (1U << 12)
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t CR1, PSC, ARR, RCR, EGR, CNT, SR, DIER; } TIM_TypeDef;
extern TIM_TypeDef host_lift_timer, host_rotation_timer;
#define TIM1 (&host_lift_timer)
#define TIM3 (&host_rotation_timer)
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { int unused; } SPI_HandleTypeDef;
typedef struct { uint32_t OCMode, Pulse, OCPolarity, OCNPolarity; } TIM_OC_InitTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern RCC_TypeDef rcc;
#define RCC (&rcc)
#define RCC_CFGR_PPRE1 1U
#define RCC_CFGR_PPRE2 2U
#define TIM_IT_UPDATE 1U
#define TIM_CR1_CEN 1U
#define TIM_CR1_OPM 8U
#define TIM_FLAG_UPDATE 1U
#define TIM_EGR_UG 1U
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_OCMODE_PWM2 1U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_HIGH 0U
#define TIM1_UP_TIM16_IRQn 1U
#define TIM3_IRQn 3U
#define RESET 0U
typedef unsigned IRQn_Type;
#define __HAL_TIM_DISABLE_IT(h,f) ((h)->Instance->DIER &= ~(f))
#define __HAL_TIM_ENABLE_IT(h,f) ((h)->Instance->DIER |= (f))
#define __HAL_TIM_SET_COUNTER(h,v) ((h)->Instance->CNT = (v))
#define __HAL_TIM_CLEAR_FLAG(h,f) ((h)->Instance->SR &= ~(f))
#define __HAL_TIM_GET_FLAG(h,f) ((h)->Instance->SR & (f))
#define __HAL_TIM_GET_IT_SOURCE(h,f) ((h)->Instance->DIER & (f))
uint32_t host_get_primask(void);
void host_disable_irq(void);
void host_set_primask(uint32_t value);
#define __get_PRIMASK host_get_primask
#define __disable_irq host_disable_irq
#define __set_PRIMASK host_set_primask
void host_wfi(void);
#define __WFI host_wfi
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *, uint8_t *, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *, TIM_OC_InitTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
void HAL_NVIC_SetPriority(IRQn_Type, unsigned, unsigned);
void HAL_NVIC_EnableIRQ(IRQn_Type);
#endif
