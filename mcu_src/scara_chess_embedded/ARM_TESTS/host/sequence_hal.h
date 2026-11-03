#ifndef ARM_SEQUENCE_HOST_HAL_H
#define ARM_SEQUENCE_HOST_HAL_H

/* Suppress the real board header while compiling the unmodified sequence.
 * No STM32 peripheral or physical actuator is accessed by this harness. */
#define __MAIN_H
#include <stdbool.h>
#include <stdint.h>

typedef struct { unsigned id; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
extern GPIO_TypeDef host_gpio_a, host_gpio_b, host_gpio_c;
#define GPIOA (&host_gpio_a)
#define GPIOB (&host_gpio_b)
#define GPIOC (&host_gpio_c)

#define BUTTON1_GPIO_Port GPIOB
#define BUTTON1_Pin (1U << 0)
#define BUTTON2_GPIO_Port GPIOB
#define BUTTON2_Pin (1U << 1)
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port GPIOB
#define ELECTRO_MAGNET_TOGGLE_Pin (1U << 12)
#define STEP_J2_EN_GPIO_Port GPIOA
#define STEP_J2_EN_Pin (1U << 6)
#define STEP_EF_EN_GPIO_Port GPIOB
#define STEP_EF_EN_Pin (1U << 10)
#define CS_J2_SETUP_Pin (1U << 8)
#define CS_SCREEN1_Pin (1U << 9)
#define STEP_EF_CS_Pin (1U << 15)
#define CS_SCREEN2_Pin (1U << 8)
#define CS_SCREEN3_Pin (1U << 9)

uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState value);
#endif
