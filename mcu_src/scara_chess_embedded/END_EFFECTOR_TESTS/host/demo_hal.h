#ifndef END_EFFECTOR_DEMO_HOST_HAL_H
#define END_EFFECTOR_DEMO_HOST_HAL_H
#define __MAIN_H
#include <stdint.h>

typedef struct { unsigned id; } GPIO_TypeDef;
typedef struct { unsigned unused; } SPI_HandleTypeDef;
typedef struct { unsigned unused; } TIM_HandleTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
extern GPIO_TypeDef gpio_b;
#define BUTTON1_GPIO_Port (&gpio_b)
#define BUTTON1_Pin 1U
#define BUTTON2_GPIO_Port (&gpio_b)
#define BUTTON2_Pin 2U
#define TIM_CHANNEL_1 0U
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
#endif
