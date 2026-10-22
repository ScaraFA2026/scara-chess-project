#ifndef OLED_TEST_HAL_H
#define OLED_TEST_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t odr; } GPIO_TypeDef;
typedef struct { unsigned unused; } SPI_HandleTypeDef;
void HAL_GPIO_WritePin(GPIO_TypeDef *,uint16_t,GPIO_PinState);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *,uint8_t *,uint16_t,uint32_t);
void HAL_Delay(uint32_t);
uint32_t HAL_GetTick(void);
#endif
