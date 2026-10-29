#ifndef SYSTEM_TEST_OLED_H
#define SYSTEM_TEST_OLED_H
#include "stm32g4xx_hal.h"
#include <stdbool.h>
typedef enum { OLED_1, OLED_2, OLED_3 } OledId;
typedef enum {
  OLED_OK,
  OLED_INVALID_ARGUMENT,
  OLED_NOT_READY,
  OLED_SPI_ERROR
} OledStatus;
typedef struct {
  GPIO_TypeDef *port;
  uint16_t pin;
} OledPin;
typedef struct {
  SPI_HandleTypeDef *spi;
  OledPin cs[3], dc, reset;
  uint32_t timeout_ms;
} OledConfig;
typedef struct {
  bool ready;
  uint8_t selected_mask;
} OledBank;
OledStatus oled_init_mask(OledBank *, const OledConfig *, uint8_t);
OledStatus oled_text(OledBank *, OledId, uint16_t, uint16_t, const char *);
OledStatus oled_clear(OledBank *, OledId);
OledStatus oled_refresh_row(OledBank *, OledId, uint8_t);
#endif
