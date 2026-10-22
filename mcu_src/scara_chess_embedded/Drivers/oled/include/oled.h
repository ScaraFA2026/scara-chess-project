/* STM32G4 HAL adapter for U8g2's SSD1362 256x64 C driver. */
#ifndef OLED_H
#define OLED_H
#include <stdbool.h>
#include <stddef.h>
#include "stm32g4xx_hal.h"
#include "u8g2.h"
#ifndef U8X8_WITH_USER_PTR
#error "Define U8X8_WITH_USER_PTR globally for ALL wrapper and U8g2 sources"
#endif
#ifndef U8G2_16BIT
#error "Define U8G2_16BIT globally for ALL wrapper and U8g2 sources"
#endif
#ifdef __cplusplus
extern "C" {
#endif
#define OLED_COUNT 3U
#define OLED_WIDTH 256U
#define OLED_HEIGHT 64U
#define OLED_BUFFER_SIZE 2048U
/* Software scheduling budget; validate on hardware before tuning. */
#define OLED_ROW_BUDGET_MS 5U
typedef enum { OLED_1 = 0, OLED_2, OLED_3 } OledId;
typedef enum { OLED_OK = 0, OLED_INVALID_ARGUMENT, OLED_NOT_READY,
               OLED_SPI_ERROR, OLED_SPI_BUSY, OLED_SPI_TIMEOUT } OledStatus;
typedef struct { GPIO_TypeDef *port; uint16_t pin; } OledPin;
typedef struct {
    SPI_HandleTypeDef *spi;
    OledPin cs[OLED_COUNT];
    OledPin dc;                    /* shared by all displays */
    OledPin reset;                 /* active low, shared by all displays */
    uint32_t timeout_ms;           /* per HAL_SPI_Transmit; must be > 0 */
} OledConfig;
struct OledBank;

typedef struct {
    u8g2_t graphics;
    uint8_t framebuffer[OLED_BUFFER_SIZE];
    struct OledBank *bank;
    OledId id;
    HAL_StatusTypeDef last_hal_status;
    uint32_t transfer_started_ms;
    uint32_t transfer_budget_ms;   /* zero outside a bounded row refresh */
} OledDisplay;

typedef struct OledBank {
    OledConfig config;
    OledDisplay displays[OLED_COUNT];
    bool ready;
    uint8_t selected_mask;
} OledBank;
/* Keep OledBank static/global. Never copy/move it after initialization.
 * All calls are blocking, main-loop/task context only, and externally serialized.
 * The shared reset resets all attached displays; init_mask only selects requested CS lines. Retry init on error.
 */
OledStatus oled_init(OledBank *bank, const OledConfig *config);
OledStatus oled_init_mask(OledBank *bank, const OledConfig *config, uint8_t mask);
/* One 8-pixel tile row per call; main-loop shared-bus ownership.
 * No new SPI call starts once OLED_ROW_BUDGET_MS has elapsed. The in-flight
 * HAL call may add its timeout plus tick/CPU/interrupt overhead. */
OledStatus oled_refresh_row(OledBank *bank, OledId id, uint8_t row);
OledStatus oled_clear(OledBank *bank, OledId id);
/* x,y is the top-left text reference; text is UTF-8. Default font: 6x12_tf. */
OledStatus oled_text(OledBank *bank, OledId id, uint16_t x, uint16_t y, const char *text);
OledStatus oled_set_font(OledBank *bank, OledId id, const uint8_t *font);
OledStatus oled_pixel(OledBank *bank, OledId id, uint16_t x, uint16_t y, bool on);
OledStatus oled_read_pixel(OledBank *bank, OledId id, uint16_t x, uint16_t y, bool *on);
OledStatus oled_line(OledBank *bank, OledId id, uint16_t x0, uint16_t y0,
                     uint16_t x1, uint16_t y1, bool on);
OledStatus oled_rect(OledBank *bank, OledId id, uint16_t x, uint16_t y,
                     uint16_t width, uint16_t height, bool filled, bool on);
/* XBM: horizontal rows, LSB-first bits, ceil(width/8) bytes per row. */
OledStatus oled_bitmap(OledBank *bank, OledId id, uint16_t x, uint16_t y,
                       uint16_t width, uint16_t height, const uint8_t *bits, size_t size);
/* Raw framebuffer is vertical bytes: index=x+256*(y/8), bit=y%8.
 * Buffer read/write does NOT access the OLED over SPI. */
OledStatus oled_buffer_read(OledBank *bank, OledId id, size_t offset, void *data, size_t size);
OledStatus oled_buffer_write(OledBank *bank, OledId id, size_t offset, const void *data, size_t size);
/* Drawing affects RAM only. refresh sends one complete framebuffer. */
OledStatus oled_refresh(OledBank *bank, OledId id);
OledStatus oled_refresh_all(OledBank *bank);
OledStatus oled_set_contrast(OledBank *bank, OledId id, uint8_t contrast);
OledStatus oled_set_power(OledBank *bank, OledId id, bool on);
#ifdef __cplusplus
}
#endif
#endif
