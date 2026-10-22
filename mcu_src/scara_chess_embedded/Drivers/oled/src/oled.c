#include "oled.h"
#include <string.h>

static void pin_write(OledPin pin, bool high) {
    HAL_GPIO_WritePin(pin.port, pin.pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static bool pin_valid(OledPin pin) {
    return pin.port != NULL && pin.pin != 0U && (pin.pin & (pin.pin - 1U)) == 0U;
}
static bool same_pin(OledPin a, OledPin b) { return a.port == b.port && a.pin == b.pin; }
static void deselect_all(OledBank *bank) {
    for (unsigned i = 0; i < OLED_COUNT; ++i) pin_write(bank->config.cs[i], true);
}
static OledStatus status_of(HAL_StatusTypeDef status) {
    switch (status) {
    case HAL_OK: return OLED_OK;
    case HAL_BUSY: return OLED_SPI_BUSY;
    case HAL_TIMEOUT: return OLED_SPI_TIMEOUT;
    default: return OLED_SPI_ERROR;
    }
}
static OledStatus check(OledBank *bank, OledId id) {
    if (bank == NULL || (unsigned)id >= OLED_COUNT) return OLED_INVALID_ARGUMENT;
    return bank->ready && (bank->selected_mask & (1U << id)) ? OLED_OK : OLED_NOT_READY;
}
#define CHECK_DISPLAY() do { OledStatus s = check(bank, id); if (s != OLED_OK) return s; } while (0)

static uint8_t spi_callback(u8x8_t *u8x8, uint8_t msg, uint8_t arg, void *data) {
    OledDisplay *display = (OledDisplay *)u8x8_GetUserPtr(u8x8);
    OledBank *bank = display->bank;
    /* U8g2's void APIs do not propagate all callback failures. Latch the first
     * HAL error, suppress further bytes, but always honor END_TRANSFER. */
    if (msg == U8X8_MSG_BYTE_END_TRANSFER) {
        pin_write(bank->config.cs[display->id], true);
        return 1;
    }
    if (display->last_hal_status != HAL_OK) return 0;
    switch (msg) {
    case U8X8_MSG_BYTE_INIT:
        pin_write(bank->config.cs[display->id], true);
        return 1;
    case U8X8_MSG_BYTE_START_TRANSFER:
        deselect_all(bank);
        pin_write(bank->config.cs[display->id], false);
        return 1;
    case U8X8_MSG_BYTE_SET_DC:
        pin_write(bank->config.dc, arg != 0U);
        return 1;
    case U8X8_MSG_BYTE_SEND:
        if (arg == 0U) return 1;
        if (display->transfer_budget_ms != 0U &&
            (uint32_t)(HAL_GetTick() - display->transfer_started_ms) >= display->transfer_budget_ms) {
            display->last_hal_status = HAL_TIMEOUT;
            return 0;
        }
        display->last_hal_status = HAL_SPI_Transmit(bank->config.spi,
                            (uint8_t *)data, arg, bank->config.timeout_ms);
        return display->last_hal_status == HAL_OK;
    default:
        return 0;
    }
}
static uint8_t gpio_callback(u8x8_t *u8x8, uint8_t msg, uint8_t arg, void *data) {
    (void)u8x8; (void)data;
    switch (msg) {
    case U8X8_MSG_GPIO_AND_DELAY_INIT: return 1; /* already configured by CubeMX */
    case U8X8_MSG_GPIO_RESET:
        /* Shared reset is pulsed ONCE by oled_init, never per-display. */
        return 1;
    case U8X8_MSG_DELAY_MILLI:
        if (arg != 0U) HAL_Delay(arg);
        return 1;
    case U8X8_MSG_DELAY_10MICRO:
    case U8X8_MSG_DELAY_100NANO:
    case U8X8_MSG_DELAY_NANO:
        /* Conservative millisecond rounding; not a software SPI clock source. */
        if (arg != 0U) HAL_Delay(1);
        return 1;
    default: return 0;
    }
}

OledStatus oled_init(OledBank *bank, const OledConfig *config) {
    return oled_init_mask(bank, config, 7U);
}
OledStatus oled_init_mask(OledBank *bank, const OledConfig *config, uint8_t mask) {
    if (mask == 0U || (mask & ~7U) || bank == NULL || config == NULL || config->spi == NULL ||
        config->timeout_ms == 0U || !pin_valid(config->dc) || !pin_valid(config->reset))
        return OLED_INVALID_ARGUMENT;
    /* Allow caller to pass &bank->config when reinitializing. */
    OledConfig copy = *config;
    OledPin pins[OLED_COUNT + 2U] = { copy.cs[0], copy.cs[1], copy.cs[2], copy.dc, copy.reset };
    for (unsigned i = 0; i < OLED_COUNT + 2U; ++i) {
        if (!pin_valid(pins[i])) return OLED_INVALID_ARGUMENT;
        for (unsigned j = 0; j < i; ++j)
            if (same_pin(pins[i], pins[j])) return OLED_INVALID_ARGUMENT;
    }
    memset(bank, 0, sizeof(*bank));
    bank->config = copy;
    bank->selected_mask = mask;
    deselect_all(bank);
    pin_write(copy.dc, false);
    pin_write(copy.reset, true);
    HAL_Delay(100);
    pin_write(copy.reset, false);
    HAL_Delay(100);
    pin_write(copy.reset, true);
    HAL_Delay(100);
    for (unsigned i = 0; i < OLED_COUNT; ++i) {
        if (!(mask & (1U << i))) continue;
        OledDisplay *d = &bank->displays[i];
        d->bank = bank;
        d->id = (OledId)i;
        /* Equivalent to the SSD1362 full-buffer constructor, but supply our
         * OWN buffer. The stock constructor's static buffer can alias screens. */
        u8g2_SetupDisplay(&d->graphics, u8x8_d_ssd1362_256x64, u8x8_cad_001,
                         spi_callback, gpio_callback);
        u8g2_SetupBuffer(&d->graphics, d->framebuffer, 8,
                        u8g2_ll_hvline_vertical_top_lsb, U8G2_R0);
        u8g2_SetUserPtr(&d->graphics, d);
        d->last_hal_status = HAL_OK;
        u8g2_InitDisplay(&d->graphics);
        u8g2_SetFont(&d->graphics, u8g2_font_6x12_tf);
        u8g2_SetFontPosTop(&d->graphics);
        u8g2_SetFontMode(&d->graphics, 1); /* transparent text background */
        u8g2_ClearBuffer(&d->graphics);
        u8g2_SendBuffer(&d->graphics); /* blank RAM before display-on */
        u8g2_SetPowerSave(&d->graphics, 0);
        deselect_all(bank);
        if (d->last_hal_status != HAL_OK) return status_of(d->last_hal_status);
    }
    bank->ready = true;
    return OLED_OK;
}
OledStatus oled_clear(OledBank *bank, OledId id) {
    CHECK_DISPLAY(); u8g2_ClearBuffer(&bank->displays[id].graphics); return OLED_OK;
}
OledStatus oled_text(OledBank *bank, OledId id, uint16_t x, uint16_t y, const char *text) {
    CHECK_DISPLAY();
    if (!text || x >= OLED_WIDTH || y >= OLED_HEIGHT) return OLED_INVALID_ARGUMENT;
    u8g2_t *g = &bank->displays[id].graphics;
    u8g2_SetDrawColor(g, 1); u8g2_DrawUTF8(g, x, y, text); return OLED_OK;
}
OledStatus oled_set_font(OledBank *bank, OledId id, const uint8_t *font) {
    CHECK_DISPLAY(); if (!font) return OLED_INVALID_ARGUMENT;
    u8g2_SetFont(&bank->displays[id].graphics, font); return OLED_OK;
}
OledStatus oled_pixel(OledBank *bank, OledId id, uint16_t x, uint16_t y, bool on) {
    CHECK_DISPLAY(); if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return OLED_INVALID_ARGUMENT;
    u8g2_t *g = &bank->displays[id].graphics;
    u8g2_SetDrawColor(g, on ? 1 : 0); u8g2_DrawPixel(g, x, y); return OLED_OK;
}
OledStatus oled_read_pixel(OledBank *bank, OledId id, uint16_t x, uint16_t y, bool *on) {
    CHECK_DISPLAY(); if (!on || x >= OLED_WIDTH || y >= OLED_HEIGHT) return OLED_INVALID_ARGUMENT;
    *on = (bank->displays[id].framebuffer[x + OLED_WIDTH * (y / 8U)] & (1U << (y % 8U))) != 0U;
    return OLED_OK;
}
OledStatus oled_line(OledBank *bank, OledId id, uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, bool on) {
    CHECK_DISPLAY();
    if (x0 >= OLED_WIDTH || x1 >= OLED_WIDTH || y0 >= OLED_HEIGHT || y1 >= OLED_HEIGHT)
        return OLED_INVALID_ARGUMENT;
    u8g2_t *g = &bank->displays[id].graphics;
    u8g2_SetDrawColor(g, on ? 1 : 0); u8g2_DrawLine(g, x0, y0, x1, y1); return OLED_OK;
}
static bool rect_valid(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    return x < OLED_WIDTH && y < OLED_HEIGHT && w > 0U && h > 0U &&
           w <= OLED_WIDTH - x && h <= OLED_HEIGHT - y;
}
OledStatus oled_rect(OledBank *bank, OledId id, uint16_t x, uint16_t y, uint16_t w, uint16_t h, bool filled, bool on) {
    CHECK_DISPLAY(); if (!rect_valid(x, y, w, h)) return OLED_INVALID_ARGUMENT;
    u8g2_t *g = &bank->displays[id].graphics;
    u8g2_SetDrawColor(g, on ? 1 : 0);
    if (filled) u8g2_DrawBox(g, x, y, w, h); else u8g2_DrawFrame(g, x, y, w, h);
    return OLED_OK;
}
OledStatus oled_bitmap(OledBank *bank, OledId id, uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *bits, size_t size) {
    CHECK_DISPLAY();
    if (!bits || !rect_valid(x, y, w, h) || size < ((size_t)w + 7U) / 8U * h)
        return OLED_INVALID_ARGUMENT;
    u8g2_t *g = &bank->displays[id].graphics;
    u8g2_SetDrawColor(g, 1); u8g2_SetBitmapMode(g, 0); /* opaque bitmap */
    u8g2_DrawXBM(g, x, y, w, h, bits); return OLED_OK;
}
OledStatus oled_buffer_read(OledBank *bank, OledId id, size_t offset, void *data, size_t size) {
    CHECK_DISPLAY();
    if (offset > OLED_BUFFER_SIZE || size > OLED_BUFFER_SIZE - offset || (size && !data))
        return OLED_INVALID_ARGUMENT;
    if (size) memmove(data, bank->displays[id].framebuffer + offset, size);
    return OLED_OK;
}
OledStatus oled_buffer_write(OledBank *bank, OledId id, size_t offset, const void *data, size_t size) {
    CHECK_DISPLAY();
    if (offset > OLED_BUFFER_SIZE || size > OLED_BUFFER_SIZE - offset || (size && !data))
        return OLED_INVALID_ARGUMENT;
    if (size) memmove(bank->displays[id].framebuffer + offset, data, size);
    return OLED_OK;
}
OledStatus oled_refresh(OledBank *bank, OledId id) {
    CHECK_DISPLAY(); OledDisplay *d = &bank->displays[id];
    d->last_hal_status = HAL_OK; u8g2_SendBuffer(&d->graphics);
    deselect_all(bank); return status_of(d->last_hal_status);
}
OledStatus oled_refresh_all(OledBank *bank) {
    if (bank == NULL) return OLED_INVALID_ARGUMENT;
    if (!bank->ready || bank->selected_mask == 0U) return OLED_NOT_READY;
    for (unsigned i = 0; i < OLED_COUNT; ++i) {
        if (!(bank->selected_mask & (1U << i))) continue;
        OledStatus s = oled_refresh(bank, (OledId)i); if (s != OLED_OK) return s;
    }
    return OLED_OK;
}
OledStatus oled_set_contrast(OledBank *bank, OledId id, uint8_t contrast) {
    CHECK_DISPLAY(); OledDisplay *d = &bank->displays[id];
    d->last_hal_status = HAL_OK; u8g2_SetContrast(&d->graphics, contrast);
    deselect_all(bank); return status_of(d->last_hal_status);
}
OledStatus oled_set_power(OledBank *bank, OledId id, bool on) {
    CHECK_DISPLAY(); OledDisplay *d = &bank->displays[id];
    d->last_hal_status = HAL_OK; u8g2_SetPowerSave(&d->graphics, on ? 0 : 1);
    deselect_all(bank); return status_of(d->last_hal_status);
}

OledStatus oled_refresh_row(OledBank *bank, OledId id, uint8_t row) {
    CHECK_DISPLAY();
    if (row >= 8U) return OLED_INVALID_ARGUMENT;
    OledDisplay *d = &bank->displays[id];
    d->last_hal_status = HAL_OK;
    d->transfer_started_ms = HAL_GetTick();
    d->transfer_budget_ms = OLED_ROW_BUDGET_MS;
    u8g2_UpdateDisplayArea(&d->graphics, 0, row, 32, 1);
    d->transfer_budget_ms = 0U;
    deselect_all(bank);
    return status_of(d->last_hal_status);
}
