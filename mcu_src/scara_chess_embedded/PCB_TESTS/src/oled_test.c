#include "oled_test.h"
#include "main.h"

extern SPI_HandleTypeDef hspi3;

/* The driver retains pointers into this bank, so it must stay in static storage. */
static OledBank screens;
static OledTestStatus status_display;

OledStatus oled_test_init(void)
{
    const OledConfig config = {
        .spi = &hspi3,
        .cs = {
            { CS_SCREEN1_GPIO_Port, CS_SCREEN1_Pin },
            { CS_SCREEN2_GPIO_Port, CS_SCREEN2_Pin },
            { CS_SCREEN3_GPIO_Port, CS_SCREEN3_Pin },
        },
        .dc = { OLED_DC_GPIO_Port, OLED_DC_Pin },
        .reset = { OLED_RST_GPIO_Port, OLED_RST_Pin },
        .timeout_ms = 50U,
    };
    static const char *const labels[OLED_COUNT] = {
        "Screen 1", "Screen 2", "Screen 3"
    };

    OledStatus status = oled_init(&screens, &config);
    if (status != OLED_OK) {
        return status;
    }

    for (unsigned i = 0; i < OLED_COUNT; ++i) {
        OledId id = (OledId)i;
        status = oled_text(&screens, id, 0, 0, labels[i]);
        if (status != OLED_OK) {
            return status;
        }

        status = oled_refresh(&screens, id);
        if (status != OLED_OK) {
            return status;
        }
    }

    /* Partial refresh sends at most 32 data bytes per HAL transaction. */
    screens.config.timeout_ms = 2;
    status_display = (OledTestStatus){.ready = true};
    return OLED_OK;
}

void oled_test_set_status(bool button1_on, bool button2_on, const char *color)
{
    if (!status_display.ready ||
        (status_display.button_on[0] == button1_on &&
         status_display.button_on[1] == button2_on && status_display.color == color)) return;
    status_display.button_on[0] = button1_on;
    status_display.button_on[1] = button2_on;
    status_display.color = color;
    char led_line[24];
    snprintf(led_line, sizeof led_line, "LED: %s", color);
    for (unsigned i = 0; i < OLED_COUNT; ++i) {
        (void)oled_rect(&screens, (OledId)i, 0, 16, 128, 48, true, false);
        (void)oled_text(&screens, (OledId)i, 0, 16, button1_on ? "Button 1: ON" : "Button 1: OFF");
        (void)oled_text(&screens, (OledId)i, 0, 32, button2_on ? "Button 2: ON" : "Button 2: OFF");
        (void)oled_text(&screens, (OledId)i, 0, 48, led_line);
        status_display.dirty_rows[i] = 0xfc; /* Rows 2..7; label occupies rows 0..1. */
    }
}

void oled_test_run(void)
{
    if (!status_display.ready) return;
    for (unsigned slot = 0; slot < 18; ++slot) {
        unsigned screen = status_display.cursor / 6;
        unsigned row = 2 + status_display.cursor % 6;
        status_display.cursor = (status_display.cursor + 1) % 18;
        if (!(status_display.dirty_rows[screen] & (1U << row))) continue;
        OledDisplay *display = &screens.displays[screen];
        display->last_hal_status = HAL_OK;
        u8g2_UpdateDisplayArea(&display->graphics, 0, row, 16, 1);
        status_display.dirty_rows[screen] &= ~(1U << row);
        if (display->last_hal_status != HAL_OK) {
            status_display.ready = false;
            printf("OLED status refresh failed (%d). Reset to retry.\r\n", display->last_hal_status);
        }
        return;
    }
}
