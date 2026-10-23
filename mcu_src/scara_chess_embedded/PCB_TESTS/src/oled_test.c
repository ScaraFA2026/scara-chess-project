#include "oled_test.h"
#include "main.h"

extern SPI_HandleTypeDef hspi3;

/* The driver retains pointers into this bank, so it must stay in static storage. */
static OledBank screens;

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

    return OLED_OK;
}
