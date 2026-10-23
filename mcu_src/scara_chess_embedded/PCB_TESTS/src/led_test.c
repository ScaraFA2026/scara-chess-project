#include "led_test.h"
#include "ARGB.h"

#include <stdio.h>

#define LED_TEST_INTERVAL_MS 1000U
#define LED_TEST_BRIGHTNESS 25U

static LedTest leds;

static const uint8_t colors[][3] = {
    {LED_TEST_BRIGHTNESS, 0, 0},
    {0, LED_TEST_BRIGHTNESS, 0},
    {0, 0, LED_TEST_BRIGHTNESS},
    {LED_TEST_BRIGHTNESS, LED_TEST_BRIGHTNESS, LED_TEST_BRIGHTNESS},
    {0, 0, 0}
};

static const char *const color_names[] = {"RED", "GREEN", "BLUE", "WHITE", "OFF"};

void led_test_init(void)
{
    ARGB_Init();
    ARGB_SetBrightness(255); /* The test colors already include reduced brightness. */
    leds.changed_at_ms = HAL_GetTick() - LED_TEST_INTERVAL_MS;
    leds.next_color = 0;
    leds.enabled = true;
    leds.color_name = "OFF";
}

void led_test_run(void)
{
    if (!leds.enabled) {
        return;
    }

    ARGB_STATE status = ARGB_Ready();
    uint32_t now = HAL_GetTick();
    if (status == ARGB_READY &&
        (uint32_t)(now - leds.changed_at_ms) >= LED_TEST_INTERVAL_MS) {
        const uint8_t *color = colors[leds.next_color];
        ARGB_FillRGB(color[0], color[1], color[2]);
        status = ARGB_Show();
        if (status == ARGB_OK) {
            leds.color_name = color_names[leds.next_color];
            printf("LED: %s\r\n", color_names[leds.next_color]);
            leds.changed_at_ms = now;
            leds.next_color = (leds.next_color + 1U) % (sizeof(colors) / sizeof(colors[0]));
        }
    }

    if (status == ARGB_ERROR) {
        printf("LED test failed (DMA error). Reset to retry.\r\n");
        leds.enabled = false;
    }
}

const char *led_test_color(void)
{
    return leds.enabled ? leds.color_name : "ERROR";
}
