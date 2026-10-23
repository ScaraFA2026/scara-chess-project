#include "rotary_test.h"
#include "main.h"
#include <limits.h>
#include <stdio.h>

static RotaryTest rotary;

static uint8_t read_ab(void)
{
    return (HAL_GPIO_ReadPin(ROT_A_GPIO_GPIO_Port, ROT_A_GPIO_Pin) == GPIO_PIN_SET ? 2U : 0U) |
           (HAL_GPIO_ReadPin(ROT_B_GPIO_GPIO_Port, ROT_B_GPIO_Pin) == GPIO_PIN_SET ? 1U : 0U);
}

void rotary_test_init(void)
{
    rotary.initialized = false;
    rotary.previous_ab = read_ab();
    rotary.quarter_steps = 0;
    rotary.count = 0;
    rotary.reported_count = 0;
    rotary.button_sample = false;
    rotary.button_stable = false;
    rotary.button_changed_ms = HAL_GetTick();
    rotary.initialized = true;
    printf("Rotary: count 0. Turn the knob and press its switch.\r\n");
}

void rotary_test_tick(void)
{
    /* Index is old AB followed by new AB. A-leading-B is positive. */
    static const int8_t transition[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };
    if (!rotary.initialized) {
        return;
    }

    uint8_t ab = read_ab();
    if ((ab ^ rotary.previous_ab) == 3U) {
        rotary.quarter_steps = 0; /* Both bits changed: missed/noisy transition. */
    } else {
        rotary.quarter_steps += transition[(rotary.previous_ab << 2) | ab];
    }
    rotary.previous_ab = ab;

    /* This 24-detent/24-pulse PEC11R rests with both contacts open. */
    if (ab == 3U) {
        if (rotary.quarter_steps == 4 && rotary.count < INT32_MAX) {
            ++rotary.count;
        } else if (rotary.quarter_steps == -4 && rotary.count > INT32_MIN) {
            --rotary.count;
        }
        rotary.quarter_steps = 0;
    }
}

void rotary_test_run(void)
{
    int32_t count = rotary.count;
    if (count != rotary.reported_count) {
        printf("Rotary: %s, count %ld\r\n",
               count > rotary.reported_count ? "CW" : "CCW", (long)count);
        rotary.reported_count = count;
    }

    uint32_t now = HAL_GetTick();
    bool pressed = HAL_GPIO_ReadPin(ROT_BTN_GPIO_Port, ROT_BTN_Pin) == GPIO_PIN_RESET;
    if (pressed != rotary.button_sample) {
        rotary.button_sample = pressed;
        rotary.button_changed_ms = now;
    }
    if (pressed != rotary.button_stable &&
        (uint32_t)(now - rotary.button_changed_ms) >= 20U) {
        rotary.button_stable = pressed;
        if (pressed) {
            printf("Rotary Button Pressed\r\n");
        }
    }
}
