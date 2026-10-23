#include "button_test.h"
#include "main.h"
#include <stdbool.h>
#include <stdio.h>

#define BUTTON_DEBOUNCE_MS 20U

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    const char *message;
    GPIO_PinState last_sample;
    GPIO_PinState stable_state;
    uint32_t changed_at_ms;
} ButtonTest;

static ButtonTest buttons[] = {
    {
        .port = BUTTON1_GPIO_Port,
        .pin = BUTTON1_Pin,
        .message = "Button 1 Pressed\r\n",
        .last_sample = GPIO_PIN_SET,
        .stable_state = GPIO_PIN_SET,
    },
    {
        .port = BUTTON2_GPIO_Port,
        .pin = BUTTON2_Pin,
        .message = "Button 2 Pressed\r\n",
        .last_sample = GPIO_PIN_SET,
        .stable_state = GPIO_PIN_SET,
    },
};

static bool button_pressed(ButtonTest *button, uint32_t now_ms)
{
    GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);

    if (sample != button->last_sample) {
        button->last_sample = sample;
        button->changed_at_ms = now_ms;
    }

    /* Unsigned subtraction also handles HAL_GetTick() wrapping around. */
    if (sample != button->stable_state &&
        (uint32_t)(now_ms - button->changed_at_ms) >= BUTTON_DEBOUNCE_MS) {
        button->stable_state = sample;
        return sample == GPIO_PIN_RESET;
    }

    return false;
}

void button_test_run(void)
{
    uint32_t now_ms = HAL_GetTick();

    for (size_t i = 0; i < sizeof(buttons) / sizeof(buttons[0]); ++i) {
        if (button_pressed(&buttons[i], now_ms)) {
            printf("%s", buttons[i].message);
        }
    }
}
