#ifndef PCB_BUTTON_TEST_H
#define PCB_BUTTON_TEST_H

#include "stm32g4xx_hal.h"

typedef struct {
    /* GPIO port connected to the button, such as GPIOB. */
    GPIO_TypeDef *port;

    /* GPIO pin mask identifying the button input within that port. */
    uint16_t pin;

    /* Serial message printed once when a debounced press is detected. */
    const char *message;

    /* Most recent raw pin reading. A change restarts the debounce timer. */
    GPIO_PinState last_sample;

    /* Last debounced state: HIGH means released and LOW means pressed. */
    GPIO_PinState stable_state;

    /* HAL tick in milliseconds when the raw reading last changed. */
    uint32_t changed_at_ms;
} ButtonTest;

/**
 * @ brief : Poll both active-low buttons and print once per debounced press.
 *           Call every 20 ms after GPIO and serial initialization. Connect
 *           each button between its input pin and ground; enable pull-ups.
 *           Release is debounced silently before another press is accepted.
 *           A button held at startup counts as a press after debounce.
 * @ param : None.
 * @ return : None.
 */
void button_test_run(void);

/**
 * @ brief : Consume press events already detected by button_test_run().
 * @ param : None.
 * @ return : Bit 0 for Button 1 and bit 1 for Button 2, cleared after this call.
 */
uint8_t button_test_take_presses(void);

#endif
