#ifndef PCB_LED_TEST_H
#define PCB_LED_TEST_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* HAL tick when the most recent color was submitted to the strip. */
    uint32_t changed_at_ms;

    /* Index of the next color in the red, green, blue, white, off sequence. */
    uint8_t next_color;

    /* Allows polling after initialization; cleared if a DMA error occurs. */
    bool enabled;
    /* Name of the latest color submitted successfully to the LED driver. */
    const char *color_name;
} LedTest;

/**
 * @ brief : Initialize the 90-pixel NeoPixel test after TIM2 and DMA setup.
 *           Call once before the main loop; driver startup waits 1 ms.
 * @ param : None.
 * @ return : None.
 */
void led_test_init(void);

/**
 * @ brief : Cycle all LEDs through red, green, blue, white, and off, holding
 *           each for one second at about 10 percent channel brightness.
 *           Poll from the main loop; PWM data is sent asynchronously by DMA.
 * @ param : None.
 * @ return : None. Colors and DMA errors are printed to the serial terminal.
 */
void led_test_run(void);

/**
 * @ brief : Get the last commanded LED color for the combined status display.
 * @ param : None.
 * @ return : Static color name, or ERROR after a DMA failure.
 */
const char *led_test_color(void);

#endif
