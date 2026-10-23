#ifndef PCB_OLED_TEST_H
#define PCB_OLED_TEST_H

#include "oled.h"

typedef struct {
    /* Logical display-only toggle states; they do not change button behavior. */
    bool button_on[2];
    /* Last rendered LED color; points to the LED test's static name string. */
    const char *color;
    /* Dirty tile-row bits for each screen's status region. */
    uint8_t dirty_rows[OLED_COUNT];
    /* Next screen/row slot to consider, rotating through eighteen slots. */
    uint8_t cursor;
    /* Allows partial refreshes after initialization; cleared on SPI failure. */
    bool ready;
} OledTestStatus;

/**
 * @ brief : Initialize all three OLEDs on SPI3 and display their screen numbers.
 *           Call once after GPIO, SPI3, and serial setup, before the main loop.
 *           Initialization blocks; the labels remain visible without refreshing.
 * @ param : None.
 * @ return : OLED_OK if all labels were sent, otherwise the driver's error code.
 *           Confirm the displayed labels visually; SPI success is not display feedback.
 */
OledStatus oled_test_init(void);

/**
 * @ brief : Render changed button toggles and LED color into all three RAM buffers.
 * @ param button1_on: Display-only toggle state for Button 1.
 * @ param button2_on: Display-only toggle state for Button 2.
 * @ param color: Static LED color name that remains valid between calls.
 * @ return : None. Screen labels are preserved.
 */
void oled_test_set_status(bool button1_on, bool button2_on, const char *color);

/**
 * @ brief : Send at most one 128-by-8-pixel dirty strip per loop iteration.
 * @ param : None.
 * @ return : None. A serial error disables further refreshes until reset.
 */
void oled_test_run(void);

#endif
