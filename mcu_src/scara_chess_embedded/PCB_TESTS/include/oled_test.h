#ifndef PCB_OLED_TEST_H
#define PCB_OLED_TEST_H

#include "oled.h"

/**
 * @ brief : Initialize all three OLEDs on SPI3 and display their screen numbers.
 *           Call once after GPIO, SPI3, and serial setup, before the main loop.
 *           Initialization blocks; the labels remain visible without refreshing.
 * @ param : None.
 * @ return : OLED_OK if all labels were sent, otherwise the driver's error code.
 *           Confirm the displayed labels visually; SPI success is not display feedback.
 */
OledStatus oled_test_init(void);

#endif
