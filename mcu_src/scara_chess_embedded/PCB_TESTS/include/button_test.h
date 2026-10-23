#ifndef PCB_BUTTON_TEST_H
#define PCB_BUTTON_TEST_H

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

#endif
