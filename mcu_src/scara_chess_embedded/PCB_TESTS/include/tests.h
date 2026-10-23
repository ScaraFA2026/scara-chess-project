#ifndef PCB_TESTS_H
#define PCB_TESTS_H

/* Set to 1 to enable a test, or 0 to disable it. */
#ifndef BUTTON_COMPONENT_TEST
#define BUTTON_COMPONENT_TEST 1
#endif

/* Runs all implemented component tests together; currently buttons only. */
#ifndef COMPREHENSIVE_TEST
#define COMPREHENSIVE_TEST 0
#endif

/**
 * @ brief : Run one polling iteration of the enabled PCB component tests.
 *           Call every 20 ms from the main loop after GPIO and serial setup.
 *           This function adds no delays; the caller controls loop timing.
 * @ param : None.
 * @ return : None.
 */
void pcb_tests_run(void);

#endif
