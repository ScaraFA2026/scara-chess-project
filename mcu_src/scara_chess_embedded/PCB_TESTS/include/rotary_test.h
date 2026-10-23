#ifndef PCB_ROTARY_TEST_H
#define PCB_ROTARY_TEST_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* Last sampled A/B pair, encoded as A in bit 1 and B in bit 0. */
    uint8_t previous_ab;
    /* Net quarter-steps since the last detent; bounce reversals cancel. */
    int8_t quarter_steps;
    /* Complete detents accumulated by the 1 ms interrupt sampler. */
    volatile int32_t count;
    /* Last count printed by the main loop. */
    int32_t reported_count;
    /* Most recent raw push-switch level, true when pressed. */
    bool button_sample;
    /* Debounced push-switch level used to detect new presses. */
    bool button_stable;
    /* Tick when the raw push-switch last changed. */
    uint32_t button_changed_ms;
    /* Prevents the interrupt sampler from running before initialization. */
    volatile bool initialized;
} RotaryTest;

/**
 * @ brief : Initialize the direct-wired PEC11R inputs and count at zero.
 *           Connect the common contact and one switch terminal to ground.
 * @ param : None.
 * @ return : None.
 */
void rotary_test_init(void);

/**
 * @ brief : Sample A/B every 1 ms; accept complete quadrature cycles only.
 *           Called from SysTick, with no printing or waiting.
 * @ param : None.
 * @ return : None.
 */
void rotary_test_tick(void);

/**
 * @ brief : Print count/direction changes and debounced push-switch presses.
 *           Call from the 20 ms main loop. Direction assumes A leads B for CW.
 * @ param : None.
 * @ return : None.
 */
void rotary_test_run(void);

#endif
