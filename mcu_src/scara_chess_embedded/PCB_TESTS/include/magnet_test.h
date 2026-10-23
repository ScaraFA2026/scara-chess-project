#ifndef MAGNET_TEST_H
#define MAGNET_TEST_H
#include <stdint.h>
#include <stdbool.h>

#define MAGNET_TEST_PULSE_MS 100U

typedef enum { MAGNET_IDLE, MAGNET_WAITING, MAGNET_ON, MAGNET_DONE } MagnetTestPhase;
typedef struct {
    /* Sequence phase shared with SysTick, which turns the output off on time. */
    volatile MagnetTestPhase phase;
    /* HAL timestamp of initialization or the beginning of the one-shot pulse. */
    uint32_t changed_at;
    /* Prevents printing the completion message more than once. */
    bool reported;
} MagnetTest;

/**
 * @ brief : Hold PB12 LOW and schedule one pulse after a one-second startup wait.
 * @ param : None.
 * @ return : None. This test must be explicitly selected after checking the load.
 */
void magnet_test_init(void);
/**
 * @ brief : Start the 100 ms active-high MOSFET pulse and print its completion.
 * @ param : None.
 * @ return : None. A reset is required to repeat the pulse.
 */
void magnet_test_run(void);
/**
 * @ brief : Turn PB12 LOW at the pulse deadline from the 1 ms SysTick interrupt.
 * @ param : None.
 * @ return : None. No serial or SPI operations occur in this interrupt hook.
 */
void magnet_test_tick(void);
#endif

