#ifndef MAGNET_TEST_H
#define MAGNET_TEST_H
#include <stdint.h>
#include <stdbool.h>

#define MAGNET_TEST_PULSE_MS 100U
/* Set to 0 to restore the timed pulse. Hold mode requires removing load power. */
#ifndef MAGNET_TEST_HOLD_ON
#define MAGNET_TEST_HOLD_ON 1
#endif

typedef enum { MAGNET_IDLE, MAGNET_WAITING, MAGNET_ON, MAGNET_DONE } MagnetTestPhase;
typedef struct {
    /* Sequence phase shared with SysTick, which enforces the timed-mode deadline. */
    volatile MagnetTestPhase phase;
    /* HAL timestamp of initialization or the moment the output is enabled. */
    uint32_t changed_at;
    /* Prevents printing the completion message more than once. */
    bool reported;
} MagnetTest;

/**
 * @ brief : Hold PB12 LOW and schedule activation after a one-second startup wait.
 * @ param : None.
 * @ return : None. This test must be explicitly selected after checking the load.
 */
void magnet_test_init(void);
/**
 * @ brief : Turn the MOSFET on, holding it on or reporting timed-pulse completion.
 * @ param : None.
 * @ return : None. Reset re-arms either mode; remove load power to end hold mode.
 */
void magnet_test_run(void);
/**
 * @ brief : In timed mode, turn PB12 LOW at the deadline; hold mode leaves it HIGH.
 * @ param : None.
 * @ return : None. No serial or SPI operations occur in this interrupt hook.
 */
void magnet_test_tick(void);
#endif

