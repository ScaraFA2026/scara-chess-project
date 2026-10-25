#ifndef QDD_TEST_H
#define QDD_TEST_H

#include "moteus.h"

#define QDD_TEST_SPEED_RPS 0.05f
#define QDD_TEST_ACCEL_RPS2 0.10f
#define QDD_TEST_TORQUE_NM 2.0f

typedef enum {
    QDD_STOP_ALL, QDD_MOVE, QDD_STOP_FINISHED, QDD_DONE, QDD_FAILED
} QddTestStage;

typedef struct {
    /* Existing driver instances for CAN IDs 1 and 2. */
    moteus_motor_t *motors[2];
    /* Current sequence stage; failure requires a reset to retry. */
    QddTestStage stage;
    /* Index of the motor being stopped or moved. Only one moves at a time. */
    uint8_t motor_index;
    /* Index into the absolute output-revolution targets: -1, +1, then 0. */
    uint8_t target_index;
    /* Consecutive feedback samples within the position and velocity tolerances. */
    uint8_t settled_samples;
    /* Non-STOPPED replies during the current stop confirmation; three cause failure. */
    uint8_t stop_attempts;
    /* True while a command is awaiting its response. */
    bool pending;
    /* Selects a bounded blocking response wait instead of returning to the caller. */
    bool blocking;
    /* Start time of the outstanding CAN transaction. */
    uint32_t sent_at;
    /* Start time for the current target's movement timeout. */
    uint32_t target_started_at;
    /* Time of the last periodic feedback message. */
    uint32_t logged_at;
} QddTest;

/**
 * @ brief : Initialize CAN IDs 1 and 2 for a slow -1, +1, 0 revolution bench test.
 * @ param blocking: True waits up to 100 ms for each CAN reply; false polls.
 * @ return : None. Initialization failures are printed and disable this test.
 */
void qdd_test_init(bool blocking);

/**
 * @ brief : Advance stopping, movement and feedback checks by one iteration.
 * @ param : None.
 * @ return : None. Prints target completion, feedback, PASS or failure.
 */
void qdd_test_run(void);

#endif

