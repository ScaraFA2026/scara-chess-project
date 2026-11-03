#ifndef ARM_QDD_H
#define ARM_QDD_H

#include <stdbool.h>

/* All distances in this API are moteus output revolutions. The controller's
 * configured rotor/output ratio must match the mechanical joint. */
bool arm_qdd_init(void);
/* Start a new cycle: STOP/confirm both motors, then capture and hold their poses.
 * Call only while the arm is stationary. No automatic encoder zeroing occurs. */
bool arm_qdd_begin(void);
/* Call every 20 ms throughout the cycle AND while holding after completion. */
void arm_qdd_run(void);
bool arm_qdd_ready(void);
bool arm_qdd_move_relative(float j0_rev, float j1_rev);
bool arm_qdd_settled(void);
bool arm_qdd_failed(void);
/* Best-effort STOP on both motors. Lost CAN cannot confirm physical stopping. */
void arm_qdd_stop(void);

#endif
