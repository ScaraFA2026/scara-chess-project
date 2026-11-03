#ifndef ARM_J2_H
#define ARM_J2_H

#include <stdbool.h>

/* Height is a positive depth in mm below the manually established startup zero.
 * This is counted STEP position, not measured position or automatic homing. */
bool arm_j2_init(void);
bool arm_j2_move_to(float height_mm);
void arm_j2_run(void);
void arm_j2_tick(void);
bool arm_j2_busy(void);
bool arm_j2_failed(void);
float arm_j2_height(void);

/* Stop STEP generation without releasing a healthy vertical driver. A faulted
 * driver is disabled; reset and manually establish zero again before retrying. */
void arm_j2_halt(void);

#endif
