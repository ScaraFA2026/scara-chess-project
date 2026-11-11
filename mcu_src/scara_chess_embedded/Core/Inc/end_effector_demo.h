#ifndef END_EFFECTOR_DEMO_H
#define END_EFFECTOR_DEMO_H

#include "motion_config.h"

/* Debugger edits take effect on the next button command, never mid-sequence.
 * Heights are mm below startup zero; rotation is relative output degrees. */
extern float ef_demo_pickup_depth_mm;
extern float ef_demo_carry_depth_mm;
extern float ef_demo_rotation_degrees;

void end_effector_demo_init(void);
void end_effector_demo_run(void);
void end_effector_demo_tick(void);

#endif
