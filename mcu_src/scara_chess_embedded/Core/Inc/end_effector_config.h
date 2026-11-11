#ifndef END_EFFECTOR_CONFIG_H
#define END_EFFECTOR_CONFIG_H

/* NEMA 17 lift: progress_demo's Prusa motor and 8 mm lead screw.
 * Positive height means depth BELOW the manually established startup zero. */
#ifndef EF_LIFT_STEPS_PER_REV
#define EF_LIFT_STEPS_PER_REV 200U
#endif
#ifndef EF_MICROSTEPS
#define EF_MICROSTEPS 16U
#endif
#ifndef EF_LIFT_LEAD_MM
#define EF_LIFT_LEAD_MM 8.0f
#endif
#ifndef EF_LIFT_STEP_HZ
#define EF_LIFT_STEP_HZ 8000U
#endif
#ifndef EF_LIFT_MAX_DEPTH_MM
#define EF_LIFT_MAX_DEPTH_MM 200.0f
#endif
#ifndef EF_LIFT_DOWN_DIR_HIGH
#define EF_LIFT_DOWN_DIR_HIGH 1
#endif

/* NEMA 14: owner-confirmed 400 full steps/revolution. Commands are relative
 * output degrees, with no homing or absolute orientation requirement.
 * Direct drive is assumed; set motor revolutions / magnet revolution if geared.
 * Positive DIR polarity and loaded rotation speed need bench verification. */
#ifndef EF_ROTATION_STEPS_PER_REV
#define EF_ROTATION_STEPS_PER_REV 400U
#endif
#ifndef EF_ROTATION_GEAR_RATIO
#define EF_ROTATION_GEAR_RATIO 1.0f
#endif
#ifndef EF_ROTATION_STEP_HZ
#define EF_ROTATION_STEP_HZ 500U
#endif
#ifndef EF_ROTATION_POSITIVE_DIR_HIGH
#define EF_ROTATION_POSITIVE_DIR_HIGH 1
#endif
#ifndef EF_ROTATION_MAX_MOVE_DEG
#define EF_ROTATION_MAX_MOVE_DEG 360.0f
#endif
#ifndef EF_PICKUP_DWELL_MS
#define EF_PICKUP_DWELL_MS 500U
#endif
#ifndef EF_RELEASE_DWELL_MS
#define EF_RELEASE_DWELL_MS 5000U
#endif

/* Separate current settings permit tuning for each installed motor. These
 * defaults come from the demo/PCB TMC2240 configuration, not motor name size. */
#ifndef EF_LIFT_GLOBAL_SCALER
#define EF_LIFT_GLOBAL_SCALER 148U
#endif
#ifndef EF_ROTATION_GLOBAL_SCALER
#define EF_ROTATION_GLOBAL_SCALER 148U
#endif


/* TMC2240 microstep selection and software distance conversion must agree. */
#if EF_MICROSTEPS < 1 || EF_MICROSTEPS > 256 || (EF_MICROSTEPS & (EF_MICROSTEPS - 1))
#error "EF_MICROSTEPS must be a power of two from 1 through 256."
#endif
#if EF_PICKUP_DWELL_MS >= 0x80000000U || EF_RELEASE_DWELL_MS >= 0x80000000U
#error "End-effector dwell must be less than half the tick range."
#endif

#endif
