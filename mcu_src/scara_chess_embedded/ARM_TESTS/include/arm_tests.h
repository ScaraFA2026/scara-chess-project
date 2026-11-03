#ifndef ARM_TESTS_H
#define ARM_TESTS_H

/* progress_demo defaults to the arm demo. Set this to 0 to use PCB_TESTS.
 * An explicit -DPCB_TEST_MODE=1 (the PCB build script) selects PCB tests too. */
#ifndef ARM_TEST_MODE
#if defined(PCB_TEST_MODE) && PCB_TEST_MODE
#define ARM_TEST_MODE 0
#else
#define ARM_TEST_MODE 1
#endif
#endif

/* Numeric flags, matching the PCB_TESTS selection pattern. */
#ifndef ARM_PICK_PLACE_TEST
#define ARM_PICK_PLACE_TEST 1
#endif

#if (ARM_TEST_MODE != 0 && ARM_TEST_MODE != 1) || \
    (ARM_PICK_PLACE_TEST != 0 && ARM_PICK_PLACE_TEST != 1)
#error "ARM test flags must be 0 or 1."
#endif

/* Tune these four globals in ARM_TESTS/src/arm_tests.c, then rebuild.
 * Heights are absolute depths in mm BELOW the manually positioned startup 0.
 * Revolutions are relative to the QDD output positions captured on Button 1.
 * The controller's existing output gearing applies; these are not degrees. */
extern float down_height;
extern float up_height;
extern float j0_rev;
extern float j1_rev;

/* Prusa Z-axis motor: 1.8 degrees/full step = 200 full steps/revolution.
 * Original Prusa lead screw: 8 mm travel/revolution, so 400 STEP pulses/mm.
 * Retain 16 microsteps; 8000 Hz pulses give 20 mm/s. */
#define ARM_J2_STEPS_PER_REV 200U
#define ARM_J2_MICROSTEPS 16U
#define ARM_J2_LEAD_MM 8.0f
#define ARM_J2_STEP_HZ 8000U
/* Wiring dependent: 0 = DIR LOW moves down, 1 = DIR HIGH moves down.
 * Installed wiring: the initial DIR LOW lowering command moved up,
 * so use DIR HIGH for down and DIR LOW for up. */
#ifndef ARM_J2_DOWN_DIR_HIGH
#define ARM_J2_DOWN_DIR_HIGH 1
#endif
/* Software bounds for this demo; they do not establish mechanical clearance. */
#define ARM_J2_MAX_DEPTH_MM 200.0f
/* CAN controller IDs for J0 and J1, respectively. */
#define ARM_QDD_J0_ID 1U
#define ARM_QDD_J1_ID 2U
#define ARM_QDD_MAX_RELATIVE_REV 1.0f
#define ARM_QDD_SPEED_REV_S 0.05f
#define ARM_QDD_ACCEL_REV_S2 0.10f
#define ARM_QDD_TORQUE_NM 2.0f
#define ARM_MAGNET_PICKUP_MS 500U
#define ARM_MAGNET_RELEASE_MS 5000U

/* Startup initializes interfaces, run advances one nonblocking 20 ms pass,
 * tick services the J2 deadline from SysTick. No homing is performed. */
void arm_tests_init(void);
void arm_tests_run(void);
void arm_tests_tick(void);

#endif
