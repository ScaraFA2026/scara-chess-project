#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H
/* Default firmware is the FSM. Explicit test flags retain separate runners. */
#ifndef ARM_TEST_MODE
#define ARM_TEST_MODE 0
#endif
#ifndef PCB_TEST_MODE
#define PCB_TEST_MODE 0
#endif
#ifndef END_EFFECTOR_TEST_MODE
#define END_EFFECTOR_TEST_MODE 0
#endif
#ifndef FSM_MODE
#define FSM_MODE (!(ARM_TEST_MODE || PCB_TEST_MODE || END_EFFECTOR_TEST_MODE))
#endif
#if ((ARM_TEST_MODE != 0) && (ARM_TEST_MODE != 1)) || \
    ((PCB_TEST_MODE != 0) && (PCB_TEST_MODE != 1)) || \
    ((END_EFFECTOR_TEST_MODE != 0) && (END_EFFECTOR_TEST_MODE != 1)) || \
    ((FSM_MODE != 0) && (FSM_MODE != 1)) || \
    (ARM_TEST_MODE + PCB_TEST_MODE + END_EFFECTOR_TEST_MODE + FSM_MODE != 1)
#error "Select exactly one firmware mode"
#endif
/* Switch wiring, polarity, home directions, speed, torque, travel/time limits
 * and homing order: qdd_homing_config.h. Both directions must be set to +/-1.
 * Lift/rotation mechanics and driver settings: end_effector_config.h.
 * Override with --define NAME=VALUE or edit the headers and rebuild. */
#ifndef QDD_J0_ID
#define QDD_J0_ID 1U
#endif
#ifndef QDD_J1_ID
#define QDD_J1_ID 2U
#endif
#ifndef J0_GEAR_RATIO
#define J0_GEAR_RATIO 1U
#endif
#ifndef J1_GEAR_RATIO
#define J1_GEAR_RATIO 1U
#endif
#ifndef FSM_AUTO_HOME
#define FSM_AUTO_HOME 1
#endif
#ifndef FSM_ENABLE_OLED
#define FSM_ENABLE_OLED 0
#endif
#ifndef FSM_ENABLE_BUTTONS
#define FSM_ENABLE_BUTTONS 1
#endif
#ifndef FSM_START_BUTTON_PORT
#define FSM_START_BUTTON_PORT BUTTON1_GPIO_Port
#endif
#ifndef FSM_START_BUTTON_PIN
#define FSM_START_BUTTON_PIN BUTTON1_Pin
#endif
#ifndef FSM_HALT_BUTTON_PORT
#define FSM_HALT_BUTTON_PORT BUTTON2_GPIO_Port
#endif
#ifndef FSM_HALT_BUTTON_PIN
#define FSM_HALT_BUTTON_PIN BUTTON2_Pin
#endif
#ifndef FSM_BUTTON_ACTIVE_HIGH
#define FSM_BUTTON_ACTIVE_HIGH 0
#endif
#ifndef FSM_BUTTON_DEBOUNCE_MS
#define FSM_BUTTON_DEBOUNCE_MS 20U
#endif
/* All planar travel occurs at or above carry depth. Positive Z is down.
 * These are commanded bounds, not measured mechanical clearance. */
#ifndef FSM_CARRY_DEPTH_MM
#define FSM_CARRY_DEPTH_MM 0.0f
#endif
#ifndef FSM_RETURN_DEPTH_MM
#define FSM_RETURN_DEPTH_MM 0.0f
#endif
#ifndef FSM_HOME_J0_REV
#define FSM_HOME_J0_REV 0.0f
#endif
#ifndef FSM_HOME_J1_REV
#define FSM_HOME_J1_REV 0.0f
#endif
/* Button 1 command defaults. Review these after configuring switch directions.
 * Commands incompatible with the allowed side of a switch are rejected. */
#ifndef FSM_DEMO_PICK_J0_REV
#define FSM_DEMO_PICK_J0_REV 0.0f
#endif
#ifndef FSM_DEMO_PICK_J1_REV
#define FSM_DEMO_PICK_J1_REV 0.0f
#endif
#ifndef FSM_DEMO_PICK_DEPTH_MM
#define FSM_DEMO_PICK_DEPTH_MM 70.0f
#endif
#ifndef FSM_DEMO_PLACE_J0_REV
#define FSM_DEMO_PLACE_J0_REV (-0.15f)
#endif
#ifndef FSM_DEMO_PLACE_J1_REV
#define FSM_DEMO_PLACE_J1_REV (-0.15f)
#endif
#ifndef FSM_DEMO_PLACE_DEPTH_MM
#define FSM_DEMO_PLACE_DEPTH_MM 70.0f
#endif
#ifndef FSM_DEFAULT_ROTATION_DEG
#define FSM_DEFAULT_ROTATION_DEG 0.0f
#endif
/* Standard CAN IDs. ID5 accepts 24 bytes (six little-endian float32 values),
 * or 32 bytes (seventh float is rotation; bytes28:31 must be zero).
 * 28 is not a CAN-FD wire length. Control IDs3/8 need a 1-byte zero DATA frame. */
#ifndef FSM_CAN_HOME_ID
#define FSM_CAN_HOME_ID 3U
#endif
#ifndef FSM_CAN_HOMED_ID
#define FSM_CAN_HOMED_ID 4U
#endif
#ifndef FSM_CAN_MOVE_ID
#define FSM_CAN_MOVE_ID 5U
#endif
#ifndef FSM_CAN_DONE_ID
#define FSM_CAN_DONE_ID 6U
#endif
#ifndef FSM_CAN_FAULT_ID
#define FSM_CAN_FAULT_ID 7U
#endif
#ifndef FSM_CAN_HALT_ID
#define FSM_CAN_HALT_ID 8U
#endif
#ifndef FSM_CAN_RX_BUDGET
#define FSM_CAN_RX_BUDGET 8U
#endif
#ifndef FSM_STATUS_REPEAT_MS
#define FSM_STATUS_REPEAT_MS 250U
#endif
#ifndef FSM_PHASE_TIMEOUT_MS
#define FSM_PHASE_TIMEOUT_MS 120000U
#endif
#ifndef FSM_HOMING_TIMEOUT_MS
#define FSM_HOMING_TIMEOUT_MS 180000U
#endif
#endif
