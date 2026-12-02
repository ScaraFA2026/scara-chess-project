#pragma once

/* RBT6 reverse board sweep, physical home captured at active-low hall switches. */
#define ARM_J0_ID 2U
#define ARM_J1_ID 1U
#define ARM_SPEED_REV_S 0.10f
#define ARM_ACCEL_REV_S2 0.10f
#define ARM_TORQUE_NM 3.0f
#define ARM_FEEDFORWARD_NM 1.0f
#define ARM_CAN_PERIOD_MS 10U
#define ARM_CAN_REPLY_MS 100U
#define ARM_J0_HOME_MS 10000U
#define ARM_J1_HOME_MS 20000U
#define ARM_Z_HOME_MS 10000U
#define ARM_Z_CONTACT_MS 20U
#define ARM_HOME_STOP_MS 200U
#define ARM_MOVE_SETTLE_MS 1000U
#define ARM_MAGNET_DWELL_MS 500U
#define ARM_Z_PULSES_PER_MM 400U
#define ARM_Z_STEP_HZ 8000U
/* Trial calibration: 1.8 degrees per full step, 1/16 microstepping, 1:1 wrist. */
#define ARM_TOOL_PULSES_PER_REV (200U * 16U)
#define ARM_TOOL_STEP_HZ 2000U
