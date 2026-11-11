#ifndef QDD_HOMING_CONFIG_H
#define QDD_HOMING_CONFIG_H

/* Board choices: change these before running on your assembled arm.
 * Directions: +1/-1 in reported motor output revolutions; 0 disables homing
 * until the direction has been explicitly configured. */
#ifndef QDD_J0_LIMIT_PORT
#define QDD_J0_LIMIT_PORT GPIOA
#endif
#ifndef QDD_J0_LIMIT_PIN
#define QDD_J0_LIMIT_PIN GPIO_PIN_4
#endif
#ifndef QDD_J1_LIMIT_PORT
#define QDD_J1_LIMIT_PORT GPIOC
#endif
#ifndef QDD_J1_LIMIT_PIN
#define QDD_J1_LIMIT_PIN GPIO_PIN_3
#endif
#ifndef QDD_J0_LIMIT_ACTIVE
#define QDD_J0_LIMIT_ACTIVE GPIO_PIN_RESET
#endif
#ifndef QDD_J1_LIMIT_ACTIVE
#define QDD_J1_LIMIT_ACTIVE GPIO_PIN_RESET
#endif
#ifndef QDD_J0_LIMIT_PULL
#define QDD_J0_LIMIT_PULL GPIO_PULLUP
#endif
#ifndef QDD_J1_LIMIT_PULL
#define QDD_J1_LIMIT_PULL GPIO_PULLUP
#endif
#ifndef QDD_J0_HOME_DIRECTION
#define QDD_J0_HOME_DIRECTION 0
#endif
#ifndef QDD_J1_HOME_DIRECTION
#define QDD_J1_HOME_DIRECTION 0
#endif
/* 0: J0 then J1; 1: J1 then J0; 2: both simultaneously. */
#ifndef QDD_HOME_ORDER
#define QDD_HOME_ORDER 0
#endif
/* Startup policy and halt buttons are configured in motion_config.h.
 * AS5048A remains available in Drivers for future integration; it is not
 * initialized or consulted by this application's QDD control path. */

/* Homing distances/speeds are joint OUTPUT revolutions, after gear_ratio.
 * These are configuration bounds, not measured mechanical clearances. */
#ifndef QDD_HOME_SPEED_REV_S
#define QDD_HOME_SPEED_REV_S 0.02f
#endif
#ifndef QDD_HOME_ACCEL_REV_S2
#define QDD_HOME_ACCEL_REV_S2 0.05f
#endif
#ifndef QDD_HOME_TORQUE_NM
#define QDD_HOME_TORQUE_NM 1.0f
#endif
#ifndef QDD_HOME_MAX_TRAVEL_REV
#define QDD_HOME_MAX_TRAVEL_REV 0.5f
#endif
#ifndef QDD_HOME_BACKOFF_REV
#define QDD_HOME_BACKOFF_REV 0.03f
#endif
#ifndef QDD_HOME_TIMEOUT_MS
#define QDD_HOME_TIMEOUT_MS 40000U
#endif
#ifndef QDD_HOME_DEBOUNCE_MS
#define QDD_HOME_DEBOUNCE_MS 40U
#endif
#ifndef QDD_HOME_STOP_VEL_REV_S
#define QDD_HOME_STOP_VEL_REV_S 0.002f
#endif
#ifndef QDD_HOME_ZERO_TOL_REV
#define QDD_HOME_ZERO_TOL_REV 0.002f
#endif
#ifndef QDD_REPLY_TIMEOUT_MS
#define QDD_REPLY_TIMEOUT_MS 100U
#endif
#ifndef QDD_REFRESH_MS
#define QDD_REFRESH_MS 20U
#endif
#ifndef QDD_WATCHDOG_S
#define QDD_WATCHDOG_S 0.2f
#endif
#ifndef QDD_MOVE_SPEED_REV_S
#define QDD_MOVE_SPEED_REV_S 0.05f
#endif
#ifndef QDD_MOVE_ACCEL_REV_S2
#define QDD_MOVE_ACCEL_REV_S2 0.10f
#endif
#ifndef QDD_MOVE_TORQUE_NM
#define QDD_MOVE_TORQUE_NM 2.0f
#endif
#ifndef QDD_MOVE_TIMEOUT_MS
#define QDD_MOVE_TIMEOUT_MS 60000U
#endif
#ifndef QDD_MOVE_MAX_ABS_REV
#define QDD_MOVE_MAX_ABS_REV 1.0f
#endif
#ifndef QDD_POS_TOL_REV
#define QDD_POS_TOL_REV 0.01f
#endif
#ifndef QDD_VEL_TOL_REV_S
#define QDD_VEL_TOL_REV_S 0.01f
#endif
#ifndef QDD_SETTLED_REPLIES
#define QDD_SETTLED_REPLIES 5U
#endif
#endif
