#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H
#include "qdd_joint.h"
#include "end_effector.h"
#include "rotation_axis.h"
#include "as5048a.h"
#include "scara_fsm.h"
#define COMPONENT_QDD0 (1UL << 0)
#define COMPONENT_QDD1 (1UL << 1)
#define COMPONENT_OLED0 (1UL << 2)
#define COMPONENT_OLED1 (1UL << 3)
#define COMPONENT_OLED2 (1UL << 4)
#define COMPONENT_Z (1UL << 5)
#define COMPONENT_MAGNET (1UL << 6)
#define COMPONENT_ENCODER0 (1UL << 7)
#define COMPONENT_ENCODER1 (1UL << 8)
#define COMPONENT_HALL0 (1UL << 9) /* Reserved legacy telemetry; no Rev C.1 PCB input. */
#define COMPONENT_HALL1 (1UL << 10) /* Reserved legacy telemetry; no Rev C.1 PCB input. */
#define COMPONENT_HALL2 (1UL << 11)
#define COMPONENT_BUTTON1 (1UL << 12)
#define COMPONENT_BUTTON2 (1UL << 13)
#define COMPONENT_ROCKER (1UL << 14)
#define COMPONENT_ROTARY (1UL << 15)
#define COMPONENT_LED (1UL << 16) /* PA5 status LED on both board profiles; separate from the strip. */
#define COMPONENT_HOST (1UL << 17)
#define COMPONENT_ROTATION (1UL << 18)
#define COMPONENT_HALL_EF (1UL << 19)
#define COMPONENT_LED_STRIP (1UL << 20)
#define COMPONENT_ALL 0x1fffffUL
#define COMPONENT_ARM                                                                              \
    (COMPONENT_QDD0 | COMPONENT_QDD1 | COMPONENT_Z | COMPONENT_MAGNET | COMPONENT_ENCODER0 |       \
     COMPONENT_ENCODER1 | COMPONENT_HALL2)
typedef struct {
    /* Confirm electrical routing, Nucleo bridges, guarded workspace and stop/hold
     * behavior before enabling motion. These are not established by a pin label. */
    bool wiring_confirmed, stop_plan_confirmed, magnet_confirmed;
    GPIO_PinState magnet_active;
    bool rocker_confirmed;
    GPIO_PinState rocker_run_level;
    uint8_t motor_id[2]; /* zero = unset, never transmitted */
    uint32_t production_mask;
    qdd_config_t joint[2];
    ef_config_t z;
    rotation_config_t rotation;
    as5048a_calibration_t encoder[2];
    sequence_config_t sequence;
} board_config_t;
void board_config_load(board_config_t *);
#endif
