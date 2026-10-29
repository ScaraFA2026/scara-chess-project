#include "board_config.h"
#include <math.h>
#include <string.h>
/* An external, reviewed header may define void board_config_override(board_config_t *).
 * Build with --hardware-config. No physical numbers are inferred from design targets. */
#ifdef SCARA_HARDWARE_CONFIG_HEADER
#include SCARA_HARDWARE_CONFIG_HEADER
#endif
void board_config_load(board_config_t *c) {
    memset(c, 0, sizeof(*c));
    /* Confirmed CAN addresses; mechanics/current/position remain unset. */
    c->motor_id[0] = 1;
    c->motor_id[1] = 2;
    c->magnet_active = GPIO_PIN_SET;
    c->production_mask = COMPONENT_OLED0 | COMPONENT_OLED1 | COMPONENT_OLED2 |
                         COMPONENT_BUTTON1 | COMPONENT_BUTTON2 | COMPONENT_ROTARY |
                         COMPONENT_LED_STRIP | COMPONENT_HOST;
    c->joint[0] = qdd_config_unset();
    c->joint[1] = qdd_config_unset();
    c->z.steps_per_mm = c->z.min_mm = c->z.max_mm = NAN;
    c->z.home_mm = c->z.home_search_mm = NAN;
    c->z.timer_tick_hz = 1000000U;
    c->z.enable_active_level = GPIO_PIN_RESET;
    c->rotation.steps_per_degree = c->rotation.min_deg = c->rotation.max_deg = NAN;
    c->rotation.home_deg = c->rotation.home_search_deg = NAN;
    c->rotation.timer_tick_hz = 1000000U;
    c->rotation.enable_active_level = GPIO_PIN_RESET;
    c->encoder[0].zero_joint_rev = c->encoder[1].zero_joint_rev = NAN;
    c->encoder[0].min_joint_rev = c->encoder[1].min_joint_rev = NAN;
    c->encoder[0].max_joint_rev = c->encoder[1].max_joint_rev = NAN;
    c->sequence.clearance_mm = NAN;
#ifdef SCARA_HARDWARE_CONFIG_HEADER
    board_config_override(c);
#endif
}
