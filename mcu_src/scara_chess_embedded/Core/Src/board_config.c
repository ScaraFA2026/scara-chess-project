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
    c->joint[0] = qdd_config_unset();
    c->joint[1] = qdd_config_unset();
    c->z.steps_per_mm = c->z.min_mm = c->z.max_mm = NAN;
    c->z.home_mm = c->z.home_search_mm = NAN;
    c->encoder[0].zero_joint_rev = c->encoder[1].zero_joint_rev = NAN;
    c->encoder[0].min_joint_rev = c->encoder[1].min_joint_rev = NAN;
    c->encoder[0].max_joint_rev = c->encoder[1].max_joint_rev = NAN;
    c->sequence.clearance_mm = NAN;
#ifdef SCARA_HARDWARE_CONFIG_HEADER
    board_config_override(c);
#endif
}
