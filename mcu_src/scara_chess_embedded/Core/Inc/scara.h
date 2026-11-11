#ifndef INC_SCARA_H_
#define INC_SCARA_H_

#include <stdbool.h>
#include "qdd_joint.h"
#include "end_effector.h"

/* One assembly, owned for the lifetime of the firmware. All positions are
 * joint-output revolutions from switch zero; lift values are mm down from the
 * manually established startup zero; rotation is a relative degree command. */
typedef struct {
    QDDJoint_t *j0, *j1;
    EndEffector_t *ef;
    bool halted, homing;
    unsigned home_phase;
    uint32_t last_stop_at;
    unsigned stop_retries;
} Scara_t;

Scara_t *scara_init(void);
/* Call every foreground pass, including BAD_STATE: both QDDs keep receiving
 * service during all end-effector phases, and STOP retries survive a halt. */
void scara_run(Scara_t *scara);
bool scara_home_start(Scara_t *scara);
bool scara_homed(const Scara_t *scara);
bool scara_failed(const Scara_t *scara);
bool scara_joints_settled(const Scara_t *scara);
bool scara_targets_valid(float j0_rev, float j1_rev);
bool scara_move_joints(Scara_t *scara, float j0_rev, float j1_rev);
bool scara_move_height(Scara_t *scara, float depth_mm);
bool scara_pickup(Scara_t *scara, float pick_depth_mm,
                  float carry_depth_mm, float rotation_degrees);
bool scara_place(Scara_t *scara, float place_depth_mm, float return_depth_mm);
bool scara_ef_busy(Scara_t *scara);
float scara_height(const Scara_t *scara);
/* Latches until reset. Preserves the magnet's current state. */
void scara_halt(Scara_t *scara);

#endif
