#ifndef SCARA_FSM_H
#define SCARA_FSM_H
#include "control_types.h"
typedef enum {
    SEQ_IDLE,
    SEQ_INITIAL_LIFT,
    SEQ_APPROACH,
    SEQ_PICK_DESCENT,
    SEQ_PICK_DWELL,
    SEQ_CLEARANCE_LIFT,
    SEQ_TRANSPORT,
    SEQ_PLACE_DESCENT,
    SEQ_RELEASE_DWELL,
    SEQ_RETREAT,
    SEQ_COMPLETE,
    SEQ_FAULT,
    SEQ_PICK_ROTATION = 12,
    SEQ_PLACE_ROTATION = 13
} sequence_stage_t;
typedef struct {
    bool confirmed;
    float clearance_mm; /* Absolute magnet-face Z, positive upward. */
    uint32_t pickup_dwell_ms, release_dwell_ms, timeout_ms;
} sequence_config_t;
typedef struct {
    motion_result_t (*preflight)(void *, const float targets[6], float clearance);
    motion_result_t (*move_z)(void *, float);
    motion_result_t (*move_xy)(void *, float, float);
    motion_result_t (*status)(void *);
    bool (*clearance)(void *, float);
    motion_result_t (*magnet)(void *, bool);
    void (*stop)(void *, motion_result_t);
    motion_result_t (*rotation_preflight)(void *, float pickup_deg, float place_deg);
    motion_result_t (*move_rotation)(void *, float absolute_deg);
} sequence_ops_t;
typedef struct {
    sequence_config_t config;
    sequence_ops_t ops;
    void *user;
    float target[6];
    bool oriented;
    float pickup_deg, place_deg;
    sequence_stage_t stage;
    motion_result_t result;
    uint32_t started_ms, stage_ms;
} scara_sequence_t;
void sequence_init(scara_sequence_t *, const sequence_config_t *, const sequence_ops_t *, void *);
motion_result_t sequence_start(scara_sequence_t *, const float target[6], uint32_t now);
motion_result_t sequence_start_oriented(scara_sequence_t *, const float target[6],
                                        float pickup_deg, float place_deg, uint32_t now);
motion_result_t sequence_tick(scara_sequence_t *, uint32_t now);
void sequence_abort(scara_sequence_t *, motion_result_t);
bool sequence_active(const scara_sequence_t *);
#endif
