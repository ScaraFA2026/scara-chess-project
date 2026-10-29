#ifndef INC_SCARA_H_
#define INC_SCARA_H_
#include "board_config.h"
#define SCARA_ENCODER_POLL_MS 5U
/* Moteus source 0/prefix 0 replies from node 6 use host command CAN ID 0x600. */
#define BOARD_RESERVED_MOTEUS_ID 6U
typedef struct {
    board_config_t config;
    QDDJoint_t *joint[2];
    EndEffector_t *ef;
    RotationAxis_t *rotation;
    as5048a_t encoder[2];
    uint32_t selected, last_z_probe_ms, last_encoder_attempt_ms[2];
    uint32_t last_rotation_probe_ms;
    bool encoder_attempted[2];
    unsigned spi_slot;
    motion_result_t probe_result;
    motion_result_t rotation_probe_result;
    motion_result_t fault;
    scara_sequence_t sequence;
} Scara_t;
void scara_init(Scara_t *, const board_config_t *);
void scara_tick(Scara_t *, uint32_t now);
void scara_stop(Scara_t *, motion_result_t reason);
motion_result_t scara_recover(Scara_t *, uint32_t now);
motion_result_t scara_reference(Scara_t *, unsigned axis, uint32_t now);
motion_result_t scara_move_xy(Scara_t *, float j0, float j1, uint32_t now);
motion_result_t scara_move_rotation(Scara_t *, float absolute_deg, uint32_t now);
motion_result_t scara_status(Scara_t *, uint32_t now);
bool scara_clearance(Scara_t *, float height);
#endif
