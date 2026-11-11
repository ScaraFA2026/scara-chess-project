#ifndef INC_QDD_JOINT_H_
#define INC_QDD_JOINT_H_
#include <stdbool.h>
#include "moteus.h"
#include "qdd_homing_config.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState active_level;
    uint32_t pull;
    int direction;
    float speed_rev_s, accel_rev_s2, torque_nm;
    float max_travel_rev, backoff_rev;
    uint32_t timeout_ms, debounce_ms;
} QddHomeConfig;

typedef enum {
    QDD_IDLE, QDD_HOME_STOP, QDD_HOME_BACKOFF, QDD_HOME_RELEASE,
    QDD_HOME_SEEK, QDD_HOME_LATCH, QDD_HOME_ZERO, QDD_HOME_VERIFY,
    QDD_HOLD, QDD_FAILED
} QddState;

typedef struct __QDDJoint {
    moteus_motor_t *motor;
    FDCAN_HandleTypeDef *hfdcan;
    QddHomeConfig home;
    uint8_t gear_ratio;
    float target_rev, home_origin_rev, phase_origin_rev, zero_offset_rev;
    bool calibrated, is_busy, feedback_valid, pending;
    QddState state, sent_state;
    uint32_t started_at, sent_at, sample_since, target_epoch, sent_epoch;
    uint8_t settled, stop_attempts;
    bool switch_sample;
    moteus_result_t feedback;
    volatile bool awaiting, received;
    volatile moteus_result_t reply;
} QDDJoint_t;

QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *, uint32_t motor_id,
                          const QddHomeConfig *, uint8_t gear_ratio);
bool qdd_home_config_valid(const QDDJoint_t *joint);
/* Starts homing; call update_all every 20 ms until calibrated or failed. */
bool qdd_calibrate(QDDJoint_t *joint);
void qdd_joint_update_all(void);
void qdd_joint_stop_all(void);
bool qdd_joint_failed(const QDDJoint_t *joint);
bool qdd_read_pos(QDDJoint_t *, float *position);
bool qdd_send_pos_block(QDDJoint_t *, float target_rev);
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *, float target_rev);
bool qdd_check_joint_busy(QDDJoint_t *);
bool qdd_check_calibrated(QDDJoint_t *);
bool qdd_joint_stop(QDDJoint_t *);
void qdd_print_joint_state(QDDJoint_t *);
void qdd_joint_destroy(QDDJoint_t *);
#endif
