#ifndef INC_QDD_JOINT_H_
#define INC_QDD_JOINT_H_
#include <math.h>
#include "moteus.h"
#include "control_types.h"

/* Application angles are radians at joint output. moteus positions are output
 * revolutions; do not apply the QDD internal gearbox ratio a second time. */
typedef enum { QDD_STOP_UNSET, QDD_STOP_COAST, QDD_STOP_BRAKE,
               QDD_STOP_HOLD } qdd_stop_policy_t;
/* Application status policy: the torque cap sent by send_target may be active
 * in POSITION. Other limiting indications remain rejected pending review. */
static inline bool qdd_controller_faulted(uint8_t mode, uint8_t status)
{
    const uint8_t commanded_torque_limit = 102;
    return mode == MOTEUS_MODE_FAULT || mode == MOTEUS_MODE_TIMEOUT ||
        (status != 0 && (mode != MOTEUS_MODE_POSITION || status != commanded_torque_limit));
}
typedef struct {
    bool confirmed;
    float motor_rev_per_joint_rev, motor_zero_rev;
    int8_t direction;
    float min_rad, max_rad;
    float max_velocity_rad_s, max_accel_rad_s2, max_torque_nm;
    float position_tolerance_rad, velocity_tolerance_rad_s, watchdog_s;
    float feedback_agreement_rad; /* Maximum measured moteus/output disagreement. */
    uint32_t command_period_ms, feedback_timeout_ms, motion_timeout_ms;
    uint8_t settle_samples;
    qdd_stop_policy_t stop_policy;
} qdd_config_t;
typedef struct __QDDJoint {
    moteus_motor_t *motor;
    FDCAN_HandleTypeDef *hfdcan;
    GPIO_TypeDef *encoder_gpio_type, *hall_gpio_type;
    uint16_t encoder_pin, hall_pin;
    qdd_config_t config;
    bool allocated, configured, calibrated, is_busy, holding;
    bool output_valid, seen_feedback, stop_pending, stop_acknowledged;
    bool controller_position_seen;
    /* Owned actuation survives TX/ACK failures. This obligation does not
     * maintain torque. HOLD ownership retires only through explicit recovery. */
    bool stop_required;
    float target_rad, measured_rad, output_rad, output_velocity_rad_s;
    uint32_t output_ms, output_sequence, settled_output_sequence;
    uint32_t last_feedback_ms, last_tx_ms, start_ms, consumed_rx, consumed_invalid_rx;
    uint32_t stop_started_ms, stop_rx_count;
    uint8_t settled_samples;
    motion_result_t fault, observed_fault;
} QDDJoint_t;
qdd_config_t qdd_config_unset(void);
QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *, uint32_t,
    GPIO_TypeDef *, uint16_t, GPIO_TypeDef *, uint16_t, uint8_t);
motion_result_t qdd_configure(QDDJoint_t *, const qdd_config_t *);
/* Only after establishing the physical joint reference with measured data. */
void qdd_set_reference_valid(QDDJoint_t *, bool);
void qdd_set_output_feedback(QDDJoint_t *, float radians, uint32_t now_ms, bool valid);
motion_result_t qdd_preflight(const QDDJoint_t *, float radians, uint32_t now_ms);
motion_result_t qdd_start(QDDJoint_t *, float radians, uint32_t now_ms);
void qdd_tick(QDDJoint_t *, uint32_t now_ms);
/* Read-only pre-dispatch check of latched faults and the next tick's active
 * motion/normal calibrated HOLD predicates. OK means no rejection by this
 * check, not motion completion or authorization. Does not require passive
 * devices to be referenced, consume feedback, acknowledge STOP, or transmit.
 * Post-STOP unreferenced HOLD
 * remains governed by the stop supervisor and finite watchdog. */
motion_result_t qdd_validate_active(const QDDJoint_t *, uint32_t now_ms);
motion_result_t qdd_status(const QDDJoint_t *, uint32_t now_ms);
motion_result_t qdd_stop(QDDJoint_t *, uint32_t now_ms);
/* Read-only full stop evidence, not merely a controller mode acknowledgement. */
bool qdd_stop_confirmed(const QDDJoint_t *, uint32_t now_ms);
/* Recovery never establishes a reference or resumes motion. */
motion_result_t qdd_recover(QDDJoint_t *, uint32_t now_ms);
uint32_t qdd_feedback_age(const QDDJoint_t *, uint32_t now_ms);
void qdd_joint_destroy(QDDJoint_t *);
/* Legacy move arguments are joint-output revolutions. No fake calibration. */
void qdd_calibrate(QDDJoint_t *);
bool qdd_read_pos(QDDJoint_t *, float *);
bool qdd_send_pos_block(QDDJoint_t *, float);
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *, float);
bool qdd_check_joint_busy(QDDJoint_t *);
bool qdd_joint_apply_torque(QDDJoint_t *, float);
bool qdd_check_calibrated(QDDJoint_t *);
bool qdd_joint_stop(QDDJoint_t *);
void qdd_print_joint_state(QDDJoint_t *);
#endif
