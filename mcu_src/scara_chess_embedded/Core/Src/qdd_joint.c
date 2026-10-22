#include "qdd_joint.h"
#include <string.h>
#include <stdio.h>
#include <limits.h>
#define TWO_PI_F 6.2831853071795864769f
static QDDJoint_t joints[MOTEUS_MAX_MOTORS];

qdd_config_t qdd_config_unset(void)
{
    qdd_config_t c = {0};
    c.motor_rev_per_joint_rev = c.motor_zero_rev = NAN;
    c.min_rad = c.max_rad = NAN;
    c.max_velocity_rad_s = c.max_accel_rad_s2 = c.max_torque_nm = NAN;
    c.position_tolerance_rad = c.velocity_tolerance_rad_s = c.watchdog_s = NAN;
    c.feedback_agreement_rad = NAN;
    return c;
}
static bool positive(float x) { return isfinite(x) && x > 0.0f; }
static bool config_valid(const qdd_config_t *c)
{
    return c && c->confirmed && positive(c->motor_rev_per_joint_rev) &&
        isfinite(c->motor_zero_rev) && (c->direction == 1 || c->direction == -1) &&
        isfinite(c->min_rad) && isfinite(c->max_rad) && c->min_rad < c->max_rad &&
        positive(c->max_velocity_rad_s) && positive(c->max_accel_rad_s2) &&
        positive(c->max_torque_nm) && positive(c->position_tolerance_rad) &&
        positive(c->velocity_tolerance_rad_s) && positive(c->watchdog_s) &&
        positive(c->feedback_agreement_rad) && c->feedback_agreement_rad >= c->position_tolerance_rad &&
        c->command_period_ms > 0 && c->command_period_ms <= 20 &&
        c->position_tolerance_rad <= 0.000872664626f &&
        c->feedback_timeout_ms > c->command_period_ms &&
        c->feedback_timeout_ms < INT32_MAX && c->motion_timeout_ms > 0 &&
        c->motion_timeout_ms < INT32_MAX && c->settle_samples >= 3 &&
        c->watchdog_s * 1000.0f > (float)c->feedback_timeout_ms &&
        c->watchdog_s * 1000.0f < (float)INT32_MAX &&
        c->stop_policy >= QDD_STOP_COAST && c->stop_policy <= QDD_STOP_HOLD &&
        isfinite(c->max_velocity_rad_s * c->motor_rev_per_joint_rev) &&
        isfinite(c->max_accel_rad_s2 * c->motor_rev_per_joint_rev) &&
        isfinite(c->min_rad * c->motor_rev_per_joint_rev / TWO_PI_F + c->motor_zero_rev) &&
        isfinite(c->max_rad * c->motor_rev_per_joint_rev / TWO_PI_F + c->motor_zero_rev);
}
QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *can, uint32_t id,
    GPIO_TypeDef *encoder_port, uint16_t encoder_pin,
    GPIO_TypeDef *hall_port, uint16_t hall_pin, uint8_t legacy_gear_ratio)
{
    (void)legacy_gear_ratio;
    if (!can || id == 0 || id > 127 || moteus_get_motor_by_id((uint8_t)id)) return NULL;
    for (unsigned i = 0; i < MOTEUS_MAX_MOTORS; ++i) {
        if (joints[i].allocated) continue;
        QDDJoint_t *j = &joints[i];
        memset(j, 0, sizeof(*j));
        j->motor = moteus_init(can, (uint8_t)id);
        if (!j->motor) return NULL;
        j->allocated = true; j->hfdcan = can;
        j->encoder_gpio_type = encoder_port; j->encoder_pin = encoder_pin;
        j->hall_gpio_type = hall_port; j->hall_pin = hall_pin;
        j->config = qdd_config_unset();
        j->target_rad = j->measured_rad = j->output_rad = j->output_velocity_rad_s = NAN;
        moteus_query_resolution_t query = {0};
        query.mode = query.fault = MOTEUS_RES_INT8;
        query.position = query.velocity = MOTEUS_RES_FLOAT;
        moteus_set_query_resolution(j->motor, &query);
        moteus_position_resolution_t res = {0};
        res.position = res.velocity = res.max_torque = MOTEUS_RES_FLOAT;
        res.watchdog_timeout = res.velocity_limit = res.accel_limit = MOTEUS_RES_FLOAT;
        moteus_set_command_resolution(j->motor, &res);
        return j; /* No actuation, configuration writes, or bus init. */
    }
    return NULL;
}
motion_result_t qdd_configure(QDDJoint_t *j, const qdd_config_t *c)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (j->is_busy || j->holding || j->stop_pending) return MOTION_BUSY;
    j->configured = j->calibrated = j->seen_feedback = false;
    j->measured_rad = NAN;
    j->config = qdd_config_unset();
    if (!config_valid(c)) return MOTION_NOT_CONFIGURED;
    j->config = *c; j->configured = true;
    return MOTION_OK;
}
void qdd_set_reference_valid(QDDJoint_t *j, bool valid)
{
    if (j) j->calibrated = valid && j->configured && j->output_valid && !j->holding && !j->is_busy;
}
void qdd_set_output_feedback(QDDJoint_t *j, float rad, uint32_t now, bool valid)
{
    if (!j) return;
    if (!valid || !isfinite(rad)) { j->output_valid = false; return; }
    if (j->output_valid && now != j->output_ms)
        j->output_velocity_rad_s = (rad - j->output_rad) * 1000.0f / (float)(now - j->output_ms);
    else j->output_velocity_rad_s = NAN;
    j->output_rad = rad; j->output_ms = now; j->output_valid = true;
    ++j->output_sequence;
}
uint32_t qdd_feedback_age(const QDDJoint_t *j, uint32_t now)
{
    return j && j->seen_feedback ? now - j->last_feedback_ms : UINT32_MAX;
}
static motion_result_t healthy(const QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (j->fault != MOTION_OK) return j->fault;
    if (!j->configured) return MOTION_NOT_CONFIGURED;
    if (!j->calibrated) return MOTION_UNHOMED;
    if (j->motor->last_error == MOTEUS_ERR_INVALID_FRAME) return MOTION_COMM;
    if (!j->seen_feedback || qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms ||
        !j->output_valid || now - j->output_ms >= j->config.feedback_timeout_ms) return MOTION_STALE;
    if (j->motor->result.fault != 0 || j->motor->result.mode == MOTEUS_MODE_FAULT ||
        j->motor->result.mode == MOTEUS_MODE_TIMEOUT) return MOTION_DEVICE_FAULT;
    if (!isfinite(j->measured_rad) || !isfinite(j->output_rad) ||
        j->measured_rad < j->config.min_rad || j->measured_rad > j->config.max_rad ||
        j->output_rad < j->config.min_rad || j->output_rad > j->config.max_rad) return MOTION_INVALID;
    if (fabsf(j->measured_rad - j->output_rad) > j->config.feedback_agreement_rad) return MOTION_DEVICE_FAULT;
    return MOTION_OK;
}
motion_result_t qdd_preflight(const QDDJoint_t *j, float rad, uint32_t now)
{
    if (!isfinite(rad)) return MOTION_INVALID;
    motion_result_t r = healthy(j, now);
    if (r != MOTION_OK) return r;
    if (j->is_busy || j->stop_pending) return MOTION_BUSY;
    if (rad < j->config.min_rad || rad > j->config.max_rad) return MOTION_INVALID;
    return MOTION_OK;
}
static HAL_StatusTypeDef send_target(QDDJoint_t *j, uint32_t now)
{
    moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
    float scale = j->config.motor_rev_per_joint_rev / TWO_PI_F;
    cmd.position = j->config.motor_zero_rev + j->config.direction * j->target_rad * scale;
    cmd.velocity = 0.0f;
    cmd.max_torque = j->config.max_torque_nm;
    cmd.velocity_limit = j->config.max_velocity_rad_s * scale;
    cmd.accel_limit = j->config.max_accel_rad_s2 * scale;
    cmd.watchdog_timeout = j->config.watchdog_s;
    j->last_tx_ms = now;
    return moteus_begin_position(j->motor, &cmd);
}
motion_result_t qdd_start(QDDJoint_t *j, float rad, uint32_t now)
{
    motion_result_t r = qdd_preflight(j, rad, now);
    if (r != MOTION_OK) return r;
    float previous_target = j->target_rad;
    j->target_rad = rad; j->start_ms = now;
    j->settled_samples = 0; j->settled_output_sequence = j->output_sequence;
    j->controller_position_seen = false;
    if (send_target(j, now) != HAL_OK) {
        /* A rejected new command must never become a later hold heartbeat. */
        j->target_rad = previous_target;
        (void)qdd_stop(j, now);
        j->fault = MOTION_COMM;
        return j->fault;
    }
    j->is_busy = true; j->holding = true; j->stop_acknowledged = false;
    return MOTION_OK; /* Transmit accepted; NOT physical completion. */
}
motion_result_t qdd_stop(QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (!j->configured || j->config.stop_policy == QDD_STOP_UNSET) return MOTION_NOT_CONFIGURED;
    HAL_StatusTypeDef s;
    bool was_holding = j->holding;
    bool was_active = j->holding || j->is_busy;
    j->is_busy = false; j->holding = false; j->calibrated = false;
    j->stop_acknowledged = false; j->stop_pending = false;
    if (!was_active) return MOTION_OK;
    if (j->config.stop_policy == QDD_STOP_HOLD) {
        /* Never energize a passive motor to stop it. If feedback is invalid,
         * stop renewing commands: the finite controller watchdog applies. */
        if (!was_holding) return MOTION_OK;
        if (!j->seen_feedback || qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms ||
            !isfinite(j->measured_rad) || j->motor->result.fault != 0 ||
            j->motor->result.mode != MOTEUS_MODE_POSITION) return MOTION_STALE;
        j->target_rad = j->measured_rad;
        s = send_target(j, now);
        j->holding = (s == HAL_OK);
    } else if (j->config.stop_policy == QDD_STOP_BRAKE) s = moteus_begin_brake(j->motor);
    else s = moteus_begin_stop(j->motor);
    j->last_tx_ms = now; j->stop_started_ms = now;
    j->stop_rx_count = j->motor->rx_count;
    j->stop_pending = s == HAL_OK;
    if (s != HAL_OK) { j->fault = MOTION_COMM; return MOTION_COMM; }
    return MOTION_OK; /* Requested; inspect acknowledgement and velocity. */
}
static void fail(QDDJoint_t *j, motion_result_t fault, uint32_t now)
{
    if (j->fault != MOTION_OK) return;
    (void)qdd_stop(j, now);
    j->fault = fault;
}
void qdd_tick(QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return;
    if (j->motor->invalid_rx_count != j->consumed_invalid_rx) {
        j->consumed_invalid_rx = j->motor->invalid_rx_count;
        if (j->holding || j->is_busy) fail(j, MOTION_COMM, now);
    }
    bool fresh = j->motor->rx_count != j->consumed_rx;
    if (fresh) {
        j->consumed_rx = j->motor->rx_count;
        const moteus_result_t *r = &j->motor->result;
        if ((r->valid_fields & MOTEUS_FEEDBACK_REQUIRED) != MOTEUS_FEEDBACK_REQUIRED ||
            !isfinite(r->position) || !isfinite(r->velocity)) {
            if (j->holding || j->is_busy) fail(j, MOTION_COMM, now);
            fresh = false;
        } else {
            j->seen_feedback = true; j->last_feedback_ms = j->motor->last_rx_ms;
            if (j->configured) j->measured_rad = (r->position - j->config.motor_zero_rev) *
                TWO_PI_F / j->config.motor_rev_per_joint_rev * j->config.direction;
            if (r->fault || r->mode == MOTEUS_MODE_FAULT || r->mode == MOTEUS_MODE_TIMEOUT)
                fail(j, MOTION_DEVICE_FAULT, now);
            if (j->stop_pending && j->motor->rx_count != j->stop_rx_count) {
                uint8_t expected = j->config.stop_policy == QDD_STOP_COAST ? MOTEUS_MODE_STOPPED :
                    j->config.stop_policy == QDD_STOP_BRAKE ? MOTEUS_MODE_BRAKE : MOTEUS_MODE_POSITION;
                if (r->mode == expected && r->fault == 0) {
                    j->stop_pending = false; j->stop_acknowledged = true;
                }
            }
        }
    }
    if (j->is_busy || (j->holding && j->calibrated && j->fault == MOTION_OK && !j->stop_pending)) {
        motion_result_t r = healthy(j, now);
        if (r != MOTION_OK) fail(j, r, now);
        else if (j->is_busy && now - j->start_ms >= j->config.motion_timeout_ms) fail(j, MOTION_TIMEOUT, now);
        else if (fresh && j->motor->result.mode != MOTEUS_MODE_POSITION &&
            (j->controller_position_seen || now - j->start_ms >= j->config.feedback_timeout_ms)) fail(j, MOTION_DEVICE_FAULT, now);
        else if (!j->is_busy && fresh &&
            (fabsf(j->output_rad - j->target_rad) > j->config.position_tolerance_rad ||
             fabsf(j->measured_rad - j->target_rad) > j->config.position_tolerance_rad)) fail(j, MOTION_DEVICE_FAULT, now);
        else if (fresh && j->is_busy && j->motor->result.mode == MOTEUS_MODE_POSITION &&
                 j->output_sequence != j->settled_output_sequence) {
            j->controller_position_seen = true;
            j->settled_output_sequence = j->output_sequence;
            float velocity = fabsf(j->motor->result.velocity) * TWO_PI_F / j->config.motor_rev_per_joint_rev;
            if (fabsf(j->output_rad - j->target_rad) <= j->config.position_tolerance_rad &&
                fabsf(j->measured_rad - j->target_rad) <= j->config.position_tolerance_rad &&
                velocity <= j->config.velocity_tolerance_rad_s &&
                isfinite(j->output_velocity_rad_s) &&
                fabsf(j->output_velocity_rad_s) <= j->config.velocity_tolerance_rad_s) {
                if (++j->settled_samples >= j->config.settle_samples) j->is_busy = false;
            } else j->settled_samples = 0;
        }
    }
    if (j->stop_pending && now - j->stop_started_ms >= j->config.feedback_timeout_ms) {
        j->stop_pending = false; j->fault = MOTION_TIMEOUT;
    }
    uint32_t period = j->configured ? j->config.command_period_ms : 20U;
    if (now - j->last_tx_ms < period) return;
    HAL_StatusTypeDef sent;
    bool maintain_hold = j->holding && j->seen_feedback &&
        qdd_feedback_age(j, now) < j->config.feedback_timeout_ms &&
        j->motor->result.fault == 0 && (j->motor->result.mode == MOTEUS_MODE_POSITION ||
        (j->is_busy && !j->controller_position_seen && now - j->start_ms < j->config.feedback_timeout_ms));
    if (maintain_hold) sent = send_target(j, now);
    else { j->holding = false; j->last_tx_ms = now; sent = moteus_begin_query(j->motor); }
    if (sent != HAL_OK && (j->is_busy || j->holding)) fail(j, MOTION_COMM, now);
}
motion_result_t qdd_status(const QDDJoint_t *j, uint32_t now)
{
    motion_result_t r = healthy(j, now);
    return r == MOTION_OK && (j->is_busy || j->stop_pending) ? MOTION_BUSY : r;
}
motion_result_t qdd_recover(QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (j->is_busy || j->stop_pending || j->holding) return MOTION_BUSY;
    if (!j->seen_feedback || qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms) return MOTION_STALE;
    if (j->motor->result.mode != MOTEUS_MODE_STOPPED || j->motor->result.fault != 0) return MOTION_DEVICE_FAULT;
    j->fault = MOTION_OK; j->calibrated = false;
    return MOTION_OK;
}
void qdd_joint_destroy(QDDJoint_t *j)
{
    if (!j || !j->allocated || j->is_busy || j->holding || j->stop_pending) return;
    moteus_deinit(j->motor); memset(j, 0, sizeof(*j));
}
void qdd_calibrate(QDDJoint_t *j) { if (j) j->calibrated = false; }
bool qdd_read_pos(QDDJoint_t *j, float *rev)
{
    if (!rev || healthy(j, HAL_GetTick()) != MOTION_OK) return false;
    *rev = j->output_rad / TWO_PI_F; return true;
}
bool qdd_send_pos_block(QDDJoint_t *j, float rev)
{ (void)j; (void)rev; return false; }
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *j, float rev)
{ return qdd_start(j, rev * TWO_PI_F, HAL_GetTick()) == MOTION_OK ? HAL_OK : HAL_ERROR; }
bool qdd_check_joint_busy(QDDJoint_t *j)
{ return !j || qdd_status(j, HAL_GetTick()) != MOTION_OK; }
bool qdd_joint_apply_torque(QDDJoint_t *j, float torque)
{ (void)j; (void)torque; return false; }
bool qdd_check_calibrated(QDDJoint_t *j) { return j && j->calibrated; }
bool qdd_joint_stop(QDDJoint_t *j) { return qdd_stop(j, HAL_GetTick()) == MOTION_OK; }
void qdd_print_joint_state(QDDJoint_t *j)
{
    if (j) printf("QDD %u status=%u age_ms=%lu mode=%u fault=%u\r\n",
        j->motor->id, (unsigned)qdd_status(j, HAL_GetTick()),
        (unsigned long)qdd_feedback_age(j, HAL_GetTick()), j->motor->result.mode, j->motor->result.fault);
}
