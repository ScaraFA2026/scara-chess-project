#include "qdd_joint.h"
#include <string.h>
#include <stdio.h>
#include <limits.h>
#include <float.h>
#define TWO_PI_F 6.2831853071795864769f
#define TWO_PI_D 6.2831853071795864769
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
static bool watchdog_valid(float seconds)
{
    /* moteus decrements a binary32 timeout at up to 30 kHz. Require numeric
     * progress at that rate; this does not choose a physical stopping time. */
    return positive(seconds) && (float)(seconds - 1.0f / 30000.0f) < seconds;
}
static bool finite_float(double value, float *out)
{
    if (!isfinite(value) || fabs(value) > FLT_MAX) return false;
    *out = (float)value;
    return isfinite(*out);
}
static bool joint_position_exact(const qdd_config_t *c, float motor, double *rad)
{
    *rad = ((double)motor - c->motor_zero_rev) * TWO_PI_D /
           c->motor_rev_per_joint_rev * c->direction;
    return isfinite(*rad) && fabs(*rad) <= FLT_MAX;
}
static bool joint_position(const qdd_config_t *c, float motor, float *rad)
{
    double exact;
    return joint_position_exact(c, motor, &exact) && finite_float(exact, rad);
}
static bool motor_position(const qdd_config_t *c, float rad, float *motor)
{
    double roundtrip;
    if (!finite_float((double)c->motor_zero_rev + (double)c->direction * rad *
                      c->motor_rev_per_joint_rev / TWO_PI_D, motor) ||
        !joint_position_exact(c, *motor, &roundtrip)) return false;
    if (roundtrip < c->min_rad || roundtrip > c->max_rad) {
        /* Nearest rounding can cross an inclusive endpoint. Try the adjacent
         * motor float toward the interval interior without widening limits. */
        bool increase = (roundtrip < c->min_rad) == (c->direction > 0);
        *motor = nextafterf(*motor, increase ? INFINITY : -INFINITY);
        if (!joint_position_exact(c, *motor, &roundtrip)) return false;
    }
    return roundtrip >= c->min_rad && roundtrip <= c->max_rad &&
        fabs((double)roundtrip - rad) <= c->position_tolerance_rad;
}
static bool motor_rate(const qdd_config_t *c, float rate, float *motor)
{
    return finite_float((double)rate * c->motor_rev_per_joint_rev / TWO_PI_D, motor) &&
        *motor > 0.0f;
}
static bool config_valid(const qdd_config_t *c)
{
    float converted;
    return c && c->confirmed && positive(c->motor_rev_per_joint_rev) &&
        isfinite(c->motor_zero_rev) && (c->direction == 1 || c->direction == -1) &&
        isfinite(c->min_rad) && isfinite(c->max_rad) && c->min_rad < c->max_rad &&
        positive(c->max_velocity_rad_s) && positive(c->max_accel_rad_s2) &&
        positive(c->max_torque_nm) && positive(c->position_tolerance_rad) &&
        positive(c->velocity_tolerance_rad_s) && watchdog_valid(c->watchdog_s) &&
        positive(c->feedback_agreement_rad) && c->feedback_agreement_rad >= c->position_tolerance_rad &&
        c->command_period_ms > 0 && c->command_period_ms <= 20 &&
        c->position_tolerance_rad <= 0.000872664626f &&
        c->feedback_timeout_ms > c->command_period_ms &&
        c->feedback_timeout_ms < INT32_MAX && c->motion_timeout_ms > 0 &&
        c->motion_timeout_ms < INT32_MAX && c->settle_samples >= 3 &&
        c->watchdog_s * 1000.0f > (float)c->feedback_timeout_ms &&
        c->watchdog_s * 1000.0f < (float)INT32_MAX &&
        c->stop_policy >= QDD_STOP_COAST && c->stop_policy <= QDD_STOP_HOLD &&
        motor_rate(c, c->max_velocity_rad_s, &converted) &&
        motor_rate(c, c->max_accel_rad_s2, &converted) &&
        motor_position(c, c->min_rad, &converted) &&
        motor_position(c, c->max_rad, &converted);
}
static void observe_feedback(moteus_motor_t *motor, const moteus_result_t *r, void *user)
{
    QDDJoint_t *j = user;
    if (!j || !j->allocated || j->motor != motor) return;
    motion_result_t fault = MOTION_OK;
    if (qdd_controller_faulted(r->mode, r->fault)) fault = MOTION_DEVICE_FAULT;
    else if (j->configured && (j->is_busy || j->holding)) {
        double measured;
        if (!joint_position_exact(&j->config, r->position, &measured) ||
            measured < j->config.min_rad || measured > j->config.max_rad) fault = MOTION_INVALID;
        if (fault == MOTION_OK && !j->stop_pending &&
            (j->is_busy || (j->holding && j->calibrated))) {
            if (r->mode == MOTEUS_MODE_POSITION) j->controller_position_seen = true;
            else if (j->controller_position_seen ||
                     HAL_GetTick() - j->start_ms >= j->config.feedback_timeout_ms)
                fault = MOTION_DEVICE_FAULT;
        }
    }
    /* Foreground RX may publish several samples before dispatch/tick. Preserve
     * the first controller/bounds/mode violation without actuating here.
     * Encoder agreement remains checked after scheduled encoder acquisition. */
    if (j->observed_fault == MOTION_OK) j->observed_fault = fault;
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
        moteus_set_response_callback(j->motor, observe_feedback, j);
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
    if (j->is_busy || j->holding || j->stop_pending || j->stop_required) return MOTION_BUSY;
    qdd_config_t copy = c ? *c : qdd_config_unset();
    j->configured = j->calibrated = j->seen_feedback = false;
    j->measured_rad = NAN;
    j->consumed_rx = j->motor->rx_count; /* Require a sample after reconfiguration. */
    j->consumed_invalid_rx = j->motor->invalid_rx_count;
    j->config = qdd_config_unset();
    if (!config_valid(&copy)) return MOTION_NOT_CONFIGURED;
    j->config = copy; j->configured = true;
    return MOTION_OK;
}
void qdd_set_reference_valid(QDDJoint_t *j, bool valid)
{
    if (j && valid && (j->holding || j->is_busy || j->stop_pending || j->stop_required)) return;
    if (j && !valid && (j->holding || j->is_busy)) {
        (void)qdd_stop(j, HAL_GetTick());
        if (j->fault == MOTION_OK) j->fault = MOTION_UNHOMED;
    }
    if (j) j->calibrated = valid && j->allocated && j->configured && j->output_valid &&
        j->fault == MOTION_OK && j->observed_fault == MOTION_OK &&
        !j->holding && !j->is_busy && !j->stop_pending && !j->stop_required;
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
    return j && j->motor && (j->seen_feedback || j->motor->rx_count != j->consumed_rx) ?
        now - j->motor->last_rx_ms : UINT32_MAX;
}
/* RX may publish a sample before the next qdd_tick (including before host
 * dispatch). Never mix its mode/fault with the previous cached position. */
static motion_result_t motor_feedback(const QDDJoint_t *j, uint32_t now, double *rad)
{
    if (!j->motor || !j->motor->registered) return MOTION_COMM;
    if (j->motor->last_error == MOTEUS_ERR_INVALID_FRAME ||
        j->motor->invalid_rx_count != j->consumed_invalid_rx) return MOTION_COMM;
    if (qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms) return MOTION_STALE;
    const moteus_result_t *r = &j->motor->result;
    if ((r->valid_fields & MOTEUS_FEEDBACK_REQUIRED) != MOTEUS_FEEDBACK_REQUIRED ||
        !isfinite(r->position) || !isfinite(r->velocity)) return MOTION_COMM;
    if (qdd_controller_faulted(r->mode, r->fault))
        return MOTION_DEVICE_FAULT;
    if (!joint_position_exact(&j->config, r->position, rad) ||
        *rad < j->config.min_rad || *rad > j->config.max_rad) return MOTION_INVALID;
    return MOTION_OK;
}
static motion_result_t healthy(const QDDJoint_t *j, uint32_t now, double *motor_rad)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (j->fault != MOTION_OK) return j->fault;
    if (j->observed_fault != MOTION_OK) return j->observed_fault;
    if (!j->configured) return MOTION_NOT_CONFIGURED;
    if (!j->calibrated) return MOTION_UNHOMED;
    double measured;
    motion_result_t feedback = motor_feedback(j, now, &measured);
    if (feedback != MOTION_OK) return feedback;
    if (!j->output_valid || now - j->output_ms >= j->config.feedback_timeout_ms) return MOTION_STALE;
    if (!isfinite(j->output_rad) ||
        j->output_rad < j->config.min_rad || j->output_rad > j->config.max_rad) return MOTION_INVALID;
    if (fabs(measured - j->output_rad) > j->config.feedback_agreement_rad) return MOTION_DEVICE_FAULT;
    if (motor_rad) *motor_rad = measured;
    return MOTION_OK;
}
/* Keep pre-dispatch validation and the next tick's active fault predicates
 * identical. The caller supplies freshness before tick consumes the sample. */
static bool monitors_active(const QDDJoint_t *j)
{
    return j && (j->is_busy ||
        (j->holding && j->calibrated && j->fault == MOTION_OK && !j->stop_pending));
}
static motion_result_t active_check(const QDDJoint_t *j, uint32_t now,
    bool fresh, double *motor_rad)
{
    double measured;
    motion_result_t r = healthy(j, now, &measured);
    if (r != MOTION_OK) return r;
    if (j->is_busy && now - j->start_ms >= j->config.motion_timeout_ms)
        return MOTION_TIMEOUT;
    if (fresh && j->motor->result.mode != MOTEUS_MODE_POSITION &&
        (j->controller_position_seen || now - j->start_ms >= j->config.feedback_timeout_ms))
        return MOTION_DEVICE_FAULT;
    /* A settled target is fixed: either currently valid sample can reveal
     * drift, including an encoder job completed after this tick consumed CAN. */
    if (!j->is_busy &&
        (fabsf(j->output_rad - j->target_rad) > j->config.position_tolerance_rad ||
         fabs(measured - j->target_rad) > j->config.position_tolerance_rad))
        return MOTION_DEVICE_FAULT;
    if (motor_rad) *motor_rad = measured;
    return MOTION_OK;
}
motion_result_t qdd_validate_active(const QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (j->fault != MOTION_OK) return j->fault;
    if (j->observed_fault != MOTION_OK) return j->observed_fault;
    if (j->motor && j->motor->invalid_rx_count != j->consumed_invalid_rx)
        return MOTION_COMM;
    if (!monitors_active(j)) return MOTION_OK;
    return active_check(j, now, j->motor && j->motor->rx_count != j->consumed_rx, NULL);
}
motion_result_t qdd_preflight(const QDDJoint_t *j, float rad, uint32_t now)
{
    if (!isfinite(rad)) return MOTION_INVALID;
    motion_result_t r = healthy(j, now, NULL);
    if (r != MOTION_OK) return r;
    if (j->is_busy || j->stop_pending || (j->stop_required && !j->holding)) return MOTION_BUSY;
    if (rad < j->config.min_rad || rad > j->config.max_rad) return MOTION_INVALID;
    float converted;
    if (!motor_position(&j->config, rad, &converted)) return MOTION_INVALID;
    if (j->motor->result.mode != (j->holding ? MOTEUS_MODE_POSITION : MOTEUS_MODE_STOPPED))
        return MOTION_DEVICE_FAULT;
    return MOTION_OK;
}
static HAL_StatusTypeDef send_target(QDDJoint_t *j, uint32_t now)
{
    moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
    if (!motor_position(&j->config, j->target_rad, &cmd.position) ||
        !motor_rate(&j->config, j->config.max_velocity_rad_s, &cmd.velocity_limit) ||
        !motor_rate(&j->config, j->config.max_accel_rad_s2, &cmd.accel_limit)) return HAL_ERROR;
    cmd.velocity = 0.0f;
    cmd.max_torque = j->config.max_torque_nm;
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
    j->controller_position_seen = j->holding;
    if (send_target(j, now) != HAL_OK) {
        /* A rejected new command must never become a later hold heartbeat. */
        j->target_rad = previous_target;
        (void)qdd_stop(j, now);
        j->fault = MOTION_COMM;
        return j->fault;
    }
    j->is_busy = true; j->holding = true; j->stop_acknowledged = false;
    j->stop_required = true; j->stop_rx_count = j->motor->rx_count;
    return MOTION_OK; /* Transmit accepted; NOT physical completion. */
}
motion_result_t qdd_stop(QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (!j->configured || j->config.stop_policy == QDD_STOP_UNSET) return MOTION_NOT_CONFIGURED;
    if (j->stop_pending) return MOTION_OK; /* Preserve the original request/deadline. */
    if (!j->holding && !j->is_busy && !j->stop_required) { j->calibrated = false; return MOTION_OK; }
    HAL_StatusTypeDef s;
    bool owned = j->holding || j->is_busy || j->stop_required;
    j->stop_required = owned;
    j->stop_rx_count = j->motor->rx_count;
    j->is_busy = false; j->holding = false; j->calibrated = false;
    j->stop_acknowledged = false; j->stop_pending = false;
    if (j->config.stop_policy == QDD_STOP_HOLD) {
        /* Only retry an already owned POSITION hold. A passive or STOPPED
         * motor must never be energized merely to satisfy a stop request. */
        if (!owned) return MOTION_OK;
        double measured;
        motion_result_t feedback = motor_feedback(j, now, &measured);
        if (feedback != MOTION_OK) return feedback;
        if (j->motor->result.mode != MOTEUS_MODE_POSITION) return MOTION_DEVICE_FAULT;
        j->target_rad = j->measured_rad = (float)measured;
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
/* Keep runtime completion and persistent-obligation clearance on the same
 * measured evidence. Historical motion faults do not prevent proving a stop. */
static bool stopped_measurement(const QDDJoint_t *j, uint32_t now, uint8_t expected)
{
    if (!j || !j->allocated || !j->configured || !j->motor || !j->motor->registered ||
        j->motor->last_error != MOTEUS_OK ||
        qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms ||
        (j->motor->result.valid_fields & MOTEUS_FEEDBACK_REQUIRED) != MOTEUS_FEEDBACK_REQUIRED ||
        qdd_controller_faulted(j->motor->result.mode, j->motor->result.fault) ||
        j->motor->result.mode != expected || !isfinite(j->motor->result.position) ||
        !isfinite(j->motor->result.velocity) ||
        fabs((double)j->motor->result.velocity) * TWO_PI_D / j->config.motor_rev_per_joint_rev >
            j->config.velocity_tolerance_rad_s ||
        !j->output_valid || now - j->output_ms >= j->config.feedback_timeout_ms ||
        !isfinite(j->output_rad) || !isfinite(j->output_velocity_rad_s) ||
        fabsf(j->output_velocity_rad_s) > j->config.velocity_tolerance_rad_s)
        return false;
    return true;
}
bool qdd_stop_confirmed(const QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->stop_acknowledged || j->config.stop_policy == QDD_STOP_UNSET) return false;
    uint8_t expected = j->config.stop_policy == QDD_STOP_COAST ? MOTEUS_MODE_STOPPED :
        j->config.stop_policy == QDD_STOP_BRAKE ? MOTEUS_MODE_BRAKE : MOTEUS_MODE_POSITION;
    return stopped_measurement(j, now, expected);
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
    if (j->observed_fault != MOTION_OK) fail(j, j->observed_fault, now);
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
            if (j->configured && !joint_position(&j->config, r->position, &j->measured_rad))
                j->measured_rad = NAN;
            if (j->is_busy && r->mode == MOTEUS_MODE_POSITION) j->controller_position_seen = true;
            if (qdd_controller_faulted(r->mode, r->fault))
                fail(j, MOTION_DEVICE_FAULT, now);
            if (j->stop_pending && j->motor->rx_count != j->stop_rx_count) {
                uint8_t expected = j->config.stop_policy == QDD_STOP_COAST ? MOTEUS_MODE_STOPPED :
                    j->config.stop_policy == QDD_STOP_BRAKE ? MOTEUS_MODE_BRAKE : MOTEUS_MODE_POSITION;
                if (r->mode == expected && !qdd_controller_faulted(r->mode, r->fault) &&
                    now - j->stop_started_ms < j->config.feedback_timeout_ms) {
                    j->stop_pending = false; j->stop_acknowledged = true;
                }
            }
        }
    }
    if (monitors_active(j)) {
        double measured;
        motion_result_t r = active_check(j, now, fresh, &measured);
        if (r != MOTION_OK) fail(j, r, now);
        else if (fresh && j->is_busy && j->motor->result.mode == MOTEUS_MODE_POSITION &&
                 j->output_sequence != j->settled_output_sequence) {
            j->controller_position_seen = true;
            j->settled_output_sequence = j->output_sequence;
            double velocity = fabs((double)j->motor->result.velocity) * TWO_PI_D / j->config.motor_rev_per_joint_rev;
            if (fabsf(j->output_rad - j->target_rad) <= j->config.position_tolerance_rad &&
                fabs(measured - j->target_rad) <= j->config.position_tolerance_rad &&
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
    /* HOLD remains owned even after stationary confirmation: later feedback
     * loss must not turn a still energized controller into a passive device.
     * Only explicit fresh STOPPED recovery retires HOLD ownership. */
    if (j->stop_required && j->config.stop_policy != QDD_STOP_HOLD &&
        qdd_stop_confirmed(j, now)) j->stop_required = false;
    uint32_t period = j->configured ? j->config.command_period_ms : 20U;
    if (now - j->last_tx_ms < period) return;
    HAL_StatusTypeDef sent;
    double hold_measured;
    bool maintain_hold = j->holding && motor_feedback(j, now, &hold_measured) == MOTION_OK &&
        (j->motor->result.mode == MOTEUS_MODE_POSITION ||
        (j->is_busy && !j->controller_position_seen && now - j->start_ms < j->config.feedback_timeout_ms));
    if (maintain_hold) sent = send_target(j, now);
    else { j->holding = false; j->last_tx_ms = now; sent = moteus_begin_query(j->motor); }
    if (sent != HAL_OK && (j->is_busy || j->holding)) fail(j, MOTION_COMM, now);
}
motion_result_t qdd_status(const QDDJoint_t *j, uint32_t now)
{
    motion_result_t r = monitors_active(j) ? qdd_validate_active(j, now) : healthy(j, now, NULL);
    return r == MOTION_OK && (j->is_busy || j->stop_pending) ? MOTION_BUSY : r;
}
motion_result_t qdd_recover(QDDJoint_t *j, uint32_t now)
{
    if (!j || !j->allocated) return MOTION_INVALID;
    if (!j->configured) return MOTION_NOT_CONFIGURED;
    if (j->is_busy || j->stop_pending || j->holding) return MOTION_BUSY;
    double measured;
    motion_result_t feedback = motor_feedback(j, now, &measured);
    if (feedback != MOTION_OK) return feedback;
    if (j->motor->result.mode != MOTEUS_MODE_STOPPED || j->motor->result.fault != 0) return MOTION_DEVICE_FAULT;
    if (j->stop_required && (j->motor->rx_count == j->stop_rx_count ||
        !stopped_measurement(j, now, MOTEUS_MODE_STOPPED))) return MOTION_BUSY;
    j->stop_required = false;
    j->fault = j->observed_fault = MOTION_OK; j->calibrated = false;
    return MOTION_OK;
}
void qdd_joint_destroy(QDDJoint_t *j)
{
    if (!j || !j->allocated || j->is_busy || j->holding || j->stop_pending || j->stop_required) return;
    moteus_deinit(j->motor); memset(j, 0, sizeof(*j));
}
void qdd_calibrate(QDDJoint_t *j) { qdd_set_reference_valid(j, false); }
bool qdd_read_pos(QDDJoint_t *j, float *rev)
{
    if (!rev || healthy(j, HAL_GetTick(), NULL) != MOTION_OK) return false;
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
