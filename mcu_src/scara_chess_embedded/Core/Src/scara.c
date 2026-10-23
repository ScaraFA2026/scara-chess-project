#include "scara.h"
#include "main.h"
#include <string.h>
#include <math.h>
extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi2, hspi3;
extern TIM_HandleTypeDef htim1;
#define TAU 6.2831853071795864769f
static motion_result_t seq_preflight(void *u, const float t[6], float clearance) {
    Scara_t *s = u;
    uint32_t now = HAL_GetTick();
    if (s->fault != MOTION_OK)
        return s->fault;
    if ((s->selected & COMPONENT_ARM) != COMPONENT_ARM)
        return MOTION_NOT_CONFIGURED;
    if (!s->ef || !s->ef->magnet_configured || s->ef->magnet_on)
        return MOTION_NOT_CONFIGURED;
    motion_result_t r;
    for (unsigned i = 0; i < 2; ++i) {
        r = qdd_preflight(s->joint[i], t[i], now);
        if (r != MOTION_OK)
            return r;
        r = qdd_preflight(s->joint[i], t[i + 3], now);
        if (r != MOTION_OK)
            return r;
    }
    const float z[] = {t[2], t[5], clearance};
    for (unsigned i = 0; i < 3; ++i) {
        r = end_effector_preflight(s->ef, z[i]);
        if (r != MOTION_OK)
            return r;
    }
    /* Validate every future segment and its quantized endpoint before pickup.
     * Current->target checks alone miss a long pickup->clearance return. */
    const float path[] = {clearance, t[2], clearance, t[5], clearance};
    int64_t from = s->ef->position_steps;
    for (unsigned i = 0; i < 5; ++i) {
        ef_z_plan_t plan;
        r = ef_plan_z(&s->ef->config, from, path[i], &plan);
        if (r != MOTION_OK)
            return r;
        from = plan.target_steps;
        if ((i == 0 || i == 2 || i == 4) &&
            !ef_steps_reach_height(&s->ef->config, from, clearance))
            return MOTION_INVALID;
    }
    return MOTION_OK;
}
static motion_result_t seq_z(void *u, float z) {
    Scara_t *s = u;
    return end_effector_start_z(s->ef, z, HAL_GetTick());
}
static motion_result_t seq_xy(void *u, float a, float b) {
    return scara_move_xy(u, a, b, HAL_GetTick());
}
static motion_result_t seq_status(void *u) {
    return scara_status(u, HAL_GetTick());
}
static bool seq_clearance(void *u, float z) {
    return scara_clearance(u, z);
}
static motion_result_t seq_magnet(void *u, bool on) {
    Scara_t *s = u;
    return end_effector_set_magnet(s->ef, on);
}
static void seq_stop(void *u, motion_result_t r) {
    scara_stop(u, r);
}
void scara_init(Scara_t *s, const board_config_t *c) {
    memset(s, 0, sizeof(*s));
    s->config = *c;
    const uint16_t cs[] = {CS_J0_ENCODER_Pin, CS_J1_ENCODER_Pin};
    GPIO_TypeDef *hall[] = {J0_HALL_GPIO_Port, J1_HALL_GPIO_Port};
    const uint16_t hp[] = {J0_HALL_Pin, J1_HALL_Pin};
    for (unsigned i = 0; i < 2; ++i) {
        if (c->motor_id[i] && c->motor_id[i] <= 127 && c->motor_id[i] != BOARD_RESERVED_MOTEUS_ID &&
            (i == 0 || c->motor_id[i] != c->motor_id[0])) {
            s->joint[i] = qdd_joint_init(&hfdcan1, c->motor_id[i], GPIOC, cs[i], hall[i], hp[i], 0);
            /* qdd_tick precedes the encoder job, whose earliest next sample is
             * SCARA_ENCODER_POLL_MS later. This strict lower bound is necessary,
             * not proof of sufficient margin for transfer/scheduling delays. */
            if (s->joint[i] && c->wiring_confirmed && c->stop_plan_confirmed &&
                c->joint[i].feedback_timeout_ms > SCARA_ENCODER_POLL_MS)
                (void)qdd_configure(s->joint[i], &c->joint[i]);
        }
        as5048a_init(&s->encoder[i], &hspi2, GPIOC, cs[i]);
        if (c->encoder[i].valid)
            (void)as5048a_configure(&s->encoder[i], &c->encoder[i]);
    }
    s->ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    if (c->wiring_confirmed && c->stop_plan_confirmed) {
        if (c->z.valid)
            (void)end_effector_configure(s->ef, &c->z);
        if (c->magnet_confirmed)
            (void)end_effector_configure_magnet(s->ef, true, c->magnet_active);
    }
    sequence_ops_t ops = {seq_preflight, seq_z,      seq_xy,  seq_status,
                          seq_clearance, seq_magnet, seq_stop};
    sequence_init(&s->sequence, &c->sequence, &ops, s);
}
void scara_tick(Scara_t *s, uint32_t now) {
    /* Control service is independent of display and sensor transfer scheduling. */
    for (unsigned i = 0; i < 2; ++i)
        if (s->joint[i] && (s->selected & (COMPONENT_QDD0 << i)))
            qdd_tick(s->joint[i], now);
    if (s->ef && (s->selected & COMPONENT_Z))
        (void)end_effector_tick(s->ef, now);
    /* At most one sensor/driver SPI job per iteration. All bus users run in this
     * main context, never IRQ context. OLED adds at most one bounded tile row. */
    for (unsigned checked = 0; checked < 3; ++checked) {
        unsigned slot = s->spi_slot;
        s->spi_slot = (slot + 1U) % 3U;
        if (slot < 2 && (s->selected & (COMPONENT_ENCODER0 << slot))) {
            if (s->encoder_attempted[slot] &&
                (uint32_t)(now - s->last_encoder_attempt_ms[slot]) < SCARA_ENCODER_POLL_MS)
                continue;
            (void)as5048a_sample(&s->encoder[slot], now);
            uint32_t completed = HAL_GetTick();
            /* Rate-limit failures too; distinct completed samples are required
             * for output velocity and cannot be replaced in the same tick. */
            s->encoder_attempted[slot] = true;
            s->last_encoder_attempt_ms[slot] = completed;
            if (s->encoder[slot].valid)
                s->encoder[slot].sample_ms = completed;
            if (s->joint[slot])
                qdd_set_output_feedback(s->joint[slot], s->encoder[slot].joint_rev * TAU, completed,
                                        s->encoder[slot].mapped_valid);
            break;
        } else if (slot == 2 && s->ef && (s->selected & COMPONENT_Z)) {
            if (s->ef->driver_ready &&
                (uint32_t)(now - s->ef->last_driver_check_ms) >= EF_DRIVER_POLL_MS) {
                (void)end_effector_service_driver(s->ef, now);
                break;
            }
            if (!s->ef->driver_ready && (uint32_t)(now - s->last_z_probe_ms) >= 100U) {
                s->last_z_probe_ms = now;
                s->probe_result = end_effector_probe(s->ef);
                break;
            }
        }
    }
}
bool scara_clearance(Scara_t *s, float h) {
    /* The estimated height must actually reach clearance; never round a short
     * pulse move upward into success. Independent physical verification required. */
    return s->ef && s->ef->configured && s->ef->driver_ready && s->ef->position_valid && s->ef->phase == EF_IDLE &&
           s->ef->result == MOTION_OK && isfinite(h) &&
           (uint32_t)(HAL_GetTick() - s->ef->last_driver_check_ms) <= EF_DRIVER_MAX_AGE_MS &&
           ef_steps_reach_height(&s->ef->config, s->ef->position_steps, h);
}
motion_result_t scara_status(Scara_t *s, uint32_t now) {
    if (s->fault != MOTION_OK)
        return s->fault;
    bool busy = false;
    for (unsigned i = 0; i < 2; ++i) {
        motion_result_t r = qdd_status(s->joint[i], now);
        if (r == MOTION_BUSY)
            busy = true;
        else if (r != MOTION_OK)
            return r;
    }
    if (!s->ef)
        return MOTION_NOT_CONFIGURED;
    motion_result_t r = s->ef->result;
    if (r == MOTION_BUSY)
        busy = true;
    else if (r != MOTION_OK)
        return r;
    return busy ? MOTION_BUSY : MOTION_OK;
}
motion_result_t scara_move_xy(Scara_t *s, float a, float b, uint32_t now) {
    if (s->fault != MOTION_OK)
        return s->fault;
    if (!s->config.sequence.confirmed || !scara_clearance(s, s->config.sequence.clearance_mm))
        return MOTION_UNHOMED;
    const uint32_t required =
        COMPONENT_QDD0 | COMPONENT_QDD1 | COMPONENT_Z | COMPONENT_ENCODER0 | COMPONENT_ENCODER1;
    if ((s->selected & required) != required)
        return MOTION_NOT_CONFIGURED;
    motion_result_t r = qdd_preflight(s->joint[0], a, now);
    if (r != MOTION_OK)
        return r;
    r = qdd_preflight(s->joint[1], b, now);
    if (r != MOTION_OK)
        return r;
    r = qdd_start(s->joint[0], a, now);
    if (r != MOTION_OK) {
        scara_stop(s, r);
        return r;
    }
    r = qdd_start(s->joint[1], b, now);
    if (r != MOTION_OK)
        scara_stop(s, r); /* First joint may already have accepted. */
    return r;
}
void scara_stop(Scara_t *s, motion_result_t reason) {
    s->fault = reason == MOTION_OK || reason == MOTION_BUSY ? MOTION_DEVICE_FAULT : reason;
    for (unsigned i = 0; i < 2; ++i)
        if (s->joint[i] && (s->joint[i]->holding || s->joint[i]->is_busy || s->joint[i]->stop_required))
            (void)qdd_stop(s->joint[i], HAL_GetTick());
    if (s->ef && (s->ef->enabled || s->ef->phase != EF_IDLE))
        (void)end_effector_stop(s->ef, s->fault);
    if (sequence_active(&s->sequence)) {
        s->sequence.stage = SEQ_FAULT;
        s->sequence.result = s->fault;
    }
    /* Never drop the magnet or remove loaded Z holding current implicitly. */
}
motion_result_t scara_recover(Scara_t *s, uint32_t now) {
    for (unsigned i = 0; i < 2; ++i)
        if (s->joint[i] && (s->selected & (COMPONENT_QDD0 << i))) {
            motion_result_t r = qdd_recover(s->joint[i], now);
            if (r != MOTION_OK)
                return r;
        }
    if (s->ef && s->ef->configured && (s->selected & COMPONENT_Z)) {
        motion_result_t r = end_effector_recover(s->ef);
        if (r != MOTION_OK)
            return r;
    }
    s->sequence.stage = SEQ_IDLE;
    s->sequence.result = MOTION_OK;
    s->fault = MOTION_OK;
    return MOTION_OK;
}
motion_result_t scara_reference(Scara_t *s, unsigned i, uint32_t now) {
    if (i > 1 || !s->joint[i])
        return MOTION_NOT_CONFIGURED;
    if (s->fault != MOTION_OK)
        return s->fault;
    QDDJoint_t *j = s->joint[i];
    if (j->holding || j->is_busy || j->stop_pending || j->stop_required)
        return MOTION_BUSY;
    const uint32_t required = (COMPONENT_QDD0 | COMPONENT_ENCODER0) << i;
    if ((s->selected & required) != required || !s->encoder[i].mapped_valid)
        return MOTION_UNHOMED;
    if ((uint32_t)(now - s->encoder[i].sample_ms) > 20)
        return MOTION_STALE;
    if (!j->configured)
        return MOTION_NOT_CONFIGURED;
    if (j->fault != MOTION_OK)
        return j->fault;
    if (!j->seen_feedback || qdd_feedback_age(j, now) >= j->config.feedback_timeout_ms)
        return MOTION_STALE;
    if (j->motor->result.fault || j->motor->result.mode != MOTEUS_MODE_STOPPED)
        return MOTION_DEVICE_FAULT;
    if (!isfinite(j->output_velocity_rad_s) ||
        fabsf(j->output_velocity_rad_s) > j->config.velocity_tolerance_rad_s)
        return MOTION_BUSY;
    qdd_set_reference_valid(j, true);
    motion_result_t r = qdd_status(j, now);
    if (r != MOTION_OK)
        qdd_set_reference_valid(j, false);
    return r;
}
