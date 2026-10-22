#include "scara_fsm.h"
#include <math.h>
#include <string.h>
void sequence_init(scara_sequence_t *s, const sequence_config_t *c, const sequence_ops_t *o,
                   void *u) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    if (c) s->config = *c;
    if (o) s->ops = *o;
    s->user = u;
}
bool sequence_active(const scara_sequence_t *s) {
    return s && s->stage > SEQ_IDLE && s->stage < SEQ_COMPLETE;
}
void sequence_abort(scara_sequence_t *s, motion_result_t reason) {
    if (!s) return;
    s->stage = SEQ_FAULT;
    s->result = reason == MOTION_OK || reason == MOTION_BUSY ? MOTION_DEVICE_FAULT : reason;
    if (s->ops.stop) s->ops.stop(s->user, s->result);
}
motion_result_t sequence_start(scara_sequence_t *s, const float t[6], uint32_t now) {
    if (!s) return MOTION_INVALID;
    if (sequence_active(s))
        return MOTION_BUSY;
    if (s->stage == SEQ_FAULT)
        return s->result;
    if (!s->config.confirmed || !isfinite(s->config.clearance_mm) || !s->config.pickup_dwell_ms ||
        !s->config.release_dwell_ms || !s->config.timeout_ms ||
        s->config.timeout_ms >= 0x80000000U || s->config.pickup_dwell_ms >= s->config.timeout_ms ||
        s->config.release_dwell_ms >= s->config.timeout_ms ||
        (uint64_t)s->config.pickup_dwell_ms + s->config.release_dwell_ms >= s->config.timeout_ms ||
        !s->ops.preflight || !s->ops.move_z || !s->ops.move_xy || !s->ops.status ||
        !s->ops.clearance || !s->ops.magnet || !s->ops.stop)
        return MOTION_NOT_CONFIGURED;
    if (!t)
        return MOTION_INVALID;
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(t[i]))
            return MOTION_INVALID;
    if (t[2] >= s->config.clearance_mm || t[5] >= s->config.clearance_mm)
        return MOTION_INVALID;
    motion_result_t r = s->ops.preflight(s->user, t, s->config.clearance_mm);
    if (r != MOTION_OK)
        return r;
    memcpy(s->target, t, sizeof(s->target));
    s->started_ms = s->stage_ms = now;
    r = s->ops.move_z(s->user, s->config.clearance_mm);
    if (r != MOTION_OK) {
        sequence_abort(s, r);
        return s->result;
    }
    s->stage = SEQ_INITIAL_LIFT;
    s->result = MOTION_BUSY;
    return MOTION_OK;
}
motion_result_t sequence_tick(scara_sequence_t *s, uint32_t now) {
    if (!s) return MOTION_INVALID;
    if (!sequence_active(s))
        return s->result;
    if ((uint32_t)(now - s->started_ms) >= s->config.timeout_ms) {
        sequence_abort(s, MOTION_TIMEOUT);
        return s->result;
    }
    motion_result_t r = s->ops.status(s->user);
    if (r == MOTION_BUSY)
        return MOTION_BUSY;
    if (r != MOTION_OK) {
        sequence_abort(s, r);
        return s->result;
    }
    sequence_stage_t next = s->stage;
    switch (s->stage) {
    case SEQ_INITIAL_LIFT:
    case SEQ_CLEARANCE_LIFT:
        if (!s->ops.clearance(s->user, s->config.clearance_mm)) {
            r = MOTION_UNHOMED;
            break;
        }
        if (s->stage == SEQ_INITIAL_LIFT) {
            r = s->ops.move_xy(s->user, s->target[0], s->target[1]);
            next = SEQ_APPROACH;
        } else {
            r = s->ops.move_xy(s->user, s->target[3], s->target[4]);
            next = SEQ_TRANSPORT;
        }
        break;
    case SEQ_APPROACH:
        r = s->ops.move_z(s->user, s->target[2]);
        next = SEQ_PICK_DESCENT;
        break;
    case SEQ_PICK_DESCENT:
        r = s->ops.magnet(s->user, true);
        next = SEQ_PICK_DWELL;
        break;
    case SEQ_PICK_DWELL:
        if ((uint32_t)(now - s->stage_ms) < s->config.pickup_dwell_ms)
            return MOTION_BUSY;
        r = s->ops.move_z(s->user, s->config.clearance_mm);
        next = SEQ_CLEARANCE_LIFT;
        break;
    case SEQ_TRANSPORT:
        r = s->ops.move_z(s->user, s->target[5]);
        next = SEQ_PLACE_DESCENT;
        break;
    case SEQ_PLACE_DESCENT:
        r = s->ops.magnet(s->user, false);
        next = SEQ_RELEASE_DWELL;
        break;
    case SEQ_RELEASE_DWELL:
        if ((uint32_t)(now - s->stage_ms) < s->config.release_dwell_ms)
            return MOTION_BUSY;
        r = s->ops.move_z(s->user, s->config.clearance_mm);
        next = SEQ_RETREAT;
        break;
    case SEQ_RETREAT:
        if (!s->ops.clearance(s->user, s->config.clearance_mm)) {
            r = MOTION_UNHOMED;
            break;
        }
        next = SEQ_COMPLETE;
        break;
    default:
        r = MOTION_INVALID;
        break;
    }
    if (r != MOTION_OK) {
        sequence_abort(s, r);
        return s->result;
    }
    s->stage = next;
    s->stage_ms = now;
    s->result = next == SEQ_COMPLETE ? MOTION_OK : MOTION_BUSY;
    return s->result;
}
