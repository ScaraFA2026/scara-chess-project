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
    return s && ((s->stage > SEQ_IDLE && s->stage < SEQ_COMPLETE) ||
                 s->stage == SEQ_PICK_ROTATION || s->stage == SEQ_PLACE_ROTATION);
}
void sequence_abort(scara_sequence_t *s, motion_result_t reason) {
    if (!s) return;
    if (s->stage == SEQ_FAULT && s->result != MOTION_OK && s->result != MOTION_BUSY &&
        s->result != MOTION_CANCELLED)
        reason = s->result;
    s->stage = SEQ_FAULT;
    s->result = reason == MOTION_OK || reason == MOTION_BUSY ? MOTION_DEVICE_FAULT : reason;
    if (s->ops.stop) s->ops.stop(s->user, s->result);
}
static motion_result_t start(scara_sequence_t *s, const float t[6], bool oriented,
                             float pickup_deg, float place_deg, uint32_t now) {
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
    if (oriented && (!s->ops.rotation_preflight || !s->ops.move_rotation))
        return MOTION_NOT_CONFIGURED;
    if (oriented && (!isfinite(pickup_deg) || !isfinite(place_deg)))
        return MOTION_INVALID;
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(t[i]))
            return MOTION_INVALID;
    if (t[2] >= s->config.clearance_mm || t[5] >= s->config.clearance_mm)
        return MOTION_INVALID;
    motion_result_t r = s->ops.preflight(s->user, t, s->config.clearance_mm);
    if (r != MOTION_OK)
        return r;
    if (oriented) {
        r = s->ops.rotation_preflight(s->user, pickup_deg, place_deg);
        if (r != MOTION_OK)
            return r;
    }
    memcpy(s->target, t, sizeof(s->target));
    s->oriented = oriented;
    s->pickup_deg = pickup_deg;
    s->place_deg = place_deg;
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
motion_result_t sequence_start(scara_sequence_t *s, const float t[6], uint32_t now) {
    return start(s, t, false, 0, 0, now);
}
motion_result_t sequence_start_oriented(scara_sequence_t *s, const float t[6],
                                       float pickup_deg, float place_deg, uint32_t now) {
    return start(s, t, true, pickup_deg, place_deg, now);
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
    case SEQ_PICK_ROTATION:
    case SEQ_PLACE_ROTATION:
        if (!s->ops.clearance(s->user, s->config.clearance_mm)) {
            r = MOTION_UNHOMED;
            break;
        }
        if (s->oriented && (s->stage == SEQ_INITIAL_LIFT || s->stage == SEQ_CLEARANCE_LIFT)) {
            bool pickup = s->stage == SEQ_INITIAL_LIFT;
            r = s->ops.move_rotation(s->user, pickup ? s->pickup_deg : s->place_deg);
            next = pickup ? SEQ_PICK_ROTATION : SEQ_PLACE_ROTATION;
        } else if (s->stage == SEQ_INITIAL_LIFT || s->stage == SEQ_PICK_ROTATION) {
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
