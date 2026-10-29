#include "rotation_axis.h"
#include <math.h>

#define ROTATION_POSITION_LIMIT INT64_C(9007199254740991)
static bool bounds(const rotation_config_t *c, double *lo, double *hi) {
    if (!c || !c->homing_valid || !isfinite(c->steps_per_degree) || c->steps_per_degree <= 0 || !isfinite(c->min_deg) ||
        !isfinite(c->max_deg) || c->min_deg >= c->max_deg || !isfinite(c->home_deg) || c->home_deg < c->min_deg ||
        c->home_deg > c->max_deg)
        return false;
    *lo = ((double)c->min_deg - c->home_deg) * c->steps_per_degree;
    *hi = ((double)c->max_deg - c->home_deg) * c->steps_per_degree;
    return isfinite(*lo) && isfinite(*hi) && *lo >= -(double)ROTATION_POSITION_LIMIT &&
           *hi <= (double)ROTATION_POSITION_LIMIT;
}
bool rotation_position_config_valid(const rotation_config_t *c) {
    double lo, hi;
    return bounds(c, &lo, &hi);
}
static bool position_valid(const rotation_config_t *c, int64_t steps) {
    double lo, hi;
    return steps >= -ROTATION_POSITION_LIMIT && steps <= ROTATION_POSITION_LIMIT && bounds(c, &lo, &hi) &&
           (double)steps >= lo && (double)steps <= hi;
}
double rotation_angle_from_steps(const rotation_config_t *c, int64_t steps) {
    return position_valid(c, steps) ? (double)c->home_deg + (double)steps / c->steps_per_degree : NAN;
}
motion_result_t rotation_plan(const rotation_config_t *c, int64_t from, float target, rotation_plan_t *plan) {
    if (!plan || !isfinite(target) || !position_valid(c, from) || target < c->min_deg || target > c->max_deg ||
        !c->timer_tick_hz || !c->pulse_hz || c->pulse_hz > ROTATION_MAX_PULSE_HZ ||
        c->pulse_hz > c->timer_tick_hz / 2 || !c->move_timeout_ms)
        return MOTION_INVALID;
    double requested = ((double)target - c->home_deg) * c->steps_per_degree;
    double delta = requested - (double)from;
    if (!isfinite(delta) || fabs(delta) > ROTATION_MAX_PULSES)
        return MOTION_INVALID;
    /* Absolute grid quantization makes repeated half-step commands stable. */
    double rounded = round(requested);
    if (rounded < -(double)ROTATION_POSITION_LIMIT || rounded > (double)ROTATION_POSITION_LIMIT)
        return MOTION_INVALID;
    int64_t next = (int64_t)rounded, change = next - from;
    if (change < -(int64_t)ROTATION_MAX_PULSES || change > ROTATION_MAX_PULSES || !position_valid(c, next))
        return MOTION_INVALID;
    uint32_t count = (uint32_t)(change > 0 ? change : -change);
    uint32_t ticks = c->timer_tick_hz / c->pulse_hz + (c->timer_tick_hz % c->pulse_hz != 0);
    if (ticks < 2 || ticks > 65536)
        return MOTION_INVALID;
    /* Necessary minimum duration only. Interrupt latency extends each low
     * interval and may still cause a runtime timeout, never extra pulses. */
    if ((double)count * ticks * 1000.0 / c->timer_tick_hz + 2.0 >= c->move_timeout_ms)
        return MOTION_INVALID;
    *plan = (rotation_plan_t){.target_steps = next,
                              .pulses = count,
                              .positive = change > 0,
                              .achieved_deg = rotation_angle_from_steps(c, next)};
    return MOTION_OK;
}
