#include "end_effector.h"
#include <math.h>

/* Canonical integers convert exactly to double. Coordinate scaling remains
 * double arithmetic; this bound does not claim exact real-valued geometry. */
#define POSITION_STEP_LIMIT INT64_C(9007199254740991)

static bool step_bounds(const ef_config_t *c, double *minimum, double *maximum) {
    if (!c || !c->homing_valid || !isfinite(c->steps_per_mm) || c->steps_per_mm <= 0 ||
        !isfinite(c->min_mm) || !isfinite(c->max_mm) || c->min_mm >= c->max_mm ||
        !isfinite(c->home_mm) || c->home_mm < c->min_mm || c->home_mm > c->max_mm)
        return false;
    *minimum = ((double)c->min_mm - c->home_mm) * c->steps_per_mm;
    *maximum = ((double)c->max_mm - c->home_mm) * c->steps_per_mm;
    return isfinite(*minimum) && isfinite(*maximum) &&
           *minimum >= -(double)POSITION_STEP_LIMIT && *maximum <= (double)POSITION_STEP_LIMIT;
}
bool ef_position_config_valid(const ef_config_t *c) {
    double minimum, maximum;
    return step_bounds(c, &minimum, &maximum);
}
static bool step_position_valid(const ef_config_t *c, int64_t steps) {
    double minimum, maximum;
    return steps >= -POSITION_STEP_LIMIT && steps <= POSITION_STEP_LIMIT &&
           step_bounds(c, &minimum, &maximum) && (double)steps >= minimum && (double)steps <= maximum;
}
double ef_height_from_steps(const ef_config_t *c, int64_t steps) {
    if (!step_position_valid(c, steps)) return NAN;
    return (double)c->home_mm + (double)steps / c->steps_per_mm;
}
bool ef_steps_reach_height(const ef_config_t *c, int64_t steps, float height) {
    if (!isfinite(height) || !step_position_valid(c, steps)) return false;
    /* Compare in pulse space, before height rounds for telemetry. */
    return (double)steps >= ((double)height - c->home_mm) * c->steps_per_mm;
}
motion_result_t ef_plan_z(const ef_config_t *c, int64_t from, float target, ef_z_plan_t *plan) {
    if (!plan || !isfinite(target) || !step_position_valid(c, from) ||
        target < c->min_mm || target > c->max_mm || !c->timer_tick_hz || !c->pulse_hz ||
        c->pulse_hz > c->timer_tick_hz / 2 || !c->move_timeout_ms)
        return MOTION_INVALID;
    const double requested = ((double)target - c->home_mm) * c->steps_per_mm;
    const double delta = requested - (double)from;
    /* Limit the unrounded distance as before. All narrowing conversions below
     * have explicit finite/range proofs, and the signed sum cannot overflow. */
    if (!isfinite(delta) || fabs(delta) > 65536.0) return MOTION_INVALID;
    /* Quantize the absolute target on the home grid once. A repeated half-step
     * target must not alternate between adjacent steps as direction changes.
     * round() chooses ties away from home without adding 0.5 near 2^53. */
    const double rounded = round(requested);
    if (rounded < -(double)POSITION_STEP_LIMIT || rounded > (double)POSITION_STEP_LIMIT)
        return MOTION_INVALID;
    const int64_t next = (int64_t)rounded;
    const int64_t change = next - from; /* Bounded by twice POSITION_STEP_LIMIT. */
    if (change < -65536 || change > 65536) return MOTION_INVALID;
    const bool positive = change > 0;
    const uint32_t pulses = (uint32_t)(positive ? change : -change);
    if (!step_position_valid(c, next)) return MOTION_INVALID;
    const uint32_t period = c->timer_tick_hz / c->pulse_hz;
    if (period < 2 || period > 65536) return MOTION_INVALID;
    const double duration = (double)pulses * period * 1000.0 / c->timer_tick_hz;
    if (duration + 2.0 >= c->move_timeout_ms) return MOTION_INVALID;
    *plan = (ef_z_plan_t){.target_steps = next, .pulses = pulses, .positive = positive,
                         .achieved_mm = (double)c->home_mm + (double)next / c->steps_per_mm};
    return MOTION_OK;
}
