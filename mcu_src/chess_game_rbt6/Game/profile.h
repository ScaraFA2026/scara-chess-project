#ifndef ARM_PROFILE_H
#define ARM_PROFILE_H
#include <math.h>
#include "motion_config.h"
typedef struct { float distance, accel_time, cruise_time, duration; } MotionProfile;
/* One shared scalar trajectory synchronizes both joints and the wrist. */
static inline MotionProfile motion_profile(float d0, float d1)
{
    MotionProfile p = {.distance=fmaxf(fabsf(d0), fabsf(d1))};
    if (p.distance == 0.0f) return p;
    p.accel_time = fminf(ARM_SPEED_REV_S / ARM_ACCEL_REV_S2,
                        sqrtf(p.distance / ARM_ACCEL_REV_S2));
    float peak = ARM_ACCEL_REV_S2 * p.accel_time;
    p.cruise_time = fmaxf(0.0f, p.distance / peak - p.accel_time);
    p.duration = 2.0f * p.accel_time + p.cruise_time;
    return p;
}
static inline float motion_progress(MotionProfile p, float t, float *rate)
{
    *rate = 0.0f;
    if (p.distance == 0.0f || t >= p.duration) return 1.0f;
    if (t <= 0.0f) return 0.0f;
    float a = ARM_ACCEL_REV_S2, peak = a * p.accel_time;
    if (t < p.accel_time) {
        *rate = a * t / p.distance;
        return 0.5f * a * t * t / p.distance;
    }
    if (t < p.accel_time + p.cruise_time) {
        *rate = peak / p.distance;
        return (0.5f * a * p.accel_time * p.accel_time +
                peak * (t - p.accel_time)) / p.distance;
    }
    float remaining = p.duration - t;
    *rate = a * remaining / p.distance;
    return 1.0f - 0.5f * a * remaining * remaining / p.distance;
}
#endif
