#include "motion_config.h"
#if FSM_MODE
#include "scara.h"
#include "motion_config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi3;
extern TIM_HandleTypeDef htim1;

static Scara_t assembly;
static bool initialized;

static QddHomeConfig home_config(unsigned joint)
{
    QddHomeConfig config = {
        .port = joint == 0 ? QDD_J0_LIMIT_PORT : QDD_J1_LIMIT_PORT,
        .pin = joint == 0 ? QDD_J0_LIMIT_PIN : QDD_J1_LIMIT_PIN,
        .active_level = joint == 0 ? QDD_J0_LIMIT_ACTIVE : QDD_J1_LIMIT_ACTIVE,
        .pull = joint == 0 ? QDD_J0_LIMIT_PULL : QDD_J1_LIMIT_PULL,
        .direction = joint == 0 ? QDD_J0_HOME_DIRECTION : QDD_J1_HOME_DIRECTION,
        .speed_rev_s = QDD_HOME_SPEED_REV_S,
        .accel_rev_s2 = QDD_HOME_ACCEL_REV_S2,
        .torque_nm = QDD_HOME_TORQUE_NM,
        .max_travel_rev = QDD_HOME_MAX_TRAVEL_REV,
        .backoff_rev = QDD_HOME_BACKOFF_REV,
        .timeout_ms = QDD_HOME_TIMEOUT_MS,
        .debounce_ms = QDD_HOME_DEBOUNCE_MS,
    };
    return config;
}

Scara_t *scara_init(void)
{
    /* Do not silently redefine startup height or lose a carried piece. */
    if (initialized) return &assembly;
    memset(&assembly, 0, sizeof assembly);
    QddHomeConfig j0_home = home_config(0);
    QddHomeConfig j1_home = home_config(1);
    assembly.j0 = qdd_joint_init(&hfdcan1, QDD_J0_ID, &j0_home, J0_GEAR_RATIO);
    if (!assembly.j0) return NULL;
    assembly.j1 = qdd_joint_init(&hfdcan1, QDD_J1_ID, &j1_home, J1_GEAR_RATIO);
    if (!assembly.j1) {
        qdd_joint_destroy(assembly.j0);
        assembly.j0 = NULL;
        return NULL;
    }
    assembly.ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    if (!assembly.ef) {
        qdd_joint_destroy(assembly.j0);
        qdd_joint_destroy(assembly.j1);
        assembly.j0 = assembly.j1 = NULL;
        return NULL;
    }
    initialized = true;
    return &assembly;
}

bool scara_failed(const Scara_t *s)
{
    return !s || s->halted || qdd_joint_failed(s->j0) ||
           qdd_joint_failed(s->j1) || end_effector_error(s->ef) != EF_OK;
}

bool scara_homed(const Scara_t *s)
{
    return !scara_failed(s) && !s->homing &&
           s->j0->calibrated && s->j1->calibrated;
}

bool scara_joints_settled(const Scara_t *s)
{
    return scara_homed(s) && s->j0->state == QDD_HOLD &&
           s->j1->state == QDD_HOLD && !s->j0->is_busy && !s->j1->is_busy &&
           s->j0->settled >= QDD_SETTLED_REPLIES &&
           s->j1->settled >= QDD_SETTLED_REPLIES;
}

void scara_halt(Scara_t *s)
{
    if (!s || s->halted) return;
    s->halted = true;
    s->homing = false;
    end_effector_halt(s->ef);
    qdd_joint_stop_all();
    s->last_stop_at = HAL_GetTick();
    s->stop_retries = 0;
}

bool scara_home_start(Scara_t *s)
{
    if (scara_failed(s) || s->homing) return false;
    bool ef_busy = end_effector_check_busy(s->ef);
    /* Busy polling performs diagnostics and may have latched a new fault. */
    if (scara_failed(s)) { scara_halt(s); return false; }
    if (ef_busy || !qdd_home_config_valid(s->j0) || !qdd_home_config_valid(s->j1) ||
        QDD_HOME_ORDER > 2 || QDD_J0_ID == QDD_J1_ID)
        return false;
    qdd_joint_stop_all();
    s->homing = true;
    s->home_phase = 0;
    QDDJoint_t *first = QDD_HOME_ORDER == 1 ? s->j1 : s->j0;
    if (!qdd_calibrate(first) ||
        (QDD_HOME_ORDER == 2 && !qdd_calibrate(s->j1))) {
        scara_halt(s);
        return false;
    }
    return true;
}

void scara_run(Scara_t *s)
{
    if (!s) return;
    /* SysTick may already have latched an end-effector deadline fault. Stop
     * both QDDs before allowing another hold/motion command to be refreshed. */
    if (!s->halted && scara_failed(s)) scara_halt(s);
    /* Servicing is not conditional on an actuator being busy. Holding needs
     * watchdog refresh and feedback just as much as active planar movement. */
    qdd_joint_update_all();
    end_effector_run(s->ef);
    if (!s->halted && scara_failed(s)) scara_halt(s);
    if (s->halted) {
        /* Bounded best-effort STOP retries cover transient TX-full failures.
         * The controller watchdog is the independent fallback; this does not
         * claim physical STOP acknowledgement after feedback has failed. */
        uint32_t now = HAL_GetTick();
        if (s->stop_retries < 10U && now - s->last_stop_at >= QDD_REFRESH_MS) {
            qdd_joint_stop_all();
            s->last_stop_at = now;
            ++s->stop_retries;
        }
        return;
    }
    if (!s->homing) return;
    QDDJoint_t *first = QDD_HOME_ORDER == 1 ? s->j1 : s->j0;
    QDDJoint_t *second = QDD_HOME_ORDER == 1 ? s->j0 : s->j1;
    if (QDD_HOME_ORDER != 2 && s->home_phase == 0 && first->calibrated &&
        first->state == QDD_HOLD && first->settled >= QDD_SETTLED_REPLIES) {
        s->home_phase = 1;
        if (!qdd_calibrate(second)) { scara_halt(s); return; }
    }
    if (s->j0->calibrated && s->j1->calibrated &&
        (QDD_HOME_ORDER == 2 || s->home_phase == 1))
        s->homing = false;
}

bool scara_targets_valid(float j0, float j1)
{
    return isfinite(j0) && isfinite(j1) &&
        (QDD_J0_HOME_DIRECTION == -1 || QDD_J0_HOME_DIRECTION == 1) &&
        (QDD_J1_HOME_DIRECTION == -1 || QDD_J1_HOME_DIRECTION == 1) &&
        fabsf(j0) <= QDD_MOVE_MAX_ABS_REV && fabsf(j1) <= QDD_MOVE_MAX_ABS_REV &&
        j0 * QDD_J0_HOME_DIRECTION <= QDD_HOME_ZERO_TOL_REV &&
        j1 * QDD_J1_HOME_DIRECTION <= QDD_HOME_ZERO_TOL_REV;
}

bool scara_move_joints(Scara_t *s, float j0, float j1)
{
    if (!scara_joints_settled(s) || !scara_targets_valid(j0, j1)) return false;
    bool ef_busy = end_effector_check_busy(s->ef);
    if (scara_failed(s)) { scara_halt(s); return false; }
    if (ef_busy || end_effector_height(s->ef) > FSM_CARRY_DEPTH_MM + 0.01f)
        return false;
    if (qdd_send_pos_non_block(s->j0, j0) != HAL_OK ||
        qdd_send_pos_non_block(s->j1, j1) != HAL_OK) {
        scara_halt(s);
        return false;
    }
    return true;
}

bool scara_move_height(Scara_t *s, float depth)
{
    return scara_joints_settled(s) && end_effector_move_to_height(s->ef, depth);
}

bool scara_pickup(Scara_t *s, float depth, float carry, float rotation)
{
    return scara_joints_settled(s) && end_effector_pickup(s->ef, depth, carry, rotation);
}

bool scara_place(Scara_t *s, float depth, float carry)
{
    return scara_joints_settled(s) && end_effector_place(s->ef, depth, carry);
}

bool scara_ef_busy(Scara_t *s)
{
    return s && end_effector_check_busy(s->ef);
}

float scara_height(const Scara_t *s)
{
    return s ? end_effector_height(s->ef) : NAN;
}

#endif
