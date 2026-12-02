#include "main.h"
#include "home_switches.h"
#include "motion.h"
#include "motion_config.h"
#include "profile.h"
#include "protocol.h"
#include "qdd_bus.h"
#include "axes.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
typedef enum {
    DETECT_J0, DETECT_J1, STOP_J0, STOP_J1, HOME_Z, SEEK_J0, SAMPLE_J0, SEEK_J1, SAMPLE_J1,
    TO_PICK, LOWER_PICK, GRIP, LIFT, TO_PLACE, LOWER_PLACE, RELEASE, RAISE_Z,
    RETURN_HOME, FINAL_STOP_J0, FINAL_STOP_J1
} Phase;
static struct {
    ArmState state;
    Phase phase, sent_phase;
    bool probe_only, returning, pending, sent_endpoint, axes_ready;
    uint32_t phase_at, sent_at, move_ms;
    unsigned joint, reply_joint, endpoint_acks, index, count;
    moteus_motor_t *motor[2];
    bool homed[2];
    float zero[2], hold[2], from[2], to[2];
    int32_t wrist_from, wrist_to;
    MotionProfile profile;
    ArmTransfer transfers[2];
} arm;

static void magnet(bool on)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static void fail(ArmState fault)
{
    arm.state = fault;
    arm.pending = false;
    if (arm.axes_ready) axes_stop();
    for (unsigned j=0; j<2; ++j) if (arm.motor[j]) (void)qdd_bus_stop(arm.motor[j]);
    /* Keep the existing magnet state and stepper holding current on a fault. */
}
void arm_abort(void) { fail(ARM_INTERRUPTED); }
static void enter(Phase phase)
{
    arm.phase = phase;
    arm.phase_at = HAL_GetTick();
    arm.pending = false;
    arm.sent_at = arm.phase_at - ARM_CAN_PERIOD_MS;
    arm.joint = phase == DETECT_J1 || phase == STOP_J1 || phase == SEEK_J1 ||
                phase == SAMPLE_J1 || phase == FINAL_STOP_J1;
}
static bool switch_closed(unsigned j)
{
    return HAL_GPIO_ReadPin(j ? J1_HOME_PORT : J0_HOME_PORT,
                            j ? J1_HOME_PIN : J0_HOME_PIN) == GPIO_PIN_RESET;
}
static bool travelling(void)
{
    return arm.phase == TO_PICK || arm.phase == TO_PLACE || arm.phase == RETURN_HOME;
}
static void travel(Phase phase, ArmPose pose, float wrist_deg)
{
    memcpy(arm.from, arm.hold, sizeof arm.from);
    arm.to[0] = arm.zero[0] + pose.j0;
    arm.to[1] = arm.zero[1] + pose.j1;
    arm.wrist_from = axes_tool_steps();
    arm.wrist_to = (int32_t)lroundf(wrist_deg * (ARM_TOOL_PULSES_PER_REV / 360.0f));
    arm.profile = motion_profile(arm.to[0] - arm.from[0], arm.to[1] - arm.from[1]);
    arm.move_ms = (uint32_t)ceilf(arm.profile.duration * 1000.0f);
    arm.endpoint_acks = 0;
    enter(phase);
}
static void depth(Phase phase, float mm)
{
    if (axes_move_z(mm)) enter(phase);
    else fail(ARM_Z_FAULT);
}
static void raise_home(Phase phase)
{
    if (axes_home_z()) enter(phase);
    else fail(ARM_Z_FAULT);
}
bool arm_can_init(void)
{
    /* Standard game frames enter FIFO1; matched moteus replies stay on FIFO0. */
    FDCAN_FilterTypeDef commands = {.IdType=FDCAN_STANDARD_ID, .FilterIndex=0,
        .FilterType=FDCAN_FILTER_RANGE, .FilterConfig=FDCAN_FILTER_TO_RXFIFO1,
        .FilterID1=GAME_COMMAND, .FilterID2=GAME_EVENT_ACK};
    return HAL_FDCAN_ConfigFilter(&hfdcan1, &commands) == HAL_OK &&
           HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 23, 0) == HAL_OK &&
           HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) == HAL_OK &&
           moteus_can_init(&hfdcan1) == HAL_OK;
}
ArmState arm_init(void)
{
    magnet(false);
    int missing = axes_init();
    if (missing) return arm.state = missing == 1 ? ARM_Z_FAULT : ARM_TOOL_FAULT;
    arm.axes_ready = true;
    GPIO_InitTypeDef input = {.Mode=GPIO_MODE_INPUT, .Pull=GPIO_PULLUP};
    input.Pin = J0_HOME_PIN; HAL_GPIO_Init(J0_HOME_PORT, &input);
    input.Pin = J1_HOME_PIN; HAL_GPIO_Init(J1_HOME_PORT, &input);
    for (unsigned j=0; j<2; ++j) {
        moteus_motor_t *m = moteus_init(&hfdcan1, j ? ARM_J1_ID : ARM_J0_ID);
        if (!m) return arm.state = ARM_QDD_FAULT;
        arm.motor[j] = m;
        m->timeout_ms = ARM_CAN_REPLY_MS;
        moteus_set_auto_recover(m, false);
        moteus_query_resolution_t query = MOTEUS_QUERY_RESOLUTION_DEFAULT;
        query.velocity = query.torque = query.voltage = query.temperature = MOTEUS_RES_IGNORE;
        m->query_res = query;
        moteus_position_resolution_t format = MOTEUS_POSITION_RESOLUTION_DEFAULT;
        format.watchdog_timeout = format.velocity_limit = format.accel_limit = MOTEUS_RES_FLOAT;
        moteus_set_command_resolution(m, &format);
    }
    return arm.state = ARM_IDLE;
}
void arm_probe(void)
{
    arm.probe_only = true;
    arm.state = ARM_MOVING;
    enter(DETECT_J0);
}
static bool valid_pose(ArmPose pose)
{
    return isfinite(pose.j0) && fabsf(pose.j0) <= 1.0f && isfinite(pose.j1) &&
           fabsf(pose.j1) <= 1.0f && isfinite(pose.depth) && pose.depth >= 0 && pose.depth <= 200;
}
bool arm_start(const ArmTransfer *transfers, unsigned count)
{
    if ((arm.state != ARM_IDLE && arm.state != ARM_COMPLETE) || count < 1 || count > 2) return false;
    for (unsigned i=0; i<count; ++i) {
        if (!valid_pose(transfers[i].pick) || !valid_pose(transfers[i].place) ||
            !isfinite(transfers[i].rotation) || fabsf(transfers[i].rotation) > 720) return false;
    }
    memcpy(arm.transfers, transfers, count * sizeof *transfers);
    arm.probe_only = false;
    arm.index = 0;
    arm.count = count;
    arm.returning = false;
    arm.state = ARM_MOVING;
    enter(DETECT_J0);
    return true;
}
static void reply(uint32_t now)
{
    unsigned j = arm.reply_joint;
    if (travelling() && arm.sent_phase == arm.phase && arm.sent_endpoint)
        arm.endpoint_acks |= 1U << j;
    switch (arm.phase) {
    case DETECT_J0: enter(DETECT_J1); break;
    case DETECT_J1:
        if (arm.probe_only) arm.state = ARM_IDLE;
        else enter(STOP_J0);
        break;
    case STOP_J0: enter(STOP_J1); break;
    case STOP_J1:
        /* Re-reference every batch, even if someone disturbed the unpowered QDDs at home. */
        arm.homed[0] = arm.homed[1] = false;
        raise_home(HOME_Z);
        break;
    case SAMPLE_J0: case SAMPLE_J1:
        if (j != (unsigned)(arm.phase == SAMPLE_J1) || now-arm.phase_at < ARM_HOME_STOP_MS) break;
        if (!isfinite(arm.motor[j]->result.position)) { fail(ARM_QDD_FAULT); break; }
        arm.zero[j] = arm.hold[j] = arm.motor[j]->result.position;
        arm.homed[j] = true;
        if (j == 0) enter(SEEK_J1);
        else if (arm.returning) enter(FINAL_STOP_J0);
        else travel(TO_PICK, arm.transfers[arm.index].pick, 0);
        break;
    case FINAL_STOP_J0: enter(FINAL_STOP_J1); break;
    case FINAL_STOP_J1: arm.state = ARM_COMPLETE; break;
    default: break;
    }
}
static void advance(uint32_t now)
{
    ArmTransfer *t = &arm.transfers[arm.index];
    uint32_t elapsed = now - arm.phase_at;
    if (axes_home_timeout() || !axes_service()) { fail(ARM_Z_FAULT); return; }
    if (arm.phase == SEEK_J0 || arm.phase == SEEK_J1) {
        unsigned j = arm.phase == SEEK_J1;
        if (switch_closed(j)) enter(j ? SAMPLE_J1 : SAMPLE_J0);
        else if (elapsed >= (j ? ARM_J1_HOME_MS : ARM_J0_HOME_MS)) fail(ARM_QDD_FAULT);
        return;
    }
    if (travelling()) {
        float rate, progress = motion_progress(arm.profile, elapsed * 0.001f, &rate);
        int32_t target = arm.wrist_from + (int32_t)lroundf((arm.wrist_to-arm.wrist_from)*progress);
        if (!axes_tool_target(target)) { fail(ARM_TOOL_FAULT); return; }
        if (elapsed < arm.move_ms + ARM_MOVE_SETTLE_MS || arm.endpoint_acks != 3 || axes_tool_busy()) return;
        memcpy(arm.hold, arm.to, sizeof arm.to);
        if (arm.phase == TO_PICK) depth(LOWER_PICK, t->pick.depth);
        else if (arm.phase == TO_PLACE) depth(LOWER_PLACE, t->place.depth);
        else { arm.returning = true; enter(SEEK_J0); }
        return;
    }
    switch (arm.phase) {
    case HOME_Z:
        if (axes_z_homed() && elapsed >= 500U) enter(SEEK_J0);
        break;
    case LOWER_PICK:
        if (!axes_z_busy()) { magnet(true); enter(GRIP); }
        break;
    case GRIP:
        /* Raise the held piece to calibrated Z zero before crossing occupied squares. */
        if (elapsed >= ARM_MAGNET_DWELL_MS) depth(LIFT, 0.0f);
        break;
    case LIFT:
        if (!axes_z_busy()) travel(TO_PLACE, t->place, t->rotation);
        break;
    case LOWER_PLACE:
        if (!axes_z_busy()) { magnet(false); enter(RELEASE); }
        break;
    case RELEASE:
        if (elapsed >= ARM_MAGNET_DWELL_MS) raise_home(RAISE_Z);
        break;
    case RAISE_Z:
        if (!axes_z_homed() || elapsed < 500U) break;
        if (arm.index+1 < arm.count) {
            ++arm.index;
            travel(TO_PICK, arm.transfers[arm.index].pick, 0);
        } else travel(RETURN_HOME, (ArmPose){0}, 0);
        break;
    default: break;
    }
}
static void send(uint32_t now)
{
    if (arm.phase == SEEK_J0 && switch_closed(0)) enter(SAMPLE_J0);
    if (arm.phase == SEEK_J1 && switch_closed(1)) enter(SAMPLE_J1);
    unsigned j = arm.joint;
    moteus_motor_t *m = arm.motor[j];
    HAL_StatusTypeDef status;
    bool seeking = (arm.phase == SEEK_J0 && j == 0) || (arm.phase == SEEK_J1 && j == 1);
    bool stopping = (arm.phase == SAMPLE_J0 && j == 0) || (arm.phase == SAMPLE_J1 && j == 1) ||
                    arm.phase == STOP_J0 || arm.phase == STOP_J1 ||
                    arm.phase == FINAL_STOP_J0 || arm.phase == FINAL_STOP_J1;
    arm.reply_joint = j;
    arm.sent_phase = arm.phase;
    arm.sent_at = now;
    arm.sent_endpoint = false;
    if (arm.phase == DETECT_J0 || arm.phase == DETECT_J1) status = qdd_bus_query(m);
    else if (seeking || (!stopping && arm.homed[j])) {
        moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
        cmd.position = seeking ? NAN : arm.hold[j];
        cmd.velocity = seeking ? -ARM_SPEED_REV_S : 0;
        if (travelling()) {
            float rate, s = motion_progress(arm.profile, (now-arm.phase_at)*0.001f, &rate);
            cmd.position = arm.from[j] + (arm.to[j]-arm.from[j])*s;
            cmd.velocity = (arm.to[j]-arm.from[j])*rate;
            arm.sent_endpoint = s >= 1;
        }
        cmd.feedforward_torque = ARM_FEEDFORWARD_NM;
        cmd.max_torque = ARM_TORQUE_NM;
        cmd.watchdog_timeout = 0.2f; /* Existing drive-level loss-of-CAN stop, refreshed every 20 ms. */
        cmd.velocity_limit = ARM_SPEED_REV_S;
        cmd.accel_limit = ARM_ACCEL_REV_S2;
        status = qdd_bus_position(m, &cmd);
    } else status = qdd_bus_stop(m);
    if (status != HAL_OK) { fail(ARM_QDD_FAULT); return; }
    arm.joint = 1-j;
    arm.pending = true;
}
ArmState arm_poll(void)
{
    if (arm.state != ARM_MOVING) return arm.state;
    if (qdd_bus_faulted()) {
        fail(ARM_DRIVE_FAULT);
        return arm.state;
    }
    uint32_t now = HAL_GetTick();
    advance(now);
    if (arm.state != ARM_MOVING) return arm.state;
    if (arm.pending) {
        if (moteus_poll(arm.motor[arm.reply_joint])) { arm.pending = false; reply(now); }
        else if (now-arm.sent_at >= ARM_CAN_REPLY_MS) fail(ARM_QDD_FAULT);
    } else if (now-arm.sent_at >= ARM_CAN_PERIOD_MS) send(now);
    return arm.state;
}
void arm_tick(void)
{
    if (arm.axes_ready && arm.state == ARM_MOVING) axes_tick();
}
