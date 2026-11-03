#include "arm_tests.h"
#if ARM_TEST_MODE
#include "arm_qdd.h"
#include "moteus.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

#define REPLY_TIMEOUT_MS 100U
#define POSITION_TOLERANCE_REV 0.01f
#define VELOCITY_TOLERANCE_REV_S 0.01f
#define SETTLED_REPLIES 5U

typedef enum { QDD_IDLE, QDD_STOPPING, QDD_HOLDING, QDD_FAILED } QddStage;
typedef struct {
    moteus_motor_t *motor;
    float origin;
    float target;
    float last_position;
    uint32_t sent_at;
    uint32_t sent_epoch;
    uint8_t stop_attempts;
    uint8_t settled;
    bool captured;
    bool pending;
} ArmQddJoint;

static const uint8_t joint_ids[2] = {ARM_QDD_J0_ID, ARM_QDD_J1_ID};
static ArmQddJoint joints[2];
static QddStage stage;
static bool initialized;
static uint32_t target_epoch, target_started_at, target_timeout_ms, logged_at;
static bool target_deadline_active;
/* Separate flags avoid read/modify/write races between ISR and foreground when
 * both motors have outstanding requests. Each mailbox is written once per TX. */
static volatile bool awaiting[2], received[2];
static volatile moteus_result_t replies[2];

static HAL_StatusTypeDef send_frame(moteus_motor_t *motor, moteus_can_frame_t *frame)
{
    static const uint8_t lengths[] = {8, 12, 16, 20, 24, 32, 48, 64};
    for (unsigned i = 0; i < sizeof lengths; ++i) {
        if (frame->len <= lengths[i]) {
            /* The reused transport pads with zero. Supply the FULL DLC length
             * here so its padding cannot become unintended protocol commands. */
            memset(frame->data + frame->len, MOTEUS_OP_NOP, lengths[i] - frame->len);
            frame->len = lengths[i];
            motor->response_received = false;
            return moteus_send_raw(motor, frame);
        }
    }
    return HAL_ERROR;
}

static HAL_StatusTypeDef send_stop(moteus_motor_t *motor)
{
    moteus_can_frame_t frame;
    if (moteus_build_stop_frame(&frame, motor->id, &motor->query_res) < 0) return HAL_ERROR;
    return send_frame(motor, &frame);
}

static HAL_StatusTypeDef send_position(ArmQddJoint *joint)
{
    moteus_position_cmd_t command = MOTEUS_POSITION_CMD_DEFAULT;
    command.position = joint->target;
    command.velocity = 0;
    command.max_torque = ARM_QDD_TORQUE_NM;
    command.velocity_limit = ARM_QDD_SPEED_REV_S;
    command.accel_limit = ARM_QDD_ACCEL_REV_S2;
    command.watchdog_timeout = 0.2f;
    moteus_can_frame_t frame;
    int length = moteus_build_position_frame(&frame, joint->motor->id, &command,
                                             &joint->motor->cmd_res, &joint->motor->query_res);
    /* Preserve the tested PCB adapter: the existing serializer omits these
     * registers, and mode writes RESET command fields, so limits go AFTER mode. */
    if (length < 3 || length > 50) return HAL_ERROR;
    memmove(frame.data + 17, frame.data + 3, (size_t)length - 3);
    frame.data[3] = MOTEUS_OP_WRITE_FLOAT(3);
    frame.data[4] = MOTEUS_REG_WATCHDOG_TIMEOUT;
    moteus_encode_value(command.watchdog_timeout, 1, MOTEUS_RES_FLOAT, frame.data + 5);
    moteus_encode_value(command.velocity_limit, 1, MOTEUS_RES_FLOAT, frame.data + 9);
    moteus_encode_value(command.accel_limit, 1, MOTEUS_RES_FLOAT, frame.data + 13);
    frame.len = (uint8_t)(length + 14);
    return send_frame(joint->motor, &frame);
}

void arm_qdd_stop(void)
{
    if (stage != QDD_FAILED) stage = QDD_IDLE;
    target_deadline_active = false;
    for (unsigned i = 0; i < 2; ++i) {
        awaiting[i] = false;
        received[i] = false;
        joints[i].pending = false;
        joints[i].settled = 0;
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (joints[i].motor != NULL) (void)send_stop(joints[i].motor);
    }
}

static void fail(unsigned id, const char *reason)
{
    stage = QDD_FAILED;
    arm_qdd_stop();
    printf("ARM QDD ID %u FAIL: %s. Both STOPs requested; reset to retry.\r\n", id, reason);
}

/* Cruise time plus acceleration/deceleration allowance and five seconds to
 * settle. Invalid/extreme configurations are rejected rather than wrapping. */
static bool movement_timeout(float distance, uint32_t *milliseconds)
{
    float seconds = distance / ARM_QDD_SPEED_REV_S +
                    2.0f * ARM_QDD_SPEED_REV_S / ARM_QDD_ACCEL_REV_S2 + 5.0f;
    if (!isfinite(seconds) || seconds <= 0 || seconds > 600.0f) return false;
    *milliseconds = (uint32_t)ceilf(seconds * 1000.0f);
    return true;
}

bool arm_qdd_init(void)
{
    initialized = false;
    stage = QDD_IDLE;
    memset(joints, 0, sizeof joints);
    for (unsigned i = 0; i < 2; ++i) awaiting[i] = received[i] = false;
    uint32_t maximum_timeout;
    if (!isfinite(ARM_QDD_SPEED_REV_S) || ARM_QDD_SPEED_REV_S <= 0 ||
        !isfinite(ARM_QDD_ACCEL_REV_S2) || ARM_QDD_ACCEL_REV_S2 <= 0 ||
        !isfinite(ARM_QDD_TORQUE_NM) || ARM_QDD_TORQUE_NM <= 0 ||
        !isfinite(ARM_QDD_MAX_RELATIVE_REV) || ARM_QDD_MAX_RELATIVE_REV <= 0 ||
        !movement_timeout(2.0f * ARM_QDD_MAX_RELATIVE_REV, &maximum_timeout)) {
        fail(0, "invalid motion configuration");
        return false;
    }
    if (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 23, 0) != HAL_OK ||
        HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) != HAL_OK ||
        moteus_can_init(&hfdcan1) != HAL_OK) {
        fail(0, "CAN initialization");
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        moteus_motor_t *motor = moteus_init(&hfdcan1, joint_ids[i]);
        joints[i].motor = motor;
        if (motor == NULL) {
            fail(joint_ids[i], "motor allocation");
            return false;
        }
        motor->timeout_ms = REPLY_TIMEOUT_MS;
        moteus_set_auto_recover(motor, false);
        moteus_query_resolution_t query = MOTEUS_QUERY_RESOLUTION_DEFAULT;
        moteus_set_query_resolution(motor, &query);
        moteus_position_resolution_t format = MOTEUS_POSITION_RESOLUTION_DEFAULT;
        format.watchdog_timeout = format.velocity_limit = format.accel_limit = MOTEUS_RES_FLOAT;
        moteus_set_command_resolution(motor, &format);
    }
    initialized = true;
    return true;
}

bool arm_qdd_begin(void)
{
    if (!initialized || stage == QDD_FAILED || stage == QDD_STOPPING) return false;
    /* Repeated button cycles reuse the original pose after returning home.
     * Do not replace a live hold with STOP or discard an outstanding reply. */
    if (stage == QDD_HOLDING) {
        return arm_qdd_settled() && joints[0].target == joints[0].origin &&
               joints[1].target == joints[1].origin;
    }
    for (unsigned i = 0; i < 2; ++i) {
        joints[i].captured = false;
        joints[i].settled = joints[i].stop_attempts = 0;
        awaiting[i] = received[i] = false;
    }
    stage = QDD_STOPPING;
    target_deadline_active = false;
    ++target_epoch;
    return true;
}

bool arm_qdd_ready(void) { return stage == QDD_HOLDING; }
bool arm_qdd_failed(void) { return stage == QDD_FAILED; }
bool arm_qdd_settled(void)
{
    return stage == QDD_HOLDING && joints[0].settled >= SETTLED_REPLIES &&
           joints[1].settled >= SETTLED_REPLIES;
}

bool arm_qdd_move_relative(float j0_rev, float j1_rev)
{
    if (stage != QDD_HOLDING || !isfinite(j0_rev) || !isfinite(j1_rev) ||
        fabsf(j0_rev) > ARM_QDD_MAX_RELATIVE_REV || fabsf(j1_rev) > ARM_QDD_MAX_RELATIVE_REV)
        return false;
    float targets[] = {joints[0].origin + j0_rev, joints[1].origin + j1_rev};
    float distance = fmaxf(fabsf(targets[0] - joints[0].last_position),
                           fabsf(targets[1] - joints[1].last_position));
    uint32_t deadline;
    if (!isfinite(targets[0]) || !isfinite(targets[1]) || !movement_timeout(distance, &deadline))
        return false;
    ++target_epoch;
    for (unsigned i = 0; i < 2; ++i) {
        joints[i].target = targets[i];
        joints[i].settled = 0;
    }
    target_started_at = HAL_GetTick();
    target_timeout_ms = deadline;
    target_deadline_active = true;
    return true;
}

static void accept_feedback(unsigned i, const moteus_result_t *result)
{
    ArmQddJoint *joint = &joints[i];
    if (result->fault != 0 || result->mode == MOTEUS_MODE_FAULT || result->mode == MOTEUS_MODE_TIMEOUT) {
        fail(joint_ids[i], "controller fault or watchdog timeout");
        return;
    }
    joint->last_position = result->position;
    if (stage == QDD_STOPPING) {
        if (result->mode != MOTEUS_MODE_STOPPED) {
            printf("ARM QDD ID %u STOP confirmation %u/3: mode=%u\r\n",
                   joint_ids[i], ++joint->stop_attempts, result->mode);
            if (joint->stop_attempts >= 3) fail(joint_ids[i], "STOP not acknowledged");
            return;
        }
        joint->origin = joint->target = result->position;
        joint->captured = true;
        printf("ARM QDD ID %u starting position captured.\r\n", joint_ids[i]);
        return;
    }
    if (fabsf(result->position - joint->origin) > ARM_QDD_MAX_RELATIVE_REV + 0.02f) {
        fail(joint_ids[i], "feedback outside relative travel interval");
        return;
    }
    /* A response to the preceding target can still arrive after the FSM changes
     * targets. It remains useful for fault checks but cannot settle a new move. */
    if (joint->sent_epoch != target_epoch) return;
    bool settled = result->mode == MOTEUS_MODE_POSITION &&
                   fabsf(result->position - joint->target) <= POSITION_TOLERANCE_REV &&
                   fabsf(result->velocity) <= VELOCITY_TOLERANCE_REV_S;
    if (!settled) {
        joint->settled = 0;
        /* Keep monitoring a hold after first arrival; a lost position mode or
         * sustained drift must not leave the foreground waiting indefinitely. */
        if (!target_deadline_active) {
            if (!movement_timeout(fabsf(joint->target - result->position), &target_timeout_ms)) {
                fail(joint_ids[i], "hold deadline configuration");
                return;
            }
            target_started_at = HAL_GetTick();
            target_deadline_active = true;
        }
    }
    else if (joint->settled < SETTLED_REPLIES) ++joint->settled;
}

void arm_qdd_run(void)
{
    if (stage != QDD_STOPPING && stage != QDD_HOLDING) return;
    uint32_t now = HAL_GetTick();
    /* Consume both replies before sending the next pair. ISR publication is
     * final, and awaiting=false prevents another write while this is copied. */
    for (unsigned i = 0; i < 2; ++i) {
        ArmQddJoint *joint = &joints[i];
        if (!joint->pending) continue;
        if (!received[i]) {
            if (now - joint->sent_at >= REPLY_TIMEOUT_MS) {
                fail(joint_ids[i], "feedback timeout");
                return;
            }
            continue;
        }
        moteus_result_t reply = replies[i];
        received[i] = false;
        joint->pending = false;
        accept_feedback(i, &reply);
        if (stage == QDD_FAILED) return;
    }
    if (stage == QDD_STOPPING && joints[0].captured && joints[1].captured) {
        stage = QDD_HOLDING;
        if (!arm_qdd_move_relative(0, 0)) {
            fail(0, "initial hold configuration");
            return;
        }
    }
    /* Feedback handling (and serial output) can advance HAL time before a new
     * target/hold deadline is installed. An older 'now' would underflow here. */
    now = HAL_GetTick();
    if (stage == QDD_HOLDING && target_deadline_active) {
        if (arm_qdd_settled()) target_deadline_active = false;
        else if (now - target_started_at > target_timeout_ms) {
            fail(0, "movement timeout");
            return;
        }
    }
    /* Both motors are commanded each iteration (subject to their reply), rather
     * than completing one motor's whole movement before starting the other. */
    for (unsigned i = 0; i < 2; ++i) {
        ArmQddJoint *joint = &joints[i];
        if (joint->pending || (stage == QDD_STOPPING && joint->captured)) continue;
        received[i] = false;
        joint->sent_at = now;
        joint->sent_epoch = target_epoch;
        joint->pending = true;
        awaiting[i] = true; /* publish before TX: replies can interrupt TX return */
        HAL_StatusTypeDef status = stage == QDD_STOPPING ? send_stop(joint->motor) : send_position(joint);
        if (status != HAL_OK) {
            fail(joint_ids[i], "transmit");
            return;
        }
    }
    if (stage == QDD_HOLDING && now - logged_at >= 1000) {
        logged_at = now;
        printf("ARM QDD relative feedback: J0=%ld mrev, J1=%ld mrev\r\n",
               (long)((joints[0].last_position - joints[0].origin) * 1000.0f),
               (long)((joints[1].last_position - joints[1].origin) * 1000.0f));
    }
}

/* Only accept the fields and formats requested by our fixed default query.
 * Reject duplicates/missing fields before the reused parser can turn absent
 * mode/fault fields into an apparently valid STOP, or cast nonfinite fields. */
static bool complete_reply(const uint8_t *data, unsigned length)
{
    unsigned mask = 0;
    for (unsigned offset = 0; offset < length;) {
        uint8_t opcode = data[offset++];
        if (opcode == MOTEUS_OP_NOP) continue;
        unsigned count = opcode & 3U;
        if ((opcode & 0xf0U) != 0x20U || count == 0 || offset >= length) return false;
        unsigned address = data[offset++];
        unsigned type = (opcode >> 2) & 3U;
        unsigned bytes = type == 3 ? 4 : 1U << type;
        if (address >= 16 || address + count > 16 || offset + count * bytes > length) return false;
        for (unsigned n = 0; n < count; ++n) {
            unsigned reg = address + n;
            if (!((1U << reg) & 0xe00fU) || (mask & (1U << reg))) return false;
            if ((reg >= 1 && reg <= 3) ? type != 3 : type != 0) return false;
            /* Mode and fault are nonnegative codes. The reused INT8 decoder
             * returns a float before assigning uint8_t, so reject negatives. */
            if ((reg == 0 || reg == 15) && data[offset + n * bytes] > 127) return false;
            mask |= 1U << reg;
        }
        offset += count * bytes;
    }
    return mask == 0xe00fU;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    (void)interrupts;
    static const uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    if (can != &hfdcan1) return;
    /* FIFO0 contains at most three frames; bound interrupt work under traffic. */
    for (unsigned n = 0; n < 3 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &header, data) != HAL_OK) break;
        uint8_t id = moteus_get_source_id(header.Identifier);
        unsigned index = 0;
        while (index < 2 && joint_ids[index] != id) ++index;
        if (header.DataLength >= 16 || index == 2 || !awaiting[index] ||
            moteus_get_dest_id(header.Identifier) != MOTEUS_SOURCE_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME) continue;
        unsigned length = lengths[header.DataLength];
        moteus_result_t result;
        if (!complete_reply(data, length) || moteus_parse_response(data, length, &result) != MOTEUS_OK ||
            !isfinite(result.position) || !isfinite(result.velocity) ||
            !isfinite(result.torque) || !isfinite(result.voltage)) continue;
        awaiting[index] = false;
        moteus_process_rx(&header, data, length);
        replies[index] = result;
        received[index] = true; /* publish only after the entire result is ready */
    }
}
#endif
