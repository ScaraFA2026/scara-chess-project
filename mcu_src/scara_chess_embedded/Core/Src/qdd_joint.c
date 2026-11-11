#include "motion_config.h"
#if !ARM_TEST_MODE && !PCB_TEST_MODE && !END_EFFECTOR_TEST_MODE
#include "qdd_joint.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define JOINT_COUNT 2U
static QDDJoint_t *registered[JOINT_COUNT];

static bool switch_active(const QDDJoint_t *j)
{
    return HAL_GPIO_ReadPin(j->home.port, j->home.pin) == j->home.active_level;
}

static HAL_StatusTypeDef send_frame(QDDJoint_t *j, moteus_can_frame_t *frame)
{
    static const uint8_t sizes[] = {8,12,16,20,24,32,48,64};
    for (unsigned n = 0; n < sizeof sizes; ++n) {
        if (frame->len <= sizes[n]) {
            memset(frame->data + frame->len, MOTEUS_OP_NOP, sizes[n] - frame->len);
            frame->len = sizes[n];
            return moteus_send_raw(j->motor, frame);
        }
    }
    return HAL_ERROR;
}

static bool stop_now(QDDJoint_t *j)
{
    moteus_can_frame_t frame;
    /* An urgent stop has no query: the old in-flight reply must be drained
     * before a fresh STOP acknowledgement is used for settling/zeroing. */
    return moteus_build_stop_frame(&frame, j->motor->id, NULL) >= 0 &&
           send_frame(j, &frame) == HAL_OK;
}

bool qdd_joint_stop(QDDJoint_t *j)
{
    if (!j) return false;
    j->awaiting = j->received = false;
    j->pending = j->is_busy = false;
    if (j->state != QDD_FAILED) j->state = QDD_IDLE;
    return stop_now(j);
}

void qdd_joint_stop_all(void)
{
    for (unsigned i = 0; i < JOINT_COUNT; ++i)
        if (registered[i]) (void)qdd_joint_stop(registered[i]);
}

static void fail(QDDJoint_t *j, const char *reason)
{
    j->state = QDD_FAILED;
    j->calibrated = false;
    qdd_joint_stop_all();
    printf("QDD ID %u FAIL: %s; both STOPs requested. Rehome before moving.\r\n",
           j->motor->id, reason);
}

bool qdd_home_config_valid(const QDDJoint_t *j)
{
    if (!j || !j->home.port || !j->home.pin || !j->gear_ratio) return false;
    const QddHomeConfig *c = &j->home;
    return (c->direction == -1 || c->direction == 1) &&
        (c->active_level == GPIO_PIN_RESET || c->active_level == GPIO_PIN_SET) &&
        isfinite(c->speed_rev_s) && c->speed_rev_s > 0 &&
        isfinite(c->accel_rev_s2) && c->accel_rev_s2 > 0 &&
        isfinite(c->torque_nm) && c->torque_nm > 0 &&
        isfinite(c->max_travel_rev) && c->max_travel_rev > 0 &&
        isfinite(c->backoff_rev) && c->backoff_rev > 0 &&
        c->backoff_rev <= c->max_travel_rev &&
        c->debounce_ms > 0 && c->debounce_ms < c->timeout_ms &&
        c->timeout_ms <= 600000U;
}

QDDJoint_t *qdd_joint_init(FDCAN_HandleTypeDef *can, uint32_t id,
                          const QddHomeConfig *config, uint8_t gear_ratio)
{
    if (!can || !config || !config->port || !config->pin || !gear_ratio || id == 0 || id > 127)
        return NULL;
    unsigned slot = 0;
    for (unsigned i = 0; i < JOINT_COUNT; ++i)
        if (registered[i] && registered[i]->motor->id == id) return NULL;
    while (slot < JOINT_COUNT && registered[slot]) ++slot;
    if (slot == JOINT_COUNT) return NULL;
    QDDJoint_t *j = calloc(1, sizeof *j);
    if (!j) return NULL;
    j->motor = moteus_init(can, (uint8_t)id);
    if (!j->motor) { free(j); return NULL; }
    j->hfdcan = can;
    j->home = *config;
    j->gear_ratio = gear_ratio;
    j->motor->timeout_ms = QDD_REPLY_TIMEOUT_MS;
    moteus_set_auto_recover(j->motor, false);
    moteus_query_resolution_t query = MOTEUS_QUERY_RESOLUTION_DEFAULT;
    moteus_set_query_resolution(j->motor, &query);
    moteus_position_resolution_t format = MOTEUS_POSITION_RESOLUTION_DEFAULT;
    moteus_set_command_resolution(j->motor, &format);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = config->pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = config->pull;
    HAL_GPIO_Init(config->port, &gpio);
    registered[slot] = j;
    return j;
}

bool qdd_calibrate(QDDJoint_t *j)
{
    if (!qdd_home_config_valid(j)) {
        if (j) fail(j, "configure home direction (+1/-1) and bounds first");
        return false;
    }
    (void)qdd_joint_stop(j);
    j->calibrated = j->feedback_valid = false;
    j->is_busy = true;
    j->settled = j->stop_attempts = 0;
    j->state = QDD_HOME_STOP;
    j->started_at = j->sample_since = HAL_GetTick();
    j->switch_sample = switch_active(j);
    ++j->target_epoch;
    printf("QDD ID %u: homing, direction=%d active=%u\r\n",
           j->motor->id, j->home.direction, (unsigned)j->home.active_level);
    return true;
}

static void enter_motion(QDDJoint_t *j, QddState state, float distance)
{
    j->phase_origin_rev = j->feedback.position / j->gear_ratio;
    j->target_rev = j->phase_origin_rev + distance;
    j->state = state;
    j->settled = 0;
    ++j->target_epoch;
}

static void accept_feedback(QDDJoint_t *j, const moteus_result_t *r)
{
    j->feedback = *r;
    j->feedback_valid = true;
    if (r->fault || r->mode == MOTEUS_MODE_FAULT || r->mode == MOTEUS_MODE_TIMEOUT) {
        fail(j, "controller fault/watchdog"); return;
    }
    float position = r->position / j->gear_ratio;
    bool stopped = r->mode == MOTEUS_MODE_STOPPED &&
                   fabsf(r->velocity / j->gear_ratio) <= QDD_HOME_STOP_VEL_REV_S;
    if (j->state == QDD_HOME_BACKOFF || j->state == QDD_HOME_SEEK ||
        j->state == QDD_HOME_RELEASE || j->state == QDD_HOME_LATCH) {
        float bound = (j->state == QDD_HOME_BACKOFF || j->state == QDD_HOME_RELEASE) ?
                      j->home.backoff_rev : j->home.max_travel_rev;
        if (fabsf(position - j->phase_origin_rev) > bound + QDD_HOME_ZERO_TOL_REV) {
            fail(j, "homing travel exceeded"); return;
        }
    }
    /* The urgent STOP may follow an outstanding position request. Such a
     * reply cannot acknowledge STOP, zeroing, or a new target. */
    if (j->sent_state != j->state || j->sent_epoch != j->target_epoch) return;
    uint32_t now = HAL_GetTick();
    bool debounced = now - j->sample_since >= j->home.debounce_ms;
    switch (j->state) {
    case QDD_HOME_STOP:
        if (!stopped) {
            if (++j->stop_attempts >= 3) fail(j, "initial STOP not acknowledged");
            return;
        }
        if (!debounced) return;
        j->home_origin_rev = position;
        enter_motion(j, j->switch_sample ? QDD_HOME_BACKOFF : QDD_HOME_SEEK,
                     j->home.direction * (j->switch_sample ? -j->home.backoff_rev : j->home.max_travel_rev));
        break;
    case QDD_HOME_BACKOFF:
    case QDD_HOME_SEEK:
        if (fabsf(position - j->target_rev) <= QDD_HOME_ZERO_TOL_REV &&
            fabsf(r->velocity / j->gear_ratio) <= QDD_HOME_STOP_VEL_REV_S)
            fail(j, "travel limit reached without switch transition");
        break;
    case QDD_HOME_RELEASE:
        if (!j->switch_sample && debounced && stopped)
            enter_motion(j, QDD_HOME_SEEK, j->home.direction * j->home.max_travel_rev);
        else if (j->switch_sample && debounced && stopped) {
            /* Bounce must not reset the backoff travel allowance. */
            j->state = QDD_HOME_BACKOFF;
            ++j->target_epoch;
        }
        break;
    case QDD_HOME_LATCH:
        if (!j->switch_sample && debounced && stopped) {
            j->state = QDD_HOME_SEEK;
            ++j->target_epoch;
            j->settled = 0;
        } else if (j->switch_sample && debounced && stopped) {
            if (++j->settled >= QDD_SETTLED_REPLIES) {
                j->zero_offset_rev = position;
                j->state = QDD_HOME_ZERO;
            }
        } else j->settled = 0;
        break;
    case QDD_HOME_ZERO:
        /* Discard the write's query result and verify with independent reads. */
        j->state = QDD_HOME_VERIFY;
        j->settled = 0;
        break;
    case QDD_HOME_VERIFY:
        if (!j->switch_sample || !stopped || r->rezero_state != 2 ||
            fabsf(position) > QDD_HOME_ZERO_TOL_REV) {
            fail(j, "output zero verification failed"); return;
        }
        if (++j->settled >= QDD_SETTLED_REPLIES) {
            j->state = QDD_HOLD;
            j->calibrated = true;
            j->is_busy = false;
            j->target_rev = 0;
            j->settled = 0;
            j->started_at = now;
            ++j->target_epoch;
            printf("QDD ID %u: homed; temporary zero applied, old offset=%ld mrev\r\n",
                   j->motor->id, (long)(j->zero_offset_rev * 1000));
        }
        break;
    case QDD_HOLD:
        if (r->rezero_state != 2) { fail(j, "motor lost home reference; rehome required"); return; }
        if (r->mode == MOTEUS_MODE_POSITION &&
            fabsf(position - j->target_rev) <= QDD_POS_TOL_REV &&
            fabsf(r->velocity / j->gear_ratio) <= QDD_VEL_TOL_REV_S) {
            if (j->settled < QDD_SETTLED_REPLIES) ++j->settled;
            if (j->settled >= QDD_SETTLED_REPLIES) j->is_busy = false;
        } else {
            if (!j->is_busy) j->started_at = now;
            j->is_busy = true;
            j->settled = 0;
        }
        break;
    default: break;
    }
}

static bool build_request(QDDJoint_t *j, moteus_can_frame_t *frame)
{
    int size;
    bool moving = j->state == QDD_HOME_BACKOFF || j->state == QDD_HOME_SEEK || j->state == QDD_HOLD;
    if (moving) {
        bool homing = j->state != QDD_HOLD;
        moteus_position_cmd_t cmd = MOTEUS_POSITION_CMD_DEFAULT;
        cmd.position = j->target_rev * j->gear_ratio;
        cmd.velocity = 0;
        cmd.max_torque = homing ? j->home.torque_nm : QDD_MOVE_TORQUE_NM;
        float speed = (homing ? j->home.speed_rev_s : QDD_MOVE_SPEED_REV_S) * j->gear_ratio;
        float accel = (homing ? j->home.accel_rev_s2 : QDD_MOVE_ACCEL_REV_S2) * j->gear_ratio;
        size = moteus_build_position_frame(frame, j->motor->id, &cmd,
                                           &j->motor->cmd_res, &j->motor->query_res);
        if (size < 3 || size > 48) return false;
        /* Reuse the hardware-proven demo ordering: mode first, THEN limits.
         * The existing serializer omits these three fields. */
        memmove(frame->data + 17, frame->data + 3, (size_t)size - 3);
        frame->data[3] = MOTEUS_OP_WRITE_FLOAT(3);
        frame->data[4] = MOTEUS_REG_WATCHDOG_TIMEOUT;
        moteus_encode_value(QDD_WATCHDOG_S, 1, MOTEUS_RES_FLOAT, frame->data + 5);
        moteus_encode_value(speed, 1, MOTEUS_RES_FLOAT, frame->data + 9);
        moteus_encode_value(accel, 1, MOTEUS_RES_FLOAT, frame->data + 13);
        frame->len = (uint8_t)(size + 14);
    } else if (j->state == QDD_HOME_ZERO) {
        size = moteus_build_set_output_exact_frame(frame, j->motor->id, 0, &j->motor->query_res);
        if (size < 0) return false;
    } else if (j->state == QDD_HOME_VERIFY) {
        size = moteus_build_query_frame(frame, j->motor->id, &j->motor->query_res);
        if (size < 0) return false;
    } else {
        size = moteus_build_stop_frame(frame, j->motor->id, &j->motor->query_res);
        if (size < 0) return false;
    }
    if (frame->len > 62) return false;
    /* Home state detects a controller reset even when position happens to be 0. */
    frame->data[frame->len++] = MOTEUS_OP_READ_INT8(1);
    frame->data[frame->len++] = MOTEUS_REG_Q_REZERO_STATE;
    return true;
}

void qdd_joint_update_all(void)
{
    for (unsigned i = 0; i < JOINT_COUNT; ++i) {
        QDDJoint_t *j = registered[i];
        if (!j || j->state == QDD_IDLE || j->state == QDD_FAILED) continue;
        uint32_t now = HAL_GetTick();
        bool sample = switch_active(j);
        if (sample != j->switch_sample) { j->switch_sample = sample; j->sample_since = now; }
        if ((j->state == QDD_HOME_SEEK && sample) || (j->state == QDD_HOME_BACKOFF && !sample)) {
            j->state = sample ? QDD_HOME_LATCH : QDD_HOME_RELEASE;
            j->settled = 0;
            if (!stop_now(j)) { fail(j, "switch STOP transmit failed"); return; }
        }
        if ((j->state == QDD_HOME_ZERO || j->state == QDD_HOME_VERIFY) && !sample) {
            fail(j, "switch released while zeroing"); return;
        }
        if (j->pending) {
            if (!j->received) {
                if (now - j->sent_at >= QDD_REPLY_TIMEOUT_MS) { fail(j, "feedback timeout"); return; }
                continue;
            }
            moteus_result_t reply = j->reply;
            j->received = j->pending = false;
            accept_feedback(j, &reply);
            if (j->state == QDD_FAILED) return;
        }
        now = HAL_GetTick();
        if ((j->state != QDD_HOLD && now - j->started_at >= j->home.timeout_ms) ||
            (j->state == QDD_HOLD && j->is_busy && now - j->started_at >= QDD_MOVE_TIMEOUT_MS)) {
            fail(j, "homing/move timeout"); return;
        }
        if (j->feedback_valid && now - j->sent_at < QDD_REFRESH_MS) continue;
        moteus_can_frame_t frame;
        if (!build_request(j, &frame)) { fail(j, "command encoding"); return; }
        j->sent_state = j->state;
        j->sent_epoch = j->target_epoch;
        j->sent_at = now;
        j->pending = true;
        j->received = false;
        j->awaiting = true;
        if (send_frame(j, &frame) != HAL_OK) { fail(j, "CAN transmit"); return; }
    }
}

bool qdd_joint_failed(const QDDJoint_t *j) { return !j || j->state == QDD_FAILED; }
bool qdd_check_calibrated(QDDJoint_t *j) { return j && j->calibrated && !qdd_joint_failed(j); }
bool qdd_check_joint_busy(QDDJoint_t *j) { return j && j->is_busy; }
bool qdd_read_pos(QDDJoint_t *j, float *position)
{
    if (!j || !position || !j->feedback_valid || qdd_joint_failed(j)) return false;
    *position = j->feedback.position / j->gear_ratio;
    return true;
}
HAL_StatusTypeDef qdd_send_pos_non_block(QDDJoint_t *j, float target)
{
    if (!qdd_check_calibrated(j) || j->state != QDD_HOLD || !isfinite(target) ||
        fabsf(target) > QDD_MOVE_MAX_ABS_REV || target * j->home.direction > QDD_HOME_ZERO_TOL_REV)
        return HAL_ERROR;
    j->target_rev = target;
    j->is_busy = true;
    j->settled = 0;
    j->started_at = HAL_GetTick();
    ++j->target_epoch;
    return HAL_OK;
}
bool qdd_send_pos_block(QDDJoint_t *j, float target)
{
    if (qdd_send_pos_non_block(j, target) != HAL_OK) return false;
    while (j->is_busy && !qdd_joint_failed(j)) { qdd_joint_update_all(); HAL_Delay(QDD_REFRESH_MS); }
    return !qdd_joint_failed(j) && j->calibrated && j->state == QDD_HOLD;
}
void qdd_print_joint_state(QDDJoint_t *j)
{
    if (j && j->feedback_valid)
        printf("QDD ID %u: state=%u homed=%u position=%ld mrev fault=%u\r\n",
               j->motor->id, (unsigned)j->state, j->calibrated,
               (long)(j->feedback.position * 1000 / j->gear_ratio), j->feedback.fault);
}
void qdd_joint_destroy(QDDJoint_t *j)
{
    if (!j) return;
    (void)qdd_joint_stop(j);
    for (unsigned i = 0; i < JOINT_COUNT; ++i) if (registered[i] == j) registered[i] = NULL;
    moteus_deinit(j->motor);
    free(j);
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
            if (!((1U << reg) & 0xf00fU) || (mask & (1U << reg))) return false;
            if ((reg >= 1 && reg <= 3) ? type != 3 : type != 0) return false;
            /* Mode and fault are nonnegative codes. The reused INT8 decoder
             * returns a float before assigning uint8_t, so reject negatives. */
            if ((reg == 0 || reg == 12 || reg == 15) && data[offset + n * bytes] > 127) return false;
            mask |= 1U << reg;
        }
        offset += count * bytes;
    }
    return mask == 0xf00fU;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    (void)interrupts;
    static const uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    for (unsigned n = 0; n < 3 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &header, data) != HAL_OK) break;
        if (header.DataLength >= 16 || header.RxFrameType != FDCAN_DATA_FRAME ||
            moteus_get_dest_id(header.Identifier) != MOTEUS_SOURCE_ID) continue;
        QDDJoint_t *j = NULL;
        for (unsigned i = 0; i < JOINT_COUNT; ++i)
            if (registered[i] && registered[i]->hfdcan == can &&
                registered[i]->motor->id == moteus_get_source_id(header.Identifier)) j = registered[i];
        if (!j || !j->awaiting) continue;
        unsigned length = lengths[header.DataLength];
        moteus_result_t result;
        if (!complete_reply(data, length) || moteus_parse_response(data, length, &result) != MOTEUS_OK ||
            !isfinite(result.position) || !isfinite(result.velocity) ||
            !isfinite(result.torque) || !isfinite(result.voltage)) continue;
        j->awaiting = false;
        j->reply = result;
        j->received = true;
    }
}

#endif
