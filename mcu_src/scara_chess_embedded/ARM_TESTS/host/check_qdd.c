/* Real ARM packet adapter, RX validation and motion state with a simulated CAN
 * peer. This verifies software transactions, not motor dynamics or wiring. */
#include <assert.h>
#include "qdd_hal.h"
#include "../src/arm_qdd.c"

FDCAN_HandleTypeDef hfdcan1;
static uint32_t now;
static moteus_motor_t motors[2];
static float positions[2];
static unsigned sent[2], stops[2];
static uint32_t last_sent[2];
static float last_targets[2];
static bool drop[2], delayed_stop[2], reject_stop, fault, reject_tx, stuck_position;
static bool synchronous;
static bool tick_on_read;
typedef struct { FDCAN_RxHeaderTypeDef header; uint8_t data[64]; } Reply;
static Reply queue[8];
static unsigned queued;

uint32_t HAL_GetTick(void)
{
    uint32_t value = now;
    if (tick_on_read) ++now;
    return value;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *can, uint32_t a, uint32_t b)
{ (void)can; assert(a == 23 && b == 0); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *can)
{ (void)can; return HAL_OK; }
HAL_StatusTypeDef moteus_can_init(FDCAN_HandleTypeDef *can)
{ (void)can; return HAL_OK; }
static unsigned peer_index(unsigned id)
{
    assert(id == 1 || id == 2);
    return id == 1 ? 0 : 1;
}
moteus_motor_t *moteus_init(FDCAN_HandleTypeDef *can, uint8_t id)
{
    unsigned index = peer_index(id);
    motors[index] = (moteus_motor_t){.id = id, .hfdcan = can};
    return &motors[index];
}
void moteus_set_auto_recover(moteus_motor_t *motor, bool enabled)
{ assert(!enabled); motor->auto_recover = enabled; }
void moteus_set_query_resolution(moteus_motor_t *motor, const moteus_query_resolution_t *query)
{ motor->query_res = *query; }
void moteus_set_command_resolution(moteus_motor_t *motor, const moteus_position_resolution_t *format)
{ motor->cmd_res = *format; }
void moteus_process_rx(const FDCAN_RxHeaderTypeDef *header, const uint8_t *data, uint32_t length)
{
    unsigned id = moteus_get_source_id(header->Identifier);
    unsigned index = peer_index(id);
    assert(moteus_parse_response(data, length, &motors[index].result) == MOTEUS_OK);
    ++motors[index].rx_count;
    motors[index].response_received = true;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *can, uint32_t fifo)
{ (void)can; (void)fifo; return queued; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *can, uint32_t fifo,
                                      FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    (void)can; (void)fifo;
    if (queued == 0) return HAL_ERROR;
    *header = queue[0].header;
    memcpy(data, queue[0].data, 64);
    --queued;
    memmove(queue, queue + 1, queued * sizeof queue[0]);
    return HAL_OK;
}

/* Independent decoder models the controller's reset of command fields on every
 * mode write. It would reject the original bad ordering and zero-padding bugs. */
static bool decode(const moteus_can_frame_t *frame, float regs[64], uint8_t *mode)
{
    unsigned query_mask = 0;
    bool have_mode = false;
    for (unsigned offset = 0; offset < frame->len;) {
        unsigned op = frame->data[offset++];
        if (op == MOTEUS_OP_NOP) continue;
        if (op >= 0x20) return false;
        unsigned count = op & 3;
        if (!count) {
            if (offset == frame->len) return false;
            count = frame->data[offset++];
        }
        if (!count || count > 4 || offset == frame->len) return false;
        unsigned address = frame->data[offset++];
        if (address + count > 64) return false;
        if (op & 0x10) {
            for (unsigned i = 0; i < count; ++i) {
                if (address + i < 16) query_mask |= 1U << (address + i);
            }
            continue;
        }
        unsigned width = (op & 0x0c) == 0x0c ? 4 : 1;
        if (offset + count * width > frame->len) return false;
        if (address == 0 && width == 1 && count == 1) {
            for (unsigned i = 0; i < 64; ++i) regs[i] = NAN;
            *mode = frame->data[offset];
            have_mode = true;
        } else {
            if (width != 4) return false;
            for (unsigned i = 0; i < count; ++i)
                memcpy(&regs[address + i], frame->data + offset + i * 4, 4);
        }
        offset += count * width;
    }
    return have_mode && query_mask == 0xe00f;
}

static Reply reply_for(unsigned id, uint8_t mode, uint8_t fault_code)
{
    Reply reply = {.header = {.Identifier = id << 8, .DataLength = 12,
                             .RxFrameType = FDCAN_DATA_FRAME}};
    memset(reply.data, MOTEUS_OP_NOP, sizeof reply.data);
    uint8_t start[] = {0x21, 0, mode, 0x2f, 1};
    memcpy(reply.data, start, sizeof start);
    float values[] = {positions[peer_index(id)], 0, 0};
    memcpy(reply.data + 5, values, sizeof values);
    uint8_t tail[] = {0x23, 13, 12, 25, fault_code};
    memcpy(reply.data + 17, tail, sizeof tail);
    return reply;
}

HAL_StatusTypeDef moteus_send_raw(moteus_motor_t *motor, const moteus_can_frame_t *frame)
{
    unsigned i = peer_index(motor->id);
    float regs[64];
    uint8_t mode;
    assert(decode(frame, regs, &mode));
    assert(frame->data[frame->len - 1] == MOTEUS_OP_NOP);
    assert(frame->id == (0x8000U | motor->id));
    if (reject_tx) return HAL_ERROR;
    if (mode == MOTEUS_MODE_POSITION) {
        assert(frame->len == 64);
        assert(regs[0x25] == ARM_QDD_TORQUE_NM && regs[0x27] == 0.2f);
        assert(regs[0x28] == ARM_QDD_SPEED_REV_S && regs[0x29] == ARM_QDD_ACCEL_REV_S2);
        assert(regs[0x21] == 0 && regs[0x22] == 0 && regs[0x23] == 1 && regs[0x24] == 1);
        ++sent[i];
        last_sent[i] = now;
        last_targets[i] = regs[0x20];
        if (!stuck_position) positions[i] = regs[0x20];
    } else {
        assert(mode == MOTEUS_MODE_STOPPED && frame->len == 16);
        ++stops[i];
        if (reject_stop || delayed_stop[i]) mode = MOTEUS_MODE_POSITION;
        delayed_stop[i] = false;
    }
    if (!drop[i]) {
        assert(queued < sizeof queue / sizeof queue[0]);
        queue[queued++] = reply_for(motor->id, mode, fault ? 1 : 0);
        if (synchronous) HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
    }
    return HAL_OK;
}

static void tick(void)
{
    now += 20;
    if (queued) HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
    arm_qdd_run();
}
static void reset_case(bool immediate)
{
    tick_on_read = false;
    queued = 0;
    memset(sent, 0, sizeof sent);
    memset(stops, 0, sizeof stops);
    drop[0] = drop[1] = delayed_stop[0] = delayed_stop[1] = false;
    reject_stop = fault = reject_tx = stuck_position = false;
    synchronous = immediate;
    positions[0] = 1.25f;
    positions[1] = -2.5f;
    assert(arm_qdd_init());
    assert(sent[0] == 0 && sent[1] == 0 && stops[0] == 0 && stops[1] == 0);
    for (unsigned i = 0; i < 10; ++i) tick();
    assert(sent[0] == 0 && sent[1] == 0 && !arm_qdd_ready());
}
static void settle(void)
{
    for (unsigned n = 0; n < 30 && !arm_qdd_settled() && !arm_qdd_failed(); ++n) tick();
    assert(arm_qdd_ready() && arm_qdd_settled() && !arm_qdd_failed());
}

int main(void)
{
    const uint8_t negative_integer[] = {0, 0, 0, 0x80};
    assert(moteus_decode_value(negative_integer, 1, MOTEUS_RES_INT32) == -2147483648.0f);
    for (unsigned immediate = 0; immediate < 2; ++immediate) {
        reset_case(immediate);
        delayed_stop[0] = delayed_stop[1] = true;
        assert(arm_qdd_begin());
        settle();
        assert(stops[0] == 2 && stops[1] == 2);
        assert(joints[0].origin == 1.25f && joints[1].origin == -2.5f);
        assert(arm_qdd_move_relative(0.125f, -0.25f));
        assert(!arm_qdd_settled());
        tick(); /* preceding hold responses cannot count for new targets */
        assert(joints[0].settled == 0 && joints[1].settled == 0);
        assert(last_sent[0] == last_sent[1]);
        settle();
        assert(last_targets[0] == 1.375f && last_targets[1] == -2.75f);
        unsigned first_sent = sent[0];
        for (unsigned n = 0; n < 30; ++n) tick();
        assert(sent[0] == first_sent + 30 && sent[0] == sent[1]);
        assert(arm_qdd_move_relative(0, 0));
        settle();
        assert(last_targets[0] == 1.25f && last_targets[1] == -2.5f);
        assert(arm_qdd_begin()); /* another button cycle preserves home */
        assert(!arm_qdd_move_relative(NAN, 0));
        assert(!arm_qdd_move_relative(ARM_QDD_MAX_RELATIVE_REV + 0.01f, 0));
        arm_qdd_stop();
        unsigned before = sent[0];
        for (unsigned n = 0; n < 10; ++n) tick();
        assert(sent[0] == before && !arm_qdd_ready());
    }

    reset_case(false);
    assert(arm_qdd_begin());
    reject_stop = true;
    for (unsigned n = 0; n < 10 && !arm_qdd_failed(); ++n) tick();
    assert(arm_qdd_failed() && sent[0] == 0 && sent[1] == 0);

    reset_case(false);
    assert(arm_qdd_begin());
    settle();
    drop[1] = true;
    for (unsigned n = 0; n < 10 && !arm_qdd_failed(); ++n) tick();
    assert(arm_qdd_failed() && stops[0] >= 2 && stops[1] >= 2);

    reset_case(true);
    assert(arm_qdd_begin());
    settle();
    fault = true;
    tick(); tick();
    assert(arm_qdd_failed());

    reset_case(true);
    assert(arm_qdd_begin());
    settle();
    reject_tx = true;
    tick();
    assert(arm_qdd_failed());

    reset_case(true);
    assert(arm_qdd_begin());
    settle();
    stuck_position = true;
    assert(arm_qdd_move_relative(0.5f, 0.5f));
    uint32_t timeout = target_timeout_ms;
    for (unsigned n = 0; n < timeout / 20 + 4 && !arm_qdd_failed(); ++n) tick();
    assert(arm_qdd_failed());

    /* Exercise real ISR validation: malformed, truncated, nonfinite, wrong-ID,
     * wrong-destination and duplicate frames never publish a valid reply. */
    reset_case(false);
    drop[0] = drop[1] = true;
    assert(arm_qdd_begin());
    tick();
    Reply valid = reply_for(1, MOTEUS_MODE_STOPPED, 0);
    for (unsigned bad = 0; bad < 7; ++bad) {
        Reply reply = valid;
        switch (bad) {
        case 0: reply.data[0] = 0x20; break; /* extended-count unsupported */
        case 1: reply.header.DataLength = 8; break;
        case 2: { float nan = NAN; memcpy(reply.data + 5, &nan, 4); break; }
        case 3: reply.header.Identifier = 3U << 8; break;
        case 4: reply.header.Identifier |= 5; break;
        case 5: reply.data[2] = 255; break; /* negative mode rejected */
        case 6: reply.header.RxFrameType = 1; break;
        }
        queue[queued++] = reply;
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
        assert(!received[0] && awaiting[0]);
    }
    queue[queued++] = valid;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
    assert(received[0] && !awaiting[0]);
    uint32_t count = motors[0].rx_count;
    queue[queued++] = valid;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
    assert(motors[0].rx_count == count);

    reset_case(true);
    now = UINT32_MAX - 80;
    assert(arm_qdd_begin());
    settle();
    assert(arm_qdd_move_relative(-0.125f, 0.25f));
    settle();

    /* A SysTick/serial interrupt can advance time during one run. Deadline
     * timestamps created by feedback must not be compared against older now. */
    reset_case(true);
    tick_on_read = true;
    assert(arm_qdd_begin());
    settle();
    assert(arm_qdd_move_relative(0.125f, -0.25f));
    settle();
    /* Exercise the same clock ordering when an established hold drifts. */
    synchronous = false;
    queued = 0;
    positions[0] += 0.03f;
    queue[queued++] = reply_for(1, MOTEUS_MODE_POSITION, 0);
    awaiting[0] = true;
    received[0] = false;
    tick();
    assert(!arm_qdd_failed());
    settle();
    puts("PASS: ARM QDD packet limits/padding, simultaneous refresh, nonzero origins/return, stale replies, STOP retries, RX rejection, faults and deadlines.");
}
