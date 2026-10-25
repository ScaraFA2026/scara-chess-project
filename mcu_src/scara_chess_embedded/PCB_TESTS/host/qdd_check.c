/* Host regression: real packet builder and test sequence, simulated CAN peer.
 * This does not simulate motor physics or verify electrical timing. */
#include <assert.h>
#include "qdd_hal.h"
#include "../src/qdd_test.c"

FDCAN_HandleTypeDef hfdcan1;
static uint32_t now;
static moteus_motor_t motors[2];
static bool drop_reply, controller_fault;
static bool delayed_stop, reject_stop;
static uint8_t controller_mode[2];
static unsigned moved[2];
static moteus_can_frame_t last_position;

uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *can,
                                                    uint32_t offset, uint32_t filter)
{
    (void)can; (void)offset; (void)filter;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *can)
{
    (void)can;
    return HAL_OK;
}
HAL_StatusTypeDef moteus_can_init(FDCAN_HandleTypeDef *can)
{
    (void)can;
    return HAL_OK;
}
moteus_motor_t *moteus_init(FDCAN_HandleTypeDef *can, uint8_t id)
{
    (void)can;
    assert(id == 1 || id == 2);
    motors[id - 1] = (moteus_motor_t){.id = id, .query_res = MOTEUS_QUERY_RESOLUTION_DEFAULT};
    controller_mode[id - 1] = delayed_stop ? MOTEUS_MODE_POSITION : MOTEUS_MODE_STOPPED;
    return &motors[id - 1];
}
void moteus_set_auto_recover(moteus_motor_t *motor, bool enabled)
{
    assert(!enabled);
    motor->auto_recover = enabled;
}
void moteus_set_command_resolution(moteus_motor_t *motor, const moteus_position_resolution_t *format)
{
    motor->cmd_res = *format;
}
bool moteus_poll(moteus_motor_t *motor)
{
    bool received = motor->response_received;
    motor->response_received = false;
    return received;
}

/* Decode the formats used by this test independently of the STM32 parser.
 * Like moteus firmware, every mode write clears the preceding command fields.
 * NaN marks fields not written since that reset, exposing incorrect ordering. */
static bool decode_command(const moteus_can_frame_t *frame, float registers[64], uint8_t *mode)
{
    bool have_mode = false;
    unsigned query_mask = 0;
    for (unsigned offset = 0; offset < frame->len;) {
        unsigned opcode = frame->data[offset++];
        if (opcode == MOTEUS_OP_NOP) continue;
        if (opcode >= 0x20) return false;
        unsigned count = opcode & 3;
        if (!count) {
            if (offset == frame->len) return false;
            count = frame->data[offset++];
        }
        if (!count || count > 4 || offset == frame->len) return false;
        unsigned address = frame->data[offset++];
        if (address + count > 64) return false;
        if (opcode & 0x10) {
            for (unsigned i = 0; i < count; ++i) {
                if (address + i < 16) query_mask |= 1U << (address + i);
            }
            continue;
        }
        unsigned width = (opcode & 0x0c) == 0x0c ? 4 : 1;
        if (offset + count * width > frame->len) return false;
        if (address == 0 && width == 1 && count == 1) {
            for (unsigned i = 0; i < 64; ++i) registers[i] = NAN;
            *mode = frame->data[offset];
            have_mode = true;
        } else {
            if (width != 4) return false;
            for (unsigned i = 0; i < count; ++i) {
                memcpy(&registers[address + i], frame->data + offset + 4 * i, 4);
            }
        }
        offset += count * width;
    }
    return have_mode && query_mask == 0xe00fU;
}

static bool limits_match(const float registers[64])
{
    return registers[0x25] == QDD_TEST_TORQUE_NM && registers[0x27] == 0.2f &&
        registers[0x28] == QDD_TEST_SPEED_RPS && registers[0x29] == QDD_TEST_ACCEL_RPS2;
}

HAL_StatusTypeDef moteus_send_raw(moteus_motor_t *motor, const moteus_can_frame_t *frame)
{
    /* Default stop + query uses 16 bytes; position + limits + query uses 64. */
    assert(frame->len == 16 || frame->len == 64);
    float registers[64] = {0};
    uint8_t mode;
    assert(decode_command(frame, registers, &mode));
    assert(frame->data[frame->len - 1] == MOTEUS_OP_NOP);
    uint8_t reported_mode = mode;
    if (mode == MOTEUS_MODE_POSITION) {
        assert(limits_match(registers));
        assert(registers[0x20] >= -1 && registers[0x20] <= 1);
        assert(registers[0x21] == 0 && registers[0x22] == 0);
        assert(registers[0x23] == 1 && registers[0x24] == 1);
        last_position = *frame;
        motor->result.position = registers[0x20];
        moved[motor->id - 1]++;
    } else {
        assert(mode == MOTEUS_MODE_STOPPED);
        if (delayed_stop) reported_mode = controller_mode[motor->id - 1];
        if (reject_stop) reported_mode = MOTEUS_MODE_POSITION;
    }
    controller_mode[motor->id - 1] = mode;
    motor->result.mode = reported_mode;
    motor->result.fault = controller_fault ? 1 : 0;
    motor->result.voltage = 24;
    motor->response_received = !drop_reply;
    return HAL_OK;
}

int main(void)
{
    uint8_t short_reply[] = {0x21, 0, 0};
    assert(!complete_reply(short_reply, sizeof short_reply));
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
        delayed_stop = scenario >= 2;
        memset(moved, 0, sizeof moved);
        qdd_test_init(scenario % 2);
        for (unsigned i = 0; i < 1000 && test.stage != QDD_DONE; ++i) {
            now += 20;
            qdd_test_run();
        }
        assert(test.stage == QDD_DONE && moved[0] == 15 && moved[1] == 15);
    }
    /* Never move the next motor if the completed motor keeps reporting position mode. */
    for (unsigned blocking = 0; blocking < 2; ++blocking) {
        memset(moved, 0, sizeof moved);
        qdd_test_init(blocking);
        for (unsigned i = 0; i < 1000 && test.stage != QDD_FAILED; ++i) {
            reject_stop = test.stage == QDD_STOP_FINISHED;
            now += 20;
            qdd_test_run();
        }
        assert(test.stage == QDD_FAILED && test.stop_attempts == 3);
        assert(moved[0] == 15 && moved[1] == 0);
        reject_stop = false;
    }
    /* Reproduce the old limits-before-mode bug: the receiver loses the limits. */
    moteus_can_frame_t bad = last_position;
    memcpy(bad.data, last_position.data + 3, 14);
    memcpy(bad.data + 14, last_position.data, 3);
    float registers[64];
    uint8_t mode;
    assert(decode_command(&bad, registers, &mode));
    assert(!limits_match(registers));
    bad = last_position;
    bad.data[bad.len - 1] = 0;
    assert(!decode_command(&bad, registers, &mode));

    drop_reply = true;
    qdd_test_init(false);
    for (unsigned i = 0; i < 10; ++i) { now += 20; qdd_test_run(); }
    assert(test.stage == QDD_FAILED);
    drop_reply = false;
    controller_fault = true;
    qdd_test_init(false);
    for (unsigned i = 0; i < 10; ++i) { now += 20; qdd_test_run(); }
    assert(test.stage == QDD_FAILED);
    puts("PASS: QDD packets, both modes, delayed STOP confirmation, rejected STOP, reply timeout and fault.");
}
