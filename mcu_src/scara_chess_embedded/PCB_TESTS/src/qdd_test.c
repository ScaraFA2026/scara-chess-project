#include "qdd_test.h"
#include "tests.h"

#if !ARM_TEST_MODE
#include <math.h>
#include <stdio.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
static QddTest test;
static const float targets[] = {-1.0f, 1.0f, 0.0f};
static volatile uint8_t expected_id;

static HAL_StatusTypeDef send_frame(moteus_motor_t *motor, moteus_can_frame_t *frame)
{
    static const uint8_t lengths[] = {8, 12, 16, 20, 24, 32, 48, 64};
    /* Fill the complete CAN-FD payload here; the reused transport pads with zero. */
    for (unsigned i = 0; i < sizeof lengths; ++i) {
        if (frame->len <= lengths[i]) {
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

static HAL_StatusTypeDef send_position(moteus_motor_t *motor, const moteus_position_cmd_t *command)
{
    moteus_can_frame_t frame;
    int length = moteus_build_position_frame(&frame, motor->id, command,
                                            &motor->cmd_res, &motor->query_res);
    /* The existing serializer only implements registers 0x20..0x25.
     * Insert the missing registers AFTER its three-byte mode write: moteus
     * clears the command fields when it receives that mode write. */
    if (length < 3 || length > 50) return HAL_ERROR;
    memmove(frame.data + 17, frame.data + 3, length - 3);
    frame.data[3] = MOTEUS_OP_WRITE_FLOAT(3);
    frame.data[4] = MOTEUS_REG_WATCHDOG_TIMEOUT;
    moteus_encode_value(command->watchdog_timeout, 1, MOTEUS_RES_FLOAT, frame.data + 5);
    moteus_encode_value(command->velocity_limit, 1, MOTEUS_RES_FLOAT, frame.data + 9);
    moteus_encode_value(command->accel_limit, 1, MOTEUS_RES_FLOAT, frame.data + 13);
    frame.len = length + 14;
    return send_frame(motor, &frame);
}

static void fail(const char *reason)
{
    expected_id = 0;
    test.stage = QDD_FAILED;
    /* Best-effort stop; missing CAN feedback cannot confirm physical stopping.
     * Each position command also carries a 200 ms controller watchdog. */
    for (unsigned i = 0; i < 2; ++i) {
        if (test.motors[i] != NULL) {
            (void)send_stop(test.motors[i]);
        }
    }
    printf("QDD FAIL: %s (ID %u). Stop requested; reset to retry.\r\n",
           reason, test.motor_index + 1);
}

void qdd_test_init(bool blocking)
{
    test = (QddTest){.blocking = blocking, .stage = QDD_STOP_ALL};
    if (HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 23, 0) != HAL_OK ||
        HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) != HAL_OK ||
        moteus_can_init(&hfdcan1) != HAL_OK) {
        fail("CAN initialization");
        return;
    }
    for (unsigned i = 0; i < 2; ++i) {
        test.motors[i] = moteus_init(&hfdcan1, i + 1);
        if (test.motors[i] == NULL) {
            fail("motor allocation");
            return;
        }
        moteus_motor_t *motor = test.motors[i];
        motor->timeout_ms = 100;
        moteus_set_auto_recover(motor, false);
        moteus_position_resolution_t format = MOTEUS_POSITION_RESOLUTION_DEFAULT;
        /* Keep the desired format explicit; send_position supplies missing serialization. */
        format.watchdog_timeout = MOTEUS_RES_FLOAT;
        format.velocity_limit = MOTEUS_RES_FLOAT;
        format.accel_limit = MOTEUS_RES_FLOAT;
        moteus_set_command_resolution(motor, &format);
    }
    printf("QDD %s test: IDs 1,2; targets -1,+1,0 rev; 0.05 rev/s; 2.0 Nm.\r\n",
           blocking ? "blocking" : "nonblocking");
}

static void accept_feedback(const moteus_result_t *result)
{
    const uint32_t now = HAL_GetTick();
    if (result->fault != 0 || result->mode == MOTEUS_MODE_FAULT ||
        result->mode == MOTEUS_MODE_TIMEOUT) {
        printf("QDD ID %u mode=%u fault=%u\r\n",
               test.motor_index + 1, result->mode, result->fault);
        fail("controller fault");
        return;
    }
    if (test.stage == QDD_STOP_ALL || test.stage == QDD_STOP_FINISHED) {
        if (result->mode != MOTEUS_MODE_STOPPED) {
            /* A STOP+query reply can contain the mode from before STOP was applied.
             * Reissue STOP on the next call, but never proceed without confirmation. */
            printf("QDD ID %u stop confirmation %u/3: mode=%u\r\n",
                   test.motor_index + 1, ++test.stop_attempts, result->mode);
            if (test.stop_attempts >= 3) fail("stop was not acknowledged after 3 replies");
            return;
        }
        test.stop_attempts = 0;
        printf("QDD ID %u STOPPED confirmed.\r\n", test.motor_index + 1);
        if (test.stage == QDD_STOP_ALL) {
            if (fabsf(result->position) > 1.0f) {
                fail("starting position outside -1 to +1 revolutions");
                return;
            }
            if (++test.motor_index < 2) return;
            test.motor_index = 0;
        } else if (++test.motor_index == 2) {
            test.stage = QDD_DONE;
            printf("QDD PASS: both sequences completed; both stopped.\r\n");
            return;
        }
        test.stage = QDD_MOVE;
        test.target_index = 0;
        test.target_started_at = now;
        printf("QDD ID %u target -1.0 rev\r\n", test.motor_index + 1);
        return;
    }
    if (fabsf(result->position) > 1.02f) {
        fail("feedback outside travel interval");
        return;
    }
    if (now - test.logged_at >= 1000) {
        test.logged_at = now;
        printf("QDD ID %u position=%ld mrev velocity=%ld mrev/s torque=%ld mNm voltage=%ld mV mode=%u\r\n",
               test.motor_index + 1, (long)(result->position * 1000),
               (long)(result->velocity * 1000), (long)(result->torque * 1000),
               (long)(result->voltage * 1000), result->mode);
    }
    bool settled = result->mode == MOTEUS_MODE_POSITION &&
        fabsf(result->position - targets[test.target_index]) <= 0.01f &&
        fabsf(result->velocity) <= 0.01f;
    test.settled_samples = settled ? test.settled_samples + 1 : 0;
    if (test.settled_samples >= 5) {
        printf("QDD ID %u reached target %ld mrev\r\n",
               test.motor_index + 1, (long)(targets[test.target_index] * 1000));
        test.settled_samples = 0;
        if (++test.target_index == 3) {
            test.stage = QDD_STOP_FINISHED;
        } else {
            test.target_started_at = now;
            printf("QDD ID %u target %ld mrev\r\n", test.motor_index + 1,
                   (long)(targets[test.target_index] * 1000));
        }
    } else if (now - test.target_started_at > 60000) {
        fail("movement timeout");
    }
}

void qdd_test_run(void)
{
    if (test.stage == QDD_DONE || test.stage == QDD_FAILED) return;
    moteus_motor_t *motor = test.motors[test.motor_index];
    if (test.pending) {
        if (!moteus_poll(motor)) {
            if (HAL_GetTick() - test.sent_at >= 100) fail("feedback timeout");
            return;
        }
        test.pending = false;
        accept_feedback(&motor->result);
        return;
    }
    moteus_position_cmd_t command = MOTEUS_POSITION_CMD_DEFAULT;
    command.position = test.stage == QDD_MOVE ? targets[test.target_index] : 0;
    command.velocity = 0;
    command.max_torque = QDD_TEST_TORQUE_NM;
    command.velocity_limit = QDD_TEST_SPEED_RPS;
    command.accel_limit = QDD_TEST_ACCEL_RPS2;
    command.watchdog_timeout = 0.2f;
    const bool moving = test.stage == QDD_MOVE;
    test.sent_at = HAL_GetTick();
    expected_id = motor->id;
    HAL_StatusTypeDef status = moving ?
        send_position(motor, &command) : send_stop(motor);
    if (status != HAL_OK) {
        fail("transmit");
        return;
    }
    if (!test.blocking) {
        test.pending = true;
        return;
    }
    /* Deliberately blocking comparison mode; never selected in the combined test. */
    while (!moteus_poll(motor)) {
        if (HAL_GetTick() - test.sent_at >= motor->timeout_ms) {
            fail("blocking feedback timeout");
            return;
        }
    }
    accept_feedback(&motor->result);
}

/* Validate that all requested fields exist. The reused parser initializes
 * missing mode/fault fields to zero, which alone could look like a valid stop.
 * Accept the short reply groups emitted for our default query (counts 1..3). */
static bool complete_reply(const uint8_t *data, unsigned length)
{
    unsigned mask = 0;
    for (unsigned offset = 0; offset < length;) {
        uint8_t opcode = data[offset++];
        if (opcode == MOTEUS_OP_NOP) continue;
        unsigned count = opcode & 3;
        if ((opcode & 0xf0) != 0x20 || count == 0 || offset >= length) return false;
        unsigned address = data[offset++];
        unsigned bytes = 1U << ((opcode >> 2) & 3);
        if (bytes == 8) bytes = 4; /* Float uses four bytes. */
        if (address >= 128 || offset + count * bytes > length) return false;
        for (unsigned i = 0; i < count; ++i) {
            if (address + i < 16) mask |= 1U << (address + i);
        }
        offset += count * bytes;
    }
    return (mask & 0xe00fU) == 0xe00fU; /* Mode, position/velocity/torque, V/T/fault. */
}

#if PCB_TEST_MODE
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t interrupts)
{
    (void)interrupts;
    static const uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    /* G474 FIFO0 holds three frames. Bound interrupt work even under bus traffic. */
    for (unsigned i = 0; i < 3 && HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0); ++i) {
        FDCAN_RxHeaderTypeDef header;
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &header, data) != HAL_OK) break;
        if (header.DataLength >= 16 || expected_id == 0 ||
            moteus_get_source_id(header.Identifier) != expected_id ||
            moteus_get_dest_id(header.Identifier) != MOTEUS_SOURCE_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME) continue;
        unsigned length = lengths[header.DataLength];
        moteus_result_t result;
        if (!complete_reply(data, length) ||
            moteus_parse_response(data, length, &result) != MOTEUS_OK ||
            !isfinite(result.position) || !isfinite(result.velocity) ||
            !isfinite(result.torque) || !isfinite(result.voltage)) continue;
        moteus_process_rx(&header, data, length);
        expected_id = 0; /* One reply per outstanding request. */
    }
}
#endif


#endif /* !ARM_TEST_MODE */
