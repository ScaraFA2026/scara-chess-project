#include "qdd_bus.h"
#include <string.h>

static volatile uint8_t expected_id;
/* A validated drive fault must survive a motion phase changing before the next poll. */
static volatile bool drive_fault;
bool qdd_bus_faulted(void) { return drive_fault; }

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

static HAL_StatusTypeDef send_query(moteus_motor_t *motor)
{
    moteus_can_frame_t frame;
    if (moteus_build_query_frame(&frame, motor->id, &motor->query_res) < 0) return HAL_ERROR;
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

HAL_StatusTypeDef qdd_bus_query(moteus_motor_t *motor)
{
    expected_id = motor->id;
    return send_query(motor);
}
HAL_StatusTypeDef qdd_bus_stop(moteus_motor_t *motor)
{
    expected_id = motor->id;
    return send_stop(motor);
}
HAL_StatusTypeDef qdd_bus_position(moteus_motor_t *motor, const moteus_position_cmd_t *cmd)
{
    expected_id = motor->id;
    return send_position(motor, cmd);
}

/* Validate that all requested fields exist. The reused parser initializes
 * missing mode/fault fields to zero, which alone could look like a valid stop.
 * Accept the short reply groups emitted for our default query (counts 1..3). */
static bool complete_reply(const uint8_t *data, unsigned length)
{

    /* Homing reads position only to form the return target; no tolerance gate. */
    const unsigned required_mask = 0x8003U;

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
            unsigned reg = address + i;
            /* Only requested fields may reach the parser; motion fields use FLOAT. */
            if (reg >= 16 || !(required_mask & (1U << reg)) || (mask & (1U << reg))) return false;
            unsigned format = (reg >= 1 && reg <= 3) ? 0x0cU : 0U;
            if ((opcode & 0x0cU) != format) return false;
            /* Signed negative enum values cannot be cast safely to uint8_t. */
            if ((reg == MOTEUS_REG_MODE || reg == MOTEUS_REG_Q_FAULT) &&
                (data[offset + i * bytes] & 0x80U)) return false;
            mask |= 1U << reg;
        }
        offset += count * bytes;
    }
    return mask == required_mask;
}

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
            header.Identifier != moteus_make_can_id(MOTEUS_SOURCE_ID, expected_id, false) ||
            header.RxFrameType != FDCAN_DATA_FRAME ||
            header.FDFormat != FDCAN_FD_CAN || header.BitRateSwitch != FDCAN_BRS_ON) continue;
        unsigned length = lengths[header.DataLength];
        moteus_result_t result;
        if (!complete_reply(data, length) ||
            moteus_parse_response(data, length, &result) != MOTEUS_OK) continue;
        if (result.fault || result.mode == MOTEUS_MODE_FAULT || result.mode == MOTEUS_MODE_TIMEOUT)
            drive_fault = true;
        moteus_process_rx(&header, data, length);
        expected_id = 0; /* One reply per outstanding request. */
    }
}
