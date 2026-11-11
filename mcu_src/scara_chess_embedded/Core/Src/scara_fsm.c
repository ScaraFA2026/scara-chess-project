#include "motion_config.h"
#if FSM_MODE
#include "scara_fsm.h"
#include "scara.h"
#include "main.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState sample, stable;
    uint32_t changed_at;
    bool press_eligible;
} MotionButton;
static Scara_t *arm;
static State_t state = FSM_WAIT;
static MotionCommand_t active;
#if FSM_ENABLE_BUTTONS
static MotionButton start_button, halt_button;
#endif
static uint32_t phase_started, status_sent_at, pending_status;
static bool initialized, status_pending, status_sent;
static const char *error_reason;
#if FSM_ENABLE_OLED
#include "oled.h"
extern SPI_HandleTypeDef hspi3;
static OledBank oleds;
static bool oled_available;
static const char *const state_names[] = {
    "WAITING", "HOMING", "READY", "RAISING", "MOVE TO PICK",
    "PICKUP", "TRANSFER", "PLACEMENT", "RETURN HOME", "FAULT"
};
#endif
static void enter(State_t next)
{
    state = next;
    phase_started = HAL_GetTick();
    printf("FSM state %u\r\n", (unsigned)next);
#if FSM_ENABLE_OLED
    if (oled_available && (oled_clear(&oleds, OLED_1) != OLED_OK ||
        oled_text(&oleds, OLED_1, 0, 0, state_names[next]) != OLED_OK ||
        oled_refresh(&oleds, OLED_1) != OLED_OK)) oled_available = false;
#endif
}
static void notify(uint32_t id)
{
    pending_status = id;
    status_pending = true;
    status_sent = false;
}
static void fail(const char *reason)
{
    if (state == FSM_BAD_STATE) return;
    error_reason = reason;
    if (arm) scara_halt(arm);
    enter(FSM_BAD_STATE);
    notify(FSM_CAN_FAULT_ID);
    printf("FSM fault: %s. Reset after restoring lift startup zero.\r\n", reason);
}
State_t scara_fsm_state(void) { return state; }
const char *scara_fsm_error(void) { return error_reason; }
void scara_fsm_halt(void) { fail("halt requested"); }
#if FSM_ENABLE_BUTTONS
static bool button_active(const MotionButton *button)
{
    return button->stable == (FSM_BUTTON_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static bool button_pressed(MotionButton *button, uint32_t now, bool eligible)
{
    GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);
    if (sample != button->sample) {
        button->sample = sample;
        button->changed_at = now;
        button->press_eligible = eligible;
    }
    if (sample != button->stable && now - button->changed_at >= FSM_BUTTON_DEBOUNCE_MS) {
        button->stable = sample;
        return button_active(button) && button->press_eligible;
    }
    return false;
}
#endif
static bool config_valid(void)
{
    const uint32_t ids[] = {FSM_CAN_HOME_ID,FSM_CAN_HOMED_ID,FSM_CAN_MOVE_ID,
                            FSM_CAN_DONE_ID,FSM_CAN_FAULT_ID,FSM_CAN_HALT_ID};
    for (unsigned i = 0; i < sizeof(ids)/sizeof(ids[0]); ++i) {
        if (ids[i] > 0x7ffU) return false;
        for (unsigned j = i + 1; j < sizeof(ids)/sizeof(ids[0]); ++j)
            if (ids[i] == ids[j]) return false;
    }
    return isfinite(FSM_CARRY_DEPTH_MM) && FSM_CARRY_DEPTH_MM >= 0.0f &&
        FSM_CARRY_DEPTH_MM <= EF_LIFT_MAX_DEPTH_MM &&
        isfinite(FSM_RETURN_DEPTH_MM) && FSM_RETURN_DEPTH_MM >= 0.0f &&
        FSM_RETURN_DEPTH_MM <= FSM_CARRY_DEPTH_MM &&
        scara_targets_valid(FSM_HOME_J0_REV, FSM_HOME_J1_REV) &&
        FSM_PHASE_TIMEOUT_MS > 0U && FSM_PHASE_TIMEOUT_MS < 0x80000000U &&
        FSM_HOMING_TIMEOUT_MS > 0U && FSM_HOMING_TIMEOUT_MS < 0x80000000U &&
        FSM_STATUS_REPEAT_MS > 0U && FSM_CAN_RX_BUDGET > 0U;
}
static bool command_valid(const MotionCommand_t *cmd)
{
    return cmd && config_valid() &&
        scara_targets_valid(cmd->pick_j0_rev, cmd->pick_j1_rev) &&
        scara_targets_valid(cmd->place_j0_rev, cmd->place_j1_rev) &&
        isfinite(cmd->pick_depth_mm) && isfinite(cmd->place_depth_mm) &&
        isfinite(cmd->rotation_deg) &&
        cmd->pick_depth_mm > FSM_CARRY_DEPTH_MM &&
        cmd->place_depth_mm > FSM_CARRY_DEPTH_MM &&
        cmd->pick_depth_mm <= EF_LIFT_MAX_DEPTH_MM &&
        cmd->place_depth_mm <= EF_LIFT_MAX_DEPTH_MM &&
        fabsf(cmd->rotation_deg) <= EF_ROTATION_MAX_MOVE_DEG;
}
bool scara_fsm_submit(const MotionCommand_t *cmd)
{
    if (!initialized || state != FSM_READY || !arm || !scara_homed(arm) ||
        scara_failed(arm) || !command_valid(cmd)) return false;
#if FSM_ENABLE_BUTTONS
    if (button_active(&halt_button)) return false;
#endif
    active = *cmd; /* An in-flight cycle never observes later command edits. */
    status_pending = false;
    if (!scara_move_height(arm, FSM_CARRY_DEPTH_MM)) {
        fail("initial lift command rejected");
        return false;
    }
    enter(FSM_RAISE_START);
    return true;
}
static void begin_home(void)
{
    if (!arm || !scara_home_start(arm)) {
        fail("homing configuration or start rejected");
        return;
    }
    status_pending = false;
    enter(FSM_HOMING);
}
void scara_fsm_init(void)
{
    if (initialized) return; /* Never erase a latched fault or a carried piece. */
    initialized = true;
    state = FSM_WAIT;
    error_reason = NULL;
    status_pending = false;
#if FSM_ENABLE_BUTTONS
    start_button = (MotionButton){.port = FSM_START_BUTTON_PORT, .pin = FSM_START_BUTTON_PIN};
    halt_button = (MotionButton){.port = FSM_HALT_BUTTON_PORT, .pin = FSM_HALT_BUTTON_PIN};
    MotionButton *buttons[] = {&start_button, &halt_button};
    for (unsigned i = 0; i < 2; ++i) {
        buttons[i]->sample = HAL_GPIO_ReadPin(buttons[i]->port, buttons[i]->pin);
        buttons[i]->stable = buttons[i]->sample;
        buttons[i]->changed_at = HAL_GetTick();
    }
#endif
    arm = scara_init();
    if (!arm || !config_valid()) {
        fail("interface initialization or motion configuration");
        return;
    }
#if FSM_ENABLE_OLED
    const OledConfig display = {
        .spi = &hspi3,
        .cs = {{CS_SCREEN1_GPIO_Port, CS_SCREEN1_Pin}, {CS_SCREEN2_GPIO_Port, CS_SCREEN2_Pin},
               {CS_SCREEN3_GPIO_Port, CS_SCREEN3_Pin}},
        .dc = {OLED_DC_GPIO_Port, OLED_DC_Pin}, .reset = {OLED_RST_GPIO_Port, OLED_RST_Pin},
        .timeout_ms = 2,
    };
    oled_available = oled_init(&oleds, &display) == OLED_OK;
#endif
#if FSM_ENABLE_BUTTONS
    if (button_active(&halt_button)) {
        fail("halt button held at startup");
        return;
    }
#endif
    enter(FSM_WAIT);
#if FSM_AUTO_HOME
    begin_home();
#endif
}
/* STM32G4 HAL uses a raw DLC nibble. Reject invalid encodings. */
static unsigned frame_length(uint32_t dlc)
{
    static const uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
    return dlc < 16U ? lengths[dlc] : 0U;
}
static float read_float(const uint8_t *p)
{
    uint32_t bits = (uint32_t)p[0] | (uint32_t)p[1] << 8 |
                    (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
static void poll_commands(void)
{
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST)) {
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST);
        fail("application CAN receive overflow");
    }
    /* Bounded draining avoids starving the motor watchdogs. Busy commands are
     * consumed and dropped; they are not deferred to the next READY state. */
    for (unsigned i = 0; i < FSM_CAN_RX_BUDGET &&
         HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) > 0U; ++i) {
        FDCAN_RxHeaderTypeDef header;
        uint8_t bytes[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO1, &header, bytes) != HAL_OK) {
            fail("application CAN receive error");
            return;
        }
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME) continue;
        unsigned length = frame_length(header.DataLength);
        bool control = length == 1U && bytes[0] == 0U;
        if (header.Identifier == FSM_CAN_HALT_ID && control) {
            scara_fsm_halt();
        } else if (header.Identifier == FSM_CAN_HOME_ID && control) {
            if (state == FSM_WAIT) begin_home();
            else if (state == FSM_READY) notify(FSM_CAN_HOMED_ID);
        } else if (header.Identifier == FSM_CAN_MOVE_ID && state == FSM_READY &&
                   (length == 24U || (length == 32U && bytes[28] == 0U &&
                    bytes[29] == 0U && bytes[30] == 0U && bytes[31] == 0U))) {
            MotionCommand_t command = {
                read_float(bytes), read_float(bytes + 4), read_float(bytes + 8),
                read_float(bytes + 12), read_float(bytes + 16), read_float(bytes + 20),
                length == 32U ? read_float(bytes + 24) : FSM_DEFAULT_ROTATION_DEG,
            };
            (void)scara_fsm_submit(&command);
        }
    }
}
static void send_status(uint32_t now)
{
    if (!status_pending || (status_sent && now - status_sent_at < FSM_STATUS_REPEAT_MS) ||
        HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) return;
    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = pending_status;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_1;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_ON;
    header.FDFormat = FDCAN_FD_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    uint8_t data = 0;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &header, &data) == HAL_OK) {
        status_sent_at = now;
        status_sent = true;
    }
}
static void check_phase_timeout(uint32_t now)
{
    if (state == FSM_HOMING && now - phase_started >= FSM_HOMING_TIMEOUT_MS)
        fail("homing phase timeout");
    else if (state >= FSM_RAISE_START && state <= FSM_RETURN_HOME &&
             now - phase_started >= FSM_PHASE_TIMEOUT_MS)
        fail("motion phase timeout");
}
void run_fsm(void)
{
    if (!initialized) return;
    uint32_t now = HAL_GetTick();
    bool start = false;
#if FSM_ENABLE_BUTTONS
    start = button_pressed(&start_button, now, state == FSM_READY || state == FSM_WAIT);
    (void)button_pressed(&halt_button, now, true);
    if (button_active(&halt_button)) scara_fsm_halt();
#endif
    /* Expired phases and received halts stop the assembly before a driver
     * advances a compound pickup/place sequence or refreshes a QDD target. */
    check_phase_timeout(now);
    poll_commands();
    if (arm) scara_run(arm); /* Also services QDD STOP retries after a fault. */
    if (arm && scara_failed(arm)) fail("actuator fault or timeout");
    check_phase_timeout(HAL_GetTick());
    switch (state) {
    case FSM_WAIT:
        if (start) begin_home();
        break;
    case FSM_HOMING:
        if (scara_homed(arm) && scara_joints_settled(arm) &&
            HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) == 0U) {
            enter(FSM_READY);
            notify(FSM_CAN_HOMED_ID);
        }
        break;
    case FSM_READY:
        if (start) {
            const MotionCommand_t demo = {
                FSM_DEMO_PICK_J0_REV, FSM_DEMO_PICK_J1_REV, FSM_DEMO_PICK_DEPTH_MM,
                FSM_DEMO_PLACE_J0_REV, FSM_DEMO_PLACE_J1_REV, FSM_DEMO_PLACE_DEPTH_MM,
                FSM_DEFAULT_ROTATION_DEG,
            };
            (void)scara_fsm_submit(&demo);
        }
        break;
    case FSM_RAISE_START:
        if (!scara_ef_busy(arm)) {
            if (!scara_move_joints(arm, active.pick_j0_rev, active.pick_j1_rev))
                fail("pickup planar command rejected");
            else enter(FSM_MOVE_PICK);
        }
        break;
    case FSM_MOVE_PICK:
        if (scara_joints_settled(arm)) {
            if (!scara_pickup(arm, active.pick_depth_mm, FSM_CARRY_DEPTH_MM, active.rotation_deg))
                fail("pickup sequence rejected");
            else enter(FSM_PICKUP);
        }
        break;
    case FSM_PICKUP:
        if (!scara_ef_busy(arm)) {
            if (!scara_move_joints(arm, active.place_j0_rev, active.place_j1_rev))
                fail("transfer command rejected");
            else enter(FSM_MOVE_PLACE);
        }
        break;
    case FSM_MOVE_PLACE:
        if (scara_joints_settled(arm)) {
            if (!scara_place(arm, active.place_depth_mm, FSM_RETURN_DEPTH_MM))
                fail("placement sequence rejected");
            else enter(FSM_PLACE);
        }
        break;
    case FSM_PLACE:
        if (!scara_ef_busy(arm)) {
            if (!scara_move_joints(arm, FSM_HOME_J0_REV, FSM_HOME_J1_REV))
                fail("return command rejected");
            else enter(FSM_RETURN_HOME);
        }
        break;
    case FSM_RETURN_HOME:
        /* Remain busy until the bounded receive loop has discarded the whole
         * backlog. Otherwise a command received during motion could start the
         * next cycle when the receive budget is smaller than the FIFO. */
        if (scara_joints_settled(arm) &&
            HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO1) == 0U) {
            enter(FSM_READY);
            notify(FSM_CAN_DONE_ID);
        }
        break;
    case FSM_BAD_STATE:
        break; /* Only reset can re-establish the manually known lift zero. */
    }
    send_status(HAL_GetTick());
}
void scara_fsm_tick(void) { end_effector_tick(); }
#endif
