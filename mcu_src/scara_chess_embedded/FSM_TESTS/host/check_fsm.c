/* Production motion sequence with deterministic time, buttons, CAN and actuator
 * doubles. This checks orchestration, not pulse timing or mechanical safety. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fsm_hal.h"
#include "../../Core/Src/scara_fsm.c"

GPIO_TypeDef host_gpio_a = {0}, host_gpio_b = {1}, host_gpio_c = {2};
FDCAN_HandleTypeDef hfdcan1;
SPI_HandleTypeDef hspi3;
static Scara_t robot;
static uint32_t clock_ms;
static GPIO_PinState button_level[2];
#define PRESSED_LEVEL (FSM_BUTTON_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define RELEASED_LEVEL (FSM_BUTTON_ACTIVE_HIGH ? GPIO_PIN_RESET : GPIO_PIN_SET)
static bool init_ok, home_ok, move_ok, pickup_ok, place_ok;
static bool homed, joint_done[2], ef_active, actuator_failed, magnet;
static float height, ef_destination;
static unsigned service_count, tick_count, halt_count;
static bool expect_halt_before_service;
typedef enum { EV_HOME, EV_XY, EV_Z, EV_PICKUP, EV_PLACE, EV_HALT } EventKind;
typedef struct { EventKind kind; float a, b, c; } Event;
static Event events[256];
static unsigned event_count;
static uint32_t tx_ids[4096];
static unsigned tx_count;
static bool tx_available, tx_success, rx_error, rx_lost;
typedef struct { FDCAN_RxHeaderTypeDef header; uint8_t data[64]; } RxFrame;
static RxFrame rx_queue[32];
static unsigned rx_head, rx_tail;

static void record(EventKind kind, float a, float b, float c)
{
    assert(event_count < sizeof events / sizeof events[0]);
    events[event_count++] = (Event){kind, a, b, c};
}
static bool close_float(float a, float b) { return fabsf(a - b) < 0.00001f; }
uint32_t HAL_GetTick(void) { return clock_ms; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GPIOB && (pin == BUTTON1_Pin || pin == BUTTON2_Pin));
    return button_level[pin == BUTTON1_Pin ? 0 : 1];
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level)
{
    if (port == ELECTRO_MAGNET_TOGGLE_GPIO_Port && pin == ELECTRO_MAGNET_TOGGLE_Pin)
        magnet = level == GPIO_PIN_SET;
}
bool host_fdcan_get_flag(void) { return rx_lost; }
void host_fdcan_clear_flag(void) { rx_lost = false; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *handle, uint32_t fifo)
{
    assert(handle == &hfdcan1 && fifo == FDCAN_RX_FIFO1);
    return rx_tail - rx_head;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                        FDCAN_RxHeaderTypeDef *header, uint8_t *bytes)
{
    assert(handle == &hfdcan1 && fifo == FDCAN_RX_FIFO1 && rx_head < rx_tail);
    if (rx_error) return HAL_ERROR;
    *header = rx_queue[rx_head].header;
    memcpy(bytes, rx_queue[rx_head++].data, 64);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *handle)
{
    assert(handle == &hfdcan1);
    return tx_available ? 1U : 0U;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,
                                              FDCAN_TxHeaderTypeDef *header, uint8_t *bytes)
{
    (void)bytes;
    assert(handle == &hfdcan1 && header->IdType == FDCAN_STANDARD_ID);
    assert(header->TxFrameType == FDCAN_DATA_FRAME);
    if (!tx_success) return HAL_ERROR;
    assert(tx_count < sizeof tx_ids / sizeof tx_ids[0]);
    tx_ids[tx_count++] = header->Identifier;
    return HAL_OK;
}
Scara_t *scara_init(void) { return init_ok ? &robot : NULL; }
void scara_run(Scara_t *scara)
{
    assert(scara == &robot);
    if (expect_halt_before_service) {
        /* Servicing an expired pickup must not start its next lift/rotation phase. */
        assert(halt_count == 1 && !ef_active);
        assert(event_count > 0 && events[event_count - 1].kind == EV_HALT);
        expect_halt_before_service = false;
    }
    ++service_count;
}
bool scara_home_start(Scara_t *scara)
{
    assert(scara == &robot);
    if (!home_ok) return false;
    homed = false;
    joint_done[0] = joint_done[1] = false;
    record(EV_HOME, 0, 0, 0);
    return true;
}
bool scara_homed(const Scara_t *scara) { assert(scara == &robot); return homed; }
bool scara_failed(const Scara_t *scara) { assert(scara == &robot); return actuator_failed; }
bool scara_joints_settled(const Scara_t *scara)
{
    assert(scara == &robot);
    return joint_done[0] && joint_done[1];
}
bool scara_move_joints(Scara_t *scara, float j0, float j1)
{
    assert(scara == &robot && !ef_active);
    assert(height <= FSM_CARRY_DEPTH_MM + 0.00001f);
    if (!move_ok) return false;
    record(EV_XY, j0, j1, height);
    joint_done[0] = joint_done[1] = false;
    return true;
}
bool scara_move_height(Scara_t *scara, float target)
{
    assert(scara == &robot && !ef_active);
    if (!move_ok) return false;
    record(EV_Z, target, 0, 0);
    ef_destination = target;
    ef_active = true;
    return true;
}
bool scara_pickup(Scara_t *scara, float pick, float carry, float rotate)
{
    assert(scara == &robot && !ef_active && joint_done[0] && joint_done[1]);
    if (!pickup_ok) return false;
    record(EV_PICKUP, pick, carry, rotate);
    ef_destination = carry;
    ef_active = true;
    magnet = true;
    return true;
}
bool scara_place(Scara_t *scara, float place, float ret)
{
    assert(scara == &robot && !ef_active && joint_done[0] && joint_done[1]);
    if (!place_ok) return false;
    record(EV_PLACE, place, ret, 0);
    ef_destination = ret;
    ef_active = true;
    magnet = false;
    return true;
}
bool scara_ef_busy(Scara_t *scara) { assert(scara == &robot); return ef_active; }
void scara_halt(Scara_t *scara)
{
    assert(scara == &robot);
    ++halt_count;
    ef_active = false;
    record(EV_HALT, 0, 0, 0);
}
bool scara_targets_valid(float j0, float j1)
{
    return isfinite(j0) && isfinite(j1) && fabsf(j0) <= 1.0f && fabsf(j1) <= 1.0f;
}
float scara_height(const Scara_t *scara) { assert(scara == &robot); return height; }
void end_effector_tick(void) { ++tick_count; }

static MotionCommand_t command(void)
{
    return (MotionCommand_t){.pick_j0_rev = 0.10f, .pick_j1_rev = -0.20f,
        .pick_depth_mm = 70, .place_j0_rev = -0.15f, .place_j1_rev = 0.25f,
        .place_depth_mm = 65, .rotation_deg = 90};
}
static void pass(void)
{
    for (unsigned i = 0; i < 20; ++i) { ++clock_ms; scara_fsm_tick(); }
    run_fsm();
}
static void passes(unsigned count) { while (count--) pass(); }
static void press(unsigned button)
{
    button_level[button] = PRESSED_LEVEL;
    passes(3);
}
static void release(unsigned button)
{
    button_level[button] = RELEASED_LEVEL;
    passes(3);
}
static void expect_state(State_t expected)
{
    assert(scara_fsm_state() == expected);
}
static void await_state(State_t expected)
{
    for (unsigned i = 0; i < 10 && scara_fsm_state() != expected; ++i) pass();
    expect_state(expected);
}
static void reset(bool held_start)
{
    clock_ms = 0;
    button_level[0] = held_start ? PRESSED_LEVEL : RELEASED_LEVEL;
    button_level[1] = RELEASED_LEVEL;
    init_ok = home_ok = move_ok = pickup_ok = place_ok = true;
    tx_available = tx_success = true;
    homed = ef_active = actuator_failed = magnet = rx_error = rx_lost = false;
    joint_done[0] = joint_done[1] = false;
    height = ef_destination = 0;
    event_count = tx_count = rx_head = rx_tail = 0;
    service_count = tick_count = halt_count = 0;
    expect_halt_before_service = false;
    /* Each test reset simulates a full MCU reboot, not a second init call. */
    initialized = false;
    arm = NULL;
    state = FSM_WAIT;
    scara_fsm_init();
}
static void begin_homing(void);
static void ready(bool held_start)
{
    reset(held_start);
    begin_homing();
    assert(event_count == 1 && events[0].kind == EV_HOME);
    passes(3);
    expect_state(FSM_HOMING);
    homed = true;
    joint_done[0] = joint_done[1] = true;
    await_state(FSM_READY);
    event_count = 0;
}
static void finish_ef(void)
{
    assert(ef_active);
    height = ef_destination;
    ef_active = false;
    pass();
}
static void finish_xy(void)
{
    joint_done[0] = joint_done[1] = true;
    pass();
}
static unsigned events_of(EventKind kind)
{
    unsigned count = 0;
    for (unsigned i = 0; i < event_count; ++i) count += events[i].kind == kind;
    return count;
}
static const Event *event_of(EventKind kind, unsigned ordinal)
{
    for (unsigned i = 0; i < event_count; ++i)
        if (events[i].kind == kind && ordinal-- == 0) return &events[i];
    assert(!"missing event");
    return NULL;
}
static void queue_frame(uint32_t id, uint32_t dlc, const float *payload, unsigned floats)
{
    assert(rx_tail < sizeof rx_queue / sizeof rx_queue[0] && floats <= 16);
    RxFrame *frame = &rx_queue[rx_tail++];
    memset(frame, 0, sizeof *frame);
    frame->header.Identifier = id;
    frame->header.IdType = FDCAN_STANDARD_ID;
    frame->header.RxFrameType = FDCAN_DATA_FRAME;
    frame->header.FDFormat = FDCAN_FD_CAN;
    frame->header.DataLength = dlc;
    if (floats) memcpy(frame->data, payload, floats * sizeof(float));
}

static void begin_homing(void)
{
    if (scara_fsm_state() == FSM_WAIT) {
        queue_frame(FSM_CAN_HOME_ID, FDCAN_DLC_BYTES_1, NULL, 0);
        pass();
    }
    await_state(FSM_HOMING);
}
static void start_cycle(void)
{
    MotionCommand_t cmd = command();
    assert(scara_fsm_submit(&cmd));
    await_state(FSM_RAISE_START);
    /* Submission captures the values, so later caller edits cannot retarget it. */
    memset(&cmd, 0, sizeof cmd);
    passes(2);
    assert(events_of(EV_Z) == 1 && events_of(EV_XY) == 0);
}
static void reach_pickup(void)
{
    start_cycle();
    finish_ef();
    await_state(FSM_MOVE_PICK);
    joint_done[0] = true;
    passes(3);
    expect_state(FSM_MOVE_PICK);
    assert(events_of(EV_PICKUP) == 0);
    finish_xy();
    await_state(FSM_PICKUP);
}
static void check_success(bool wrap)
{
    ready(false);
    if (wrap) clock_ms = UINT32_MAX - 200U;
    reach_pickup();
    const Event *pick = event_of(EV_PICKUP, 0);
    assert(close_float(pick->a, 70) && close_float(pick->c, 90));
    const float carry = pick->b;
    assert(magnet);
    unsigned before = service_count;
    passes(30);
    expect_state(FSM_PICKUP);
    assert(service_count >= before + 30 && tick_count > 0);
    assert(events_of(EV_XY) == 1);
    finish_ef();
    await_state(FSM_MOVE_PLACE);
    const Event *move = event_of(EV_XY, 1);
    assert(close_float(move->a, -0.15f) && close_float(move->b, 0.25f));
    assert(close_float(move->c, carry));
    finish_xy();
    await_state(FSM_PLACE);
    assert(close_float(event_of(EV_PLACE, 0)->a, 65));
    before = service_count;
    passes(260); /* fake place remains busy through an entire release dwell */
    expect_state(FSM_PLACE);
    assert(service_count >= before + 260 && events_of(EV_XY) == 2);
    finish_ef();
    await_state(FSM_RETURN_HOME);
    finish_xy();
    await_state(FSM_READY);
    assert(!magnet && halt_count == 0);
    bool done_sent = false;
    for (unsigned i = 0; i < tx_count; ++i) done_sent |= tx_ids[i] == FSM_CAN_DONE_ID;
    assert(done_sent);
    assert(events_of(EV_HOME) == 0 && events_of(EV_PICKUP) == 1 && events_of(EV_PLACE) == 1);
    assert(events_of(EV_XY) == 3);
    assert(close_float(event_of(EV_XY, 0)->a, 0.10f));
    assert(close_float(event_of(EV_XY, 0)->b, -0.20f));
    unsigned completed_count = event_count;
    passes(10);
    assert(event_count == completed_count);
}
static void check_bad_commands(void)
{
    ready(false);
    assert(!scara_fsm_submit(NULL));
    for (unsigned field = 0; field < 7; ++field) {
        MotionCommand_t cmd = command();
        float *values[] = {&cmd.pick_j0_rev, &cmd.pick_j1_rev, &cmd.pick_depth_mm,
            &cmd.place_j0_rev, &cmd.place_j1_rev, &cmd.place_depth_mm, &cmd.rotation_deg};
        *values[field] = NAN;
        assert(!scara_fsm_submit(&cmd));
        *values[field] = INFINITY;
        assert(!scara_fsm_submit(&cmd));
    }
    MotionCommand_t cmd = command();
    cmd.pick_j0_rev = 2; assert(!scara_fsm_submit(&cmd));
    cmd = command(); cmd.place_j1_rev = -2; assert(!scara_fsm_submit(&cmd));
    cmd = command(); cmd.pick_depth_mm = -1; assert(!scara_fsm_submit(&cmd));
    cmd = command(); cmd.place_depth_mm = 201; assert(!scara_fsm_submit(&cmd));
    cmd = command(); cmd.rotation_deg = 361; assert(!scara_fsm_submit(&cmd));
    assert(event_count == 0 && !magnet);
    expect_state(FSM_READY);
}
static void check_busy_and_faults(void)
{
    reset(false);
    MotionCommand_t cmd = command();
    assert(!scara_fsm_submit(&cmd));
    ready(false);
    reach_pickup();
    assert(!scara_fsm_submit(&cmd));
    assert(magnet);
    actuator_failed = true;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1 && magnet);
    assert(tx_count && tx_ids[tx_count - 1] == FSM_CAN_FAULT_ID);
    unsigned serviced_before = service_count;
    scara_fsm_init(); /* Reinitialization is not a permitted fault reset. */
    passes(3);
    assert(service_count >= serviced_before + 3);
    expect_state(FSM_BAD_STATE);
    assert(!scara_fsm_submit(&cmd));
    queue_frame(3, FDCAN_DLC_BYTES_1, NULL, 0);
    passes(3);
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1); /* no automatic recovery or repeated halt requests */
    press(0);
    expect_state(FSM_BAD_STATE);
    ready(false);
    scara_fsm_halt();
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1);
}
static void check_rejections(void)
{
    ready(false);
    move_ok = false;
    MotionCommand_t cmd = command();
    (void)scara_fsm_submit(&cmd);
    passes(2);
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1 && !magnet);
    ready(false);
    start_cycle(); finish_ef(); await_state(FSM_MOVE_PICK);
    pickup_ok = false; finish_xy(); passes(2);
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_PICKUP) == 0 && halt_count == 1);
    ready(false);
    reach_pickup(); finish_ef(); await_state(FSM_MOVE_PLACE);
    place_ok = false; finish_xy(); passes(2);
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_PLACE) == 0 && magnet);
}
static void check_can(void)
{
    const float values[7] = {0.10f, -0.20f, 70, -0.15f, 0.25f, 65, 90};
    const uint32_t bad_dlc[] = {0, 1, 8, 9, 10, 11, 14, 15};
    for (unsigned i = 0; i < sizeof bad_dlc / sizeof bad_dlc[0]; ++i) {
        ready(false);
        queue_frame(5, bad_dlc[i], values, 7);
        passes(2);
        expect_state(FSM_READY);
        assert(event_count == 0);
    }
    ready(false);
    queue_frame(5, FDCAN_DLC_BYTES_32, values, 7);
    rx_queue[rx_tail - 1].data[31] = 1;
    passes(2); expect_state(FSM_READY); assert(event_count == 0);
    ready(false);
    queue_frame(5, FDCAN_DLC_BYTES_24, values, 6);
    pass(); await_state(FSM_RAISE_START);
    assert(events_of(EV_Z) == 1);
    finish_ef(); await_state(FSM_MOVE_PICK); finish_xy(); await_state(FSM_PICKUP);
    assert(close_float(event_of(EV_PICKUP, 0)->c, 0));
    ready(false);
    queue_frame(5, FDCAN_DLC_BYTES_32, values, 7);
    pass(); await_state(FSM_RAISE_START);
    finish_ef(); await_state(FSM_MOVE_PICK); finish_xy(); await_state(FSM_PICKUP);
    assert(close_float(event_of(EV_PICKUP, 0)->c, 90));
    queue_frame(8, FDCAN_DLC_BYTES_1, NULL, 0);
    pass(); expect_state(FSM_BAD_STATE); assert(magnet);
    ready(false);
    queue_frame(5, FDCAN_DLC_BYTES_24, values, 6);
    rx_queue[rx_tail - 1].header.IdType = FDCAN_EXTENDED_ID;
    pass(); expect_state(FSM_READY); assert(event_count == 0);
    ready(false);
    queue_frame(5, FDCAN_DLC_BYTES_24, values, 6);
    rx_queue[rx_tail - 1].header.RxFrameType = FDCAN_REMOTE_FRAME;
    pass(); expect_state(FSM_READY); assert(event_count == 0);
}

static void check_buttons_and_no_replay(void)
{
    ready(true);
    passes(10);
    expect_state(FSM_READY);
    assert(event_count == 0); /* held through startup/homing is not a new press */
    release(0);
    button_level[0] = PRESSED_LEVEL; pass();
    button_level[0] = RELEASED_LEVEL; passes(3);
    expect_state(FSM_READY);
    assert(event_count == 0); /* bounce shorter than debounce */
    press(0);
    await_state(FSM_RAISE_START);
    assert(events_of(EV_Z) == 1);
    passes(10);
    assert(events_of(EV_Z) == 1); /* held button never restarts the move */

    ready(false);
    reach_pickup();
    press(0); /* consume while busy, hold through completion */
    queue_frame(FSM_CAN_HOME_ID, FDCAN_DLC_BYTES_1, NULL, 0);
    pass();
    finish_ef(); await_state(FSM_MOVE_PLACE);
    finish_xy(); await_state(FSM_PLACE);
    finish_ef(); await_state(FSM_RETURN_HOME);
    finish_xy(); await_state(FSM_READY);
    unsigned finished = event_count;
    passes(10);
    expect_state(FSM_READY);
    assert(event_count == finished && events_of(EV_HOME) == 0);
    release(0); press(0);
    await_state(FSM_RAISE_START);
    assert(event_count > finished);

    /* A press first sampled in the final busy pass is still discarded even
     * when its debounce completes after the FSM has entered READY. */
    ready(false);
    reach_pickup();
    finish_ef(); await_state(FSM_MOVE_PLACE);
    finish_xy(); await_state(FSM_PLACE);
    finish_ef(); await_state(FSM_RETURN_HOME);
    button_level[0] = PRESSED_LEVEL;
    finish_xy(); await_state(FSM_READY);
    finished = event_count;
    passes(5);
    expect_state(FSM_READY);
    assert(event_count == finished);

    ready(false);
    reach_pickup();
    press(1);
    expect_state(FSM_BAD_STATE);
    assert(magnet && halt_count == 1);
    release(1); press(0);
    expect_state(FSM_BAD_STATE);
}
static void check_timeouts(void)
{
    reset(false);
    begin_homing();
    clock_ms += FSM_HOMING_TIMEOUT_MS + 1U;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1);
    ready(false);
    start_cycle();
    clock_ms += FSM_PHASE_TIMEOUT_MS + 1U;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1);
    ready(false);
    reach_pickup();
    clock_ms += FSM_PHASE_TIMEOUT_MS + 1U;
    expect_halt_before_service = true;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(!expect_halt_before_service); /* STOP retries still receive service. */
    assert(magnet && halt_count == 1);
}
static void check_receive_failures_and_startup(void)
{
    ready(false);
    reach_pickup();
    rx_lost = true;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(!rx_lost && magnet && halt_count == 1);
    ready(false);
    queue_frame(FSM_CAN_HOME_ID, FDCAN_DLC_BYTES_1, NULL, 0);
    rx_error = true;
    pass();
    expect_state(FSM_BAD_STATE);
    assert(halt_count == 1);
    ready(false);
    press(1); /* halt is honored in READY too, not only while moving */
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_Z) == 0 && events_of(EV_XY) == 0);
    MotionCommand_t cmd = command();
    assert(!scara_fsm_submit(&cmd));
    release(1); press(0);
    expect_state(FSM_BAD_STATE);

    reset(false);
    initialized = false; arm = NULL; state = FSM_WAIT;
    event_count = 0; init_ok = false;
    scara_fsm_init();
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_HOME) == 0 && events_of(EV_Z) == 0);
    reset(false);
    initialized = false; arm = NULL; state = FSM_WAIT;
    event_count = 0; home_ok = false;
    scara_fsm_init();
#if !FSM_AUTO_HOME
    queue_frame(FSM_CAN_HOME_ID, FDCAN_DLC_BYTES_1, NULL, 0);
    pass();
#endif
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_HOME) == 0);
    reset(false);
    initialized = false; arm = NULL; state = FSM_WAIT;
    event_count = 0; button_level[1] = PRESSED_LEVEL;
    scara_fsm_init();
    expect_state(FSM_BAD_STATE);
    assert(events_of(EV_HOME) == 0 && halt_count == 1);
}
static void check_busy_can_backlog(void)
{
    ready(false);
    reach_pickup(); finish_ef(); await_state(FSM_MOVE_PLACE);
    finish_xy(); await_state(FSM_PLACE);
    finish_ef(); await_state(FSM_RETURN_HOME);
    const float values[6] = {0.10f, -0.20f, 70, -0.15f, 0.25f, 65};
    /* Three queued frames fit the STM32G4 hardware receive FIFO. A configured
     * drain budget below the FIFO depth must still discard commands received
     * during a cycle instead of replaying them once return-home completes. */
    for (unsigned i = 0; i < 3; ++i)
        queue_frame(FSM_CAN_MOVE_ID, FDCAN_DLC_BYTES_24, values, 6);
    finish_xy();
    passes(5);
    expect_state(FSM_READY);
    assert(events_of(EV_Z) == 1);
}
static void check_notification_backpressure(void)
{
    reset(false);
    begin_homing();
    tx_available = false;
    homed = true;
    joint_done[0] = joint_done[1] = true;
    await_state(FSM_READY);
    unsigned before = tx_count;
    passes(30);
    assert(tx_count == before);
    tx_available = true;
    passes(30);
    assert(tx_count > before);
    bool sent_homed = false;
    for (unsigned i = before; i < tx_count; ++i) sent_homed |= tx_ids[i] == FSM_CAN_HOMED_ID;
    assert(sent_homed);
}
int main(void)
{
    check_success(false);
    check_success(true);
    check_bad_commands();
    check_busy_and_faults();
    check_rejections();
    check_can();
    check_buttons_and_no_replay();
    check_timeouts();
    check_notification_backpressure();
    check_busy_can_backlog();
    check_receive_failures_and_startup();
    puts("Motion FSM host checks passed.");
    return 0;
}
