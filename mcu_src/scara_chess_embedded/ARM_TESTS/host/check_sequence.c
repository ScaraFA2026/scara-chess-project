/* The real sequence with fake actuators; validates ordering, not motor physics,
 * pulse timing, CAN encoding, or actual magnetic pickup/release. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "sequence_hal.h"
#include "../src/arm_tests.c"

GPIO_TypeDef host_gpio_a = {0}, host_gpio_b = {1}, host_gpio_c = {2};
static uint32_t clock_ms;
static GPIO_PinState button_level[2];
static uint16_t output_level[3];
static bool j2_active, j2_fault, qdd_fault, qdd_captured;
static bool joint_settled[2], accept_j2, accept_qdd, accept_begin;
static bool init_j2_ok, init_qdd_ok;
static float j2_position, j2_target;
static unsigned j2_runs, qdd_runs, j2_ticks;
typedef enum { BEGIN, MOVE_Z, MAGNET, MOVE_XY, HALT_Z, STOP_XY } EventKind;
typedef struct { EventKind kind; float a, b; } Event;
static Event events[100];
static unsigned event_count;

static void record(EventKind kind, float a, float b)
{
    assert(event_count < sizeof events / sizeof events[0]);
    events[event_count++] = (Event){kind, a, b};
}

uint32_t HAL_GetTick(void) { return clock_ms; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == GPIOB);
    assert(pin == BUTTON1_Pin || pin == BUTTON2_Pin);
    return button_level[pin == BUTTON1_Pin ? 0 : 1];
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState value)
{
    if (value == GPIO_PIN_SET) output_level[port->id] |= pins;
    else output_level[port->id] &= (uint16_t)~pins;
    if (port == ELECTRO_MAGNET_TOGGLE_GPIO_Port &&
        (pins & ELECTRO_MAGNET_TOGGLE_Pin)) record(MAGNET, value, 0);
}

bool arm_j2_init(void) { return init_j2_ok; }
bool arm_qdd_init(void) { return init_qdd_ok; }
bool arm_qdd_begin(void)
{
    if (!accept_begin) return false;
    record(BEGIN, 0, 0);
    qdd_captured = false;
    joint_settled[0] = joint_settled[1] = false;
    return true;
}
void arm_qdd_run(void) { ++qdd_runs; }
bool arm_qdd_ready(void) { return qdd_captured; }
bool arm_qdd_settled(void) { return joint_settled[0] && joint_settled[1]; }
bool arm_qdd_failed(void) { return qdd_fault; }
bool arm_qdd_move_relative(float j0, float j1)
{
    if (!accept_qdd) return false;
    record(MOVE_XY, j0, j1);
    joint_settled[0] = joint_settled[1] = false;
    return true;
}
void arm_qdd_stop(void) { record(STOP_XY, 0, 0); }
bool arm_j2_move_to(float height)
{
    if (!accept_j2) return false;
    assert(!j2_active);
    record(MOVE_Z, height, 0);
    j2_target = height;
    j2_active = true;
    return true;
}
void arm_j2_run(void) { ++j2_runs; }
void arm_j2_tick(void) { ++j2_ticks; }
bool arm_j2_busy(void) { return j2_active; }
bool arm_j2_failed(void) { return j2_fault; }
float arm_j2_height(void) { return j2_position; }
void arm_j2_halt(void) { j2_active = false; record(HALT_Z, 0, 0); }

/* Advance the independent 1 ms hook, then call the 20 ms foreground pass. */
static void pass(void)
{
    for (unsigned i = 0; i < 20; ++i) {
        ++clock_ms;
        arm_tests_tick();
    }
    arm_tests_run();
}
static void passes(unsigned count) { while (count--) pass(); }
static void press(unsigned button)
{
    button_level[button] = GPIO_PIN_RESET;
    pass();
    pass();
}
static void release(unsigned button)
{
    button_level[button] = GPIO_PIN_SET;
    pass();
    pass();
}
static void finish_z(void)
{
    assert(j2_active);
    j2_position = j2_target;
    j2_active = false;
    pass();
}
static void settings(void)
{
    down_height = 20.0f;
    up_height = 5.0f;
    j0_rev = 0.1f;
    j1_rev = -0.2f;
}
static void reset(bool held_at_boot)
{
    clock_ms = 0;
    button_level[0] = held_at_boot ? GPIO_PIN_RESET : GPIO_PIN_SET;
    button_level[1] = GPIO_PIN_SET;
    memset(output_level, 0, sizeof output_level);
    j2_active = j2_fault = qdd_fault = qdd_captured = false;
    joint_settled[0] = joint_settled[1] = false;
    accept_j2 = accept_qdd = accept_begin = init_j2_ok = init_qdd_ok = true;
    j2_position = j2_target = 0;
    j2_runs = qdd_runs = j2_ticks = event_count = 0;
    down_height = up_height = j0_rev = j1_rev = 0;
    arm_tests_init();
    assert(stage == ARM_WAITING);
    assert(!magnet_on);
    assert(!(output_level[GPIOB->id] & ELECTRO_MAGNET_TOGGLE_Pin));
    assert(output_level[GPIOA->id] & STEP_J2_EN_Pin);
    assert(output_level[GPIOB->id] & STEP_EF_EN_Pin);
    /* Ignore deliberate startup OFF; subsequent events describe only the cycle. */
    event_count = 0;
}
static void begin(void)
{
    settings();
    press(0);
    assert(stage == ARM_CAPTURE_START);
    release(0);
}
static void capture(void)
{
    qdd_captured = true;
    joint_settled[0] = joint_settled[1] = true;
    pass();
    assert(stage == ARM_LOWER_PICKUP);
}
static void to_pickup(void)
{
    begin();
    capture();
    finish_z();
    assert(stage == ARM_PICKUP_DWELL && magnet_on);
}
static void expect_event(unsigned index, EventKind kind, float a, float b)
{
    assert(index < event_count);
    assert(events[index].kind == kind);
    assert(fabsf(events[index].a - a) < 0.000001f);
    assert(fabsf(events[index].b - b) < 0.000001f);
}

static void check_configuration(void)
{
    /* Rejected values must not start CAN capture, motion or magnet activation. */
    static const float invalid[][4] = {
        {0, 0, 0, 0}, {5, 5, 0, 0}, {5, 6, 0, 0}, {5, -1, 0, 0},
        {ARM_J2_MAX_DEPTH_MM + 1, 0, 0, 0}, {NAN, 0, 0, 0},
        {5, NAN, 0, 0}, {5, 0, NAN, 0}, {5, 0, 0, INFINITY},
        {5, 0, ARM_QDD_MAX_RELATIVE_REV + 1, 0},
        {5, 0, 0, -ARM_QDD_MAX_RELATIVE_REV - 1}
    };
    for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        reset(false);
        down_height = invalid[i][0]; up_height = invalid[i][1];
        j0_rev = invalid[i][2]; j1_rev = invalid[i][3];
        press(0);
        assert(stage == ARM_WAITING && event_count == 0 && !magnet_on);
    }
}

static void check_buttons(void)
{
    reset(true);
    settings();
    passes(10);
    assert(stage == ARM_WAITING && event_count == 0);
    release(0);
    /* A one-sample pulse never passes debounce. */
    button_level[0] = GPIO_PIN_RESET; pass();
    button_level[0] = GPIO_PIN_SET; passes(3);
    assert(stage == ARM_WAITING && event_count == 0);
    press(0);
    assert(stage == ARM_CAPTURE_START && event_count == 1);
    passes(10);
    assert(event_count == 1);
    /* A held halt input prevents a start even after the start button edge. */
    reset(false); settings(); press(1); press(0);
    assert(stage == ARM_WAITING && event_count == 0);
}

static void check_success(bool wrap_clock)
{
    reset(false);
    if (wrap_clock) clock_ms = UINT32_MAX - 300U;
    begin();
    passes(3);
    assert(stage == ARM_CAPTURE_START && event_count == 1);
    qdd_captured = true; joint_settled[0] = true;
    pass();
    assert(stage == ARM_CAPTURE_START); /* Both must settle before lowering. */
    joint_settled[1] = true; pass();
    assert(stage == ARM_LOWER_PICKUP);
    passes(3);
    assert(!magnet_on && event_count == 2);
    finish_z();
    assert(stage == ARM_PICKUP_DWELL && magnet_on);
    unsigned service_j2 = j2_runs, service_qdd = qdd_runs, service_tick = j2_ticks;
    /* Edits during a run must not alter the captured settings. */
    down_height = 40; up_height = 15; j0_rev = -0.6f; j1_rev = 0.8f;
    /* Consume a press while busy, then hold it through completion. */
    press(0);
    passes((ARM_MAGNET_PICKUP_MS - 40U) / 20U - 1U);
    assert(stage == ARM_PICKUP_DWELL);
    assert(j2_runs > service_j2 && qdd_runs > service_qdd && j2_ticks > service_tick);
    pass();
    assert(stage == ARM_RAISE_PICKUP && j2_target == 5);
    passes(3);
    assert(event_count == 4); /* No planar motion until Z has completed. */
    finish_z();
    assert(stage == ARM_TRANSFER);
    joint_settled[0] = true; passes(3);
    assert(stage == ARM_TRANSFER && event_count == 5);
    joint_settled[1] = true; pass();
    assert(stage == ARM_LOWER_PLACE && j2_target == 20);
    passes(3);
    assert(magnet_on);
    finish_z();
    assert(stage == ARM_RELEASE_DWELL && !magnet_on);
    service_j2 = j2_runs; service_qdd = qdd_runs;
    passes(ARM_MAGNET_RELEASE_MS / 20U - 1U);
    assert(stage == ARM_RELEASE_DWELL);
    assert(j2_runs > service_j2 && qdd_runs > service_qdd);
    pass();
    assert(stage == ARM_RAISE_HOME && j2_target == 0);
    passes(3);
    assert(event_count == 8); /* Return joints only after Z is at startup 0. */
    finish_z();
    assert(stage == ARM_RETURN_HOME && j2_position == 0);
    joint_settled[0] = true; passes(3);
    assert(stage == ARM_RETURN_HOME);
    joint_settled[1] = true; pass();
    assert(stage == ARM_COMPLETE && !magnet_on && event_count == 9);
    expect_event(0, BEGIN, 0, 0);
    expect_event(1, MOVE_Z, 20, 0);
    expect_event(2, MAGNET, 1, 0);
    expect_event(3, MOVE_Z, 5, 0);
    expect_event(4, MOVE_XY, 0.1f, -0.2f);
    expect_event(5, MOVE_Z, 20, 0);
    expect_event(6, MAGNET, 0, 0);
    expect_event(7, MOVE_Z, 0, 0);
    expect_event(8, MOVE_XY, 0, 0);
    service_qdd = qdd_runs;
    passes(20);
    assert(stage == ARM_COMPLETE && event_count == 9 && qdd_runs > service_qdd);
    release(0);
    assert(event_count == 9);
    press(0);
    assert(stage == ARM_CAPTURE_START && event_count == 10);
    assert(cycle_down == 40 && cycle_up == 15 && cycle_j0 == -0.6f && cycle_j1 == 0.8f);
}

static void check_faults(void)
{
    for (unsigned kind = 0; kind < 3; ++kind) {
        reset(false); to_pickup();
        if (kind == 0) { j2_fault = true; pass(); }
        else if (kind == 1) { qdd_fault = true; pass(); }
        else press(1);
        assert(stage == ARM_FAILED && magnet_on);
        assert(output_level[GPIOB->id] & ELECTRO_MAGNET_TOGGLE_Pin);
        expect_event(event_count - 2, HALT_Z, 0, 0);
        expect_event(event_count - 1, STOP_XY, 0, 0);
        unsigned frozen = event_count;
        release(0); release(1); press(0); passes(100);
        assert(stage == ARM_FAILED && event_count == frozen && magnet_on);
    }
    reset(false); begin();
    accept_j2 = false; qdd_captured = true;
    joint_settled[0] = joint_settled[1] = true; pass();
    assert(stage == ARM_FAILED && !magnet_on);
    reset(false); to_pickup();
    passes(ARM_MAGNET_PICKUP_MS / 20U);
    accept_qdd = false; finish_z();
    assert(stage == ARM_FAILED && magnet_on);
    reset(false); settings(); accept_begin = false; press(0);
    assert(stage == ARM_FAILED && !magnet_on);
    reset(false); init_j2_ok = false; arm_tests_init();
    assert(stage == ARM_FAILED && !magnet_on);
    reset(false); init_qdd_ok = false; arm_tests_init();
    assert(stage == ARM_FAILED && !magnet_on);
}

int main(void)
{
    check_configuration();
    check_buttons();
    check_success(false);
    check_success(true);
    check_faults();
    puts("PASS: ARM sequence ordering, configuration, debounce, simultaneous-joint completion, "
         "dwell service, snapshots, clock rollover, return, restart and retained-magnet faults.");
    return 0;
}
