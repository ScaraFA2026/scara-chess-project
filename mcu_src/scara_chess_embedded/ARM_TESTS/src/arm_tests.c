#include "arm_tests.h"

/* ==================== DEMO TUNING ====================
 * Manually put J2 at the top (height 0) BEFORE reset/power-up.
 * Example units only: down_height = 20 means 20 mm below that top;
 * up_height = 0 returns to the top for the loaded transfer.
 * j0_rev/j1_rev are signed RELATIVE QDD output revolutions, not angles.
 * Set down_height > up_height >= 0 before running; an unconfigured
 * cycle with both heights at zero is refused without moving.
 * Set J2's down polarity in include/arm_tests.h for your wiring.
 */
float down_height = 70.0f; //70
float up_height = 0.0f;
float j0_rev = -0.15f;
float j1_rev = -0.15f;

#if ARM_TEST_MODE
#include "main.h"
#include "arm_j2.h"
#include "arm_qdd.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#if ARM_PICK_PLACE_TEST
typedef enum {
    ARM_WAITING, ARM_CAPTURE_START, ARM_LOWER_PICKUP, ARM_PICKUP_DWELL,
    ARM_RAISE_PICKUP, ARM_TRANSFER, ARM_LOWER_PLACE, ARM_RELEASE_DWELL,
    ARM_RAISE_HOME, ARM_RETURN_HOME, ARM_COMPLETE, ARM_FAILED
} ArmStage;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState sample, stable;
    uint32_t changed_at;
} ArmButton;

static ArmStage stage;
static ArmButton buttons[2];
static uint32_t phase_started;
static bool magnet_on;
/* Snapshot at each new cycle: live debugger edits cannot change an active move. */
static float cycle_down, cycle_up, cycle_j0, cycle_j1;

static void magnet_set(bool on)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    magnet_on = on;
}

static bool button_pressed(ArmButton *button, uint32_t now)
{
    GPIO_PinState sample = HAL_GPIO_ReadPin(button->port, button->pin);
    if (sample != button->sample) {
        button->sample = sample;
        button->changed_at = now;
    }
    if (sample != button->stable && now - button->changed_at >= 20U) {
        button->stable = sample;
        return sample == GPIO_PIN_RESET;
    }
    return false;
}

static void fail(const char *reason)
{
    if (stage == ARM_FAILED) return;
    stage = ARM_FAILED;
    arm_j2_halt();
    arm_qdd_stop();
    /* Never intentionally drop a carried piece on an unrelated motion fault. */
    printf("ARM FAIL: %s. Motion halted; magnet %s. Reset after repositioning J2 at 0.\r\n",
           reason, magnet_on ? "remains ON" : "OFF");
}

static bool capture_settings(void)
{
    cycle_down = down_height;
    cycle_up = up_height;
    cycle_j0 = j0_rev;
    cycle_j1 = j1_rev;
    if (!isfinite(cycle_down) || !isfinite(cycle_up) ||
        !isfinite(cycle_j0) || !isfinite(cycle_j1) ||
        cycle_up < 0 || cycle_down <= cycle_up ||
        cycle_down > ARM_J2_MAX_DEPTH_MM ||
        fabsf(cycle_j0) > ARM_QDD_MAX_RELATIVE_REV ||
        fabsf(cycle_j1) > ARM_QDD_MAX_RELATIVE_REV) {
        printf("ARM: tune down_height > up_height >= 0 (mm), within the configured depth bound; "
               "j0_rev/j1_rev must be finite and within the relative-revolution bound. No cycle started.\r\n");
        return false;
    }
    return true;
}

static void move_j2(float depth, ArmStage next, const char *message)
{
    if (!arm_j2_move_to(depth)) {
        fail("J2 command rejected");
        return;
    }
    stage = next;
    printf("ARM: %s\r\n", message);
}

static void move_joints(float j0, float j1, ArmStage next, const char *message)
{
    if (!arm_qdd_move_relative(j0, j1)) {
        fail("QDD command rejected");
        return;
    }
    stage = next;
    printf("ARM: %s\r\n", message);
}
#endif

void arm_tests_init(void)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEP_EF_EN_GPIO_Port, STEP_EF_EN_Pin, GPIO_PIN_SET);
    /* SPI3 is shared with the unused OLEDs and EF driver. Deselect all of them. */
    HAL_GPIO_WritePin(GPIOC, CS_J2_SETUP_Pin | CS_SCREEN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, STEP_EF_CS_Pin | CS_SCREEN2_Pin | CS_SCREEN3_Pin,
                      GPIO_PIN_SET);
#if ARM_PICK_PLACE_TEST
    stage = ARM_WAITING;
    magnet_on = false;
    buttons[0] = (ArmButton){.port = BUTTON1_GPIO_Port, .pin = BUTTON1_Pin};
    buttons[1] = (ArmButton){.port = BUTTON2_GPIO_Port, .pin = BUTTON2_Pin};
    for (unsigned i = 0; i < 2; ++i) {
        /* A button held during reset must be released and pressed again. */
        buttons[i].sample = HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin);
        buttons[i].stable = buttons[i].sample;
        buttons[i].changed_at = HAL_GetTick();
    }
    if (!arm_j2_init() || !arm_qdd_init()) {
        fail("interface initialization");
        return;
    }
    printf("ARM: manually set startup J2 height 0 before reset. "
           "Button 1 starts one pick/place/return cycle; Button 2 halts.\r\n");
    printf("ARM: heights are mm down from startup; j0_rev/j1_rev are relative output revolutions.\r\n");
#else
    printf("ARM: no test selected (ARM_PICK_PLACE_TEST=0).\r\n");
#endif
}

void arm_tests_run(void)
{
#if ARM_PICK_PLACE_TEST
    if (stage == ARM_FAILED) return;
    uint32_t now = HAL_GetTick();
    bool start = button_pressed(&buttons[0], now);
    bool abort = button_pressed(&buttons[1], now);
    if (abort && stage != ARM_WAITING) {
        fail("Button 2 halt");
        return;
    }
    arm_j2_run();
    arm_qdd_run(); /* Keep BOTH QDD watchdogs fed during every vertical/dwell phase. */
    if (arm_j2_failed() || arm_qdd_failed()) {
        fail("actuator fault or timeout");
        return;
    }
    switch (stage) {
    case ARM_WAITING:
    case ARM_COMPLETE:
        /* Do not queue presses received while busy, or repeat a held press. */
        if (start && !abort && buttons[1].stable == GPIO_PIN_SET && capture_settings()) {
            if (!arm_qdd_begin()) {
                fail("starting-position capture");
                return;
            }
            stage = ARM_CAPTURE_START;
            printf("ARM: capturing both starting joint positions.\r\n");
        }
        break;
    case ARM_CAPTURE_START:
        if (arm_qdd_ready() && arm_qdd_settled())
            move_j2(cycle_down, ARM_LOWER_PICKUP, "lowering to pickup height");
        break;
    case ARM_LOWER_PICKUP:
        if (!arm_j2_busy()) {
            magnet_set(true);
            phase_started = HAL_GetTick();
            stage = ARM_PICKUP_DWELL;
            printf("ARM: magnet ON; waiting for pickup.\r\n");
        }
        break;
    case ARM_PICKUP_DWELL:
        if (now - phase_started >= ARM_MAGNET_PICKUP_MS)
            move_j2(cycle_up, ARM_RAISE_PICKUP, "raising piece to transfer height");
        break;
    case ARM_RAISE_PICKUP:
        if (!arm_j2_busy())
            move_joints(cycle_j0, cycle_j1, ARM_TRANSFER, "moving J0 and J1 together to placement");
        break;
    case ARM_TRANSFER:
        if (arm_qdd_settled())
            move_j2(cycle_down, ARM_LOWER_PLACE, "lowering to the same pickup depth for placement");
        break;
    case ARM_LOWER_PLACE:
        if (!arm_j2_busy()) {
            magnet_set(false);
            phase_started = HAL_GetTick();
            stage = ARM_RELEASE_DWELL;
            printf("ARM: magnet OFF; holding position for %lu ms before lifting.\r\n",
                   (unsigned long)ARM_MAGNET_RELEASE_MS);
        }
        break;
    case ARM_RELEASE_DWELL:
        if (now - phase_started >= ARM_MAGNET_RELEASE_MS)
            move_j2(0.0f, ARM_RAISE_HOME, "raising empty end effector to startup height 0");
        break;
    case ARM_RAISE_HOME:
        if (!arm_j2_busy())
            move_joints(0.0f, 0.0f, ARM_RETURN_HOME, "returning both joints to their starting positions");
        break;
    case ARM_RETURN_HOME:
        if (arm_qdd_settled()) {
            stage = ARM_COMPLETE;
            printf("ARM COMPLETE: J2 at 0, joints returned, magnet OFF. "
                   "Holding position; a new Button 1 press starts another cycle.\r\n");
        }
        break;
    case ARM_FAILED:
        break;
    }
#endif
}

void arm_tests_tick(void)
{
#if ARM_PICK_PLACE_TEST
    arm_j2_tick();
#endif
}
#endif
