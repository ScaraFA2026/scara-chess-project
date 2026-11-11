#include "tests.h"

#if END_EFFECTOR_TEST_MODE
#include "end_effector.h"
#include <stdio.h>

extern SPI_HandleTypeDef hspi3;
extern TIM_HandleTypeDef htim1;

float ef_demo_pickup_depth_mm = 70.0f;
float ef_demo_carry_depth_mm = 0.0f;
float ef_demo_rotation_degrees = 90.0f;

typedef enum {
    DEMO_EMPTY, DEMO_PICKING, DEMO_HOLDING, DEMO_PLACING, DEMO_STOPPED
} DemoState;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState sample, stable;
    uint32_t changed_at;
} DemoButton;

static EndEffector_t *effector;
static DemoState state;
static DemoButton buttons[2];

static bool button_pressed(DemoButton *button, uint32_t now)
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

static void stop_demo(const char *reason)
{
    state = DEMO_STOPPED;
    printf("EF DEMO: %s. Motion stopped; magnet %s. Reset with lift at manual zero to retry.\r\n",
           reason, end_effector_magnet_is_on(effector) ? "ON" : "OFF");
}

void end_effector_demo_init(void)
{
    state = DEMO_EMPTY;
    buttons[0] = (DemoButton){.port = BUTTON1_GPIO_Port, .pin = BUTTON1_Pin};
    buttons[1] = (DemoButton){.port = BUTTON2_GPIO_Port, .pin = BUTTON2_Pin};
    for (unsigned i = 0; i < 2; ++i) {
        /* Held buttons must be released and freshly pressed after startup. */
        buttons[i].sample = HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin);
        buttons[i].stable = buttons[i].sample;
        buttons[i].changed_at = HAL_GetTick();
    }
    effector = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    if (effector == NULL) {
        state = DEMO_STOPPED;
        printf("EF DEMO: initialization failed. No command accepted; reset to retry.\r\n");
        return;
    }
    printf("EF DEMO: NEMA 17 lift zero is the manually established startup height.\r\n"
           "Button 1: pickup/lift/rotate, then hold. Next press: lower/release/raise.\r\n"
           "Button 2: latched halt, preserving magnet state. No planar joint commands.\r\n");
}

void end_effector_demo_run(void)
{
    if (state == DEMO_STOPPED) return;
    uint32_t now = HAL_GetTick();
    bool start = button_pressed(&buttons[0], now);
    bool halt = button_pressed(&buttons[1], now);
    if (halt) {
        end_effector_halt(effector);
        stop_demo("Button 2 halt");
        return;
    }

    /* Sample busy before servicing completion, so a press received during a
     * command is discarded even if that command completes in this pass. */
    bool was_running = state == DEMO_PICKING || state == DEMO_PLACING;
    end_effector_run(effector);
    if (end_effector_error(effector) != EF_OK) {
        stop_demo("actuator fault");
        return;
    }
    if (was_running) {
        if (!end_effector_check_busy(effector)) {
            /* check_busy services diagnostics too; never report a fault as done. */
            if (end_effector_error(effector) != EF_OK) {
                stop_demo("actuator fault");
                return;
            }
            state = state == DEMO_PICKING ? DEMO_HOLDING : DEMO_EMPTY;
            printf("EF DEMO: %s. Waiting for a fresh Button 1 press.\r\n",
                   state == DEMO_HOLDING ? "pickup and rotation complete; holding piece"
                                         : "placement complete; magnet OFF");
        }
        return;
    }
    /* Holding Button 2 inhibits a start even before its debounce completes. */
    if (!start || buttons[1].sample != GPIO_PIN_SET ||
        buttons[1].stable != GPIO_PIN_SET) return;

    bool accepted;
    if (state == DEMO_EMPTY) {
        accepted = end_effector_pickup(effector, ef_demo_pickup_depth_mm,
                                        ef_demo_carry_depth_mm, ef_demo_rotation_degrees);
        if (accepted) state = DEMO_PICKING;
    } else {
        accepted = end_effector_place(effector, ef_demo_pickup_depth_mm,
                                       ef_demo_carry_depth_mm);
        if (accepted) state = DEMO_PLACING;
    }
    if (!accepted) {
        if (end_effector_error(effector) != EF_OK) stop_demo("command failed");
        else printf("EF DEMO: invalid command settings; no sequence started.\r\n");
    }
}

void end_effector_demo_tick(void)
{
    end_effector_tick();
}
#endif
