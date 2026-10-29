#include "app_runtime.h"
#include "app_build.h"
#include "app_game.h"
#include "ui_inputs.h"
#include "led_strip.h"
#include "host_protocol.h"
#if APP_HOST_UART
#include "host_uart.h"
#endif
#include "main.h"
#include "oled.h"
#include "scara.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi3;
volatile app_diagnostics_t app_diagnostics;
static Scara_t arm;
static hp_context_t host;
static OledBank displays;
static app_game_t game;
static ui_inputs_t ui;
static volatile bool inputs_ready;
static volatile uint16_t input_selection;
static uint8_t source_square, destination_square;
static bool labels_valid, local_stop_wait;
static bool armed, ready, bus_healthy;
/* A physical request authorizes only this connected ARM-test session. It is
 * separate from ARM's expiring lease and never represents homing/calibration. */
static bool arm_test_requested, arm_test_host_seen;
static uint32_t arm_test_session, arm_test_last_host;
static uint32_t lease_started, lease_ms, stage, selected, active_axis;
static hp_opcode_t active_op;
static uint32_t stop_mask, stop_started;
static uint32_t last_cycles, last_tick_ms, last_probe, last_display;
static unsigned display_cursor;
static uint32_t display_dirty;
static uint8_t tx_queue[8][64];
static unsigned tx_head, tx_count;
static void fail(motion_result_t reason);
static void update_game(uint32_t now);
static void game_actions(uint32_t actions);
static motion_result_t game_event(app_game_event_t event, int32_t arg);
static bool rocker_inhibits(void);
static void revoke_arm_test(void) {
    arm_test_requested = false;
    arm_test_session = 0;
}
static bool arm_test_link_recent(uint32_t now) {
    return host.session && arm_test_host_seen && now - arm_test_last_host < 1000U;
}
static void expire_arm_test(uint32_t now) {
    if (APP_ARM_TEST && arm_test_requested &&
        (arm_test_session != host.session || (!armed && !arm_test_link_recent(now))))
        revoke_arm_test();
}
static bool arm_test_authorized(void) {
    return !APP_ARM_TEST || (arm_test_requested && arm_test_session == host.session);
}
static uint32_t elapsed_us(uint32_t cycles) { return cycles / (SystemCoreClock / 1000000U); }
static void telemetry(hp_reply_t *r) {
    uint32_t now = HAL_GetTick();
    r->flags = (armed ? 1U : 0U) | (APP_DIAGNOSTIC ? 2U : 0U) |
               (arm.ef && arm.ef->position_valid ? 4U : 0U) |
               (arm.ef && arm.ef->magnet_on ? 8U : 0U) | (uint16_t)(stage << 4) |
               (uint16_t)(arm.sequence.stage << 8) | (uint16_t)(game.state << 12);
    r->detail = selected | ((uint32_t)arm.fault << 24);
    for (unsigned i = 0; i < 2; ++i) {
        QDDJoint_t *j = arm.joint[i];
        r->value[i] = (selected & (COMPONENT_ENCODER0 << i)) && j && j->output_valid &&
                              now - j->output_ms < j->config.feedback_timeout_ms
                          ? j->output_rad
                          : NAN;
    }
    r->value[2] = arm.ef && arm.ef->position_valid ? arm.ef->absolute_height : NAN;
    r->value[3] = (float)qdd_feedback_age(arm.joint[0], HAL_GetTick());
    r->value[4] = (float)qdd_feedback_age(arm.joint[1], HAL_GetTick());
    r->value[5] = (float)app_diagnostics.max_gap_us;
}
static void queue_reply(const hp_reply_t *r) {
    if (tx_count == 8U) {
        ++app_diagnostics.tx_dropped;
        if (armed)
            fail(MOTION_COMM);
        return;
    }
    hp_encode_reply(r, tx_queue[(tx_head + tx_count) % 8U]);
    ++tx_count;
}
static void finish(motion_result_t result) {
    if (!host.active_id)
        return;
    if ((active_op == HP_PICK_PLACE || active_op == HP_PICK_PLACE_ORIENTED) &&
        game.state == APP_GAME_CHILD_BUSY) {
        uint32_t actions;
        (void)app_game_event(&game, result == MOTION_OK ? APP_GAME_EVENT_CHILD_COMPLETE :
                            APP_GAME_EVENT_CHILD_FAILED, result == MOTION_OK ? 0 : result, &actions);
        /* Failure has already stopped the mechanism through fail(). */
    }
    hp_reply_t t = {0}, r;
    telemetry(&t);
    if (hp_complete(&host, host.active_id, result, &t, &r))
        queue_reply(&r);
    active_op = 0;
}
static void fail(motion_result_t reason) {
    revoke_arm_test();
    armed = false;
    if (arm.fault == MOTION_OK || arm.fault == MOTION_CANCELLED)
        scara_stop(&arm, reason);
    uint32_t actions;
    (void)app_game_event(&game, APP_GAME_EVENT_FAULT, reason, &actions);
    finish(reason);
}
void app_emergency_halt(void) {
    /* Fatal CPU/HAL fault: stop autonomous STEP generation, keep loaded outputs.
     * No interrupt-driven bus work is possible here. QDD watchdog is the
     * fallback. */
    if (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) {
        TIM1->CR1 &= ~TIM_CR1_CEN;
        TIM1->CCER &= ~TIM_CCER_CC1E;
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
    if (RCC->APB1ENR1 & RCC_APB1ENR1_TIM3EN) {
        TIM3->CR1 &= ~TIM_CR1_CEN;
        TIM3->CCER &= ~TIM_CCER_CC2E;
        TIM3->DIER = 0;
    }
}
static uint32_t boot_token(void) {
    /* RM0440: HSI48 feeds RNG via CLK48SEL=00; no fixed fallback token. */
    uint32_t started = HAL_GetTick();
    RCC->CRRCR |= RCC_CRRCR_HSI48ON;
    while (!(RCC->CRRCR & RCC_CRRCR_HSI48RDY))
        if (HAL_GetTick() - started > 20U)
            return 0;
    MODIFY_REG(RCC->CCIPR, RCC_CCIPR_CLK48SEL, 0U);
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR = RNG_CR_RNGEN;
    uint32_t previous = 0;
    for (unsigned i = 0; i < 2; ++i) {
        started = HAL_GetTick();
        while (!(RNG->SR & RNG_SR_DRDY)) {
            if ((RNG->SR & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) ||
                HAL_GetTick() - started > 20U) {
                RNG->CR = 0;
                return 0;
            }
        }
        if (RNG->SR & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) {
            RNG->CR = 0;
            return 0;
        }
        uint32_t value = RNG->DR;
        if (i && (!value || value == previous)) {
            RNG->CR = 0;
            return 0;
        }
        previous = value;
    }
    RNG->CR = 0;
    return previous;
}
static bool can_start(void) {
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex = 0;
    f.FilterType = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    f.FilterID1 = HP_REQUEST_CAN_ID;
    f.FilterID2 = 0x7ff;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return false;
    f.IdType = FDCAN_EXTENDED_ID;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = 0;
    f.FilterID2 = 0;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK)
        return false;
    return HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                        FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK &&
           HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_BLOCKING) ==
               HAL_OK &&
           HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, 22, 0) == HAL_OK &&
           HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1) == HAL_OK &&
           HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}
static uint8_t read_input_levels(void) {
    /* Bits 0/1 retain the legacy Hall telemetry positions, but these sensors
     * do not exist on Rev C.1. Never read their former pins as live sensors. */
    const uint16_t pins[] = {J2_HALL_Pin, BUTTON1_Pin, BUTTON2_Pin,
                            ROCKER_SWITCH_Pin, ROT_BTN_Pin, EF_HALL_Pin};
    GPIO_TypeDef *ports[] = {GPIOC, GPIOB, GPIOB, GPIOB, GPIOB, GPIOC};
    uint8_t raw = 3U;
    for (unsigned i = 0; i < 6; ++i)
        if (HAL_GPIO_ReadPin(ports[i], pins[i]) == GPIO_PIN_SET)
            raw |= (uint8_t)(1U << (i + 2U));
    return raw;
}
static uint8_t read_rotary_ab(void) {
    return (uint8_t)((HAL_GPIO_ReadPin(GPIOB, ROT_A_GPIO_Pin) == GPIO_PIN_SET ? 2U : 0U) |
                     (HAL_GPIO_ReadPin(GPIOB, ROT_B_GPIO_Pin) == GPIO_PIN_SET ? 1U : 0U));
}
static void reset_inputs(void) {
    uint16_t mask = 0;
    const uint32_t components[] = {0, 0, COMPONENT_HALL2, COMPONENT_BUTTON1,
        COMPONENT_BUTTON2, COMPONENT_ROCKER, COMPONENT_ROTARY, COMPONENT_HALL_EF};
    for (unsigned i = 2; i < 8; ++i)
        if (selected & components[i])
            mask |= (uint16_t)(1U << i);
    if (selected & COMPONENT_ROTARY)
        mask |= UI_INPUTS_ROTARY;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    input_selection = mask;
    ui_inputs_init(&ui, read_input_levels(), read_rotary_ab(), mask, 0xffU, HAL_GetTick());
    app_diagnostics.raw_inputs = ui.snapshot.raw_levels;
    app_diagnostics.stable_inputs = ui.snapshot.stable_levels;
    inputs_ready = true;
    __set_PRIMASK(irq);
}
void app_inputs_sample_1ms(void) {
    if (inputs_ready)
        ui_inputs_sample(&ui, read_input_levels(), read_rotary_ab(), input_selection, HAL_GetTick());
}
static bool rocker_inhibits(void) {
    return (selected & COMPONENT_ROCKER) && arm.config.rocker_confirmed &&
           (((app_diagnostics.stable_inputs >> 5) & 1U) !=
            (arm.config.rocker_run_level == GPIO_PIN_SET ? 1U : 0U));
}
static void cancel_for_game(void) {
    revoke_arm_test();
    armed = false;
    if (host.active_id && (active_op == HP_STOP || active_op == HP_DISARM ||
                          (active_op == HP_GAME_CONTROL && local_stop_wait)))
        return; /* Preserve the original stop identity, proof and deadline. */
    if (!local_stop_wait) {
        stop_mask = 0;
        for (unsigned i = 0; i < 2; ++i)
            if (arm.joint[i] && (arm.joint[i]->holding || arm.joint[i]->is_busy ||
                arm.joint[i]->stop_pending || arm.joint[i]->stop_required))
                stop_mask |= 1U << i;
        stop_started = HAL_GetTick();
        local_stop_wait = stop_mask != 0;
        if (arm.fault == MOTION_OK)
            scara_stop(&arm, MOTION_CANCELLED);
    }
    if (arm.fault != MOTION_OK && arm.fault != MOTION_CANCELLED) {
        uint32_t actions;
        (void)app_game_event(&game, APP_GAME_EVENT_FAULT, arm.fault, &actions);
    }
    /* The interrupted command is final and must never be replayed on RESUME.
     * game has already transitioned out of CHILD_BUSY before this completion. */
    finish(arm.fault == MOTION_CANCELLED ? MOTION_CANCELLED : arm.fault);
}
static void game_actions(uint32_t actions) {
    if (actions & APP_GAME_ACTION_STOP)
        cancel_for_game();
}
static motion_result_t game_event(app_game_event_t event, int32_t arg) {
    uint32_t actions = 0;
    motion_result_t result = app_game_event(&game, event, arg, &actions);
    if (result == MOTION_OK)
        game_actions(actions);
    if (result == MOTION_OK && arm.fault != MOTION_OK && arm.fault != MOTION_CANCELLED)
        return arm.fault;
    return result;
}
static void update_game(uint32_t now) {
    expire_arm_test(now);
    if (arm.fault != MOTION_OK)
        revoke_arm_test();
    const uint32_t required = COMPONENT_ARM | COMPONENT_ROTATION | COMPONENT_HALL_EF;
    bool configured = (selected & required) == required && arm.config.wiring_confirmed &&
        arm.config.stop_plan_confirmed && arm.config.sequence.confirmed &&
        arm.joint[0] && arm.joint[0]->configured && arm.joint[1] && arm.joint[1]->configured &&
        arm.ef && arm.ef->configured && arm.ef->magnet_configured &&
        arm.rotation && arm.rotation->configured && arm.encoder[0].calibration.valid &&
        arm.encoder[1].calibration.valid;
    bool referenced = configured && arm.ef->position_valid && arm.rotation->position_valid;
    for (unsigned i = 0; i < 2 && referenced; ++i) {
        referenced = arm.joint[i]->calibrated && arm.joint[i]->output_valid &&
            now - arm.joint[i]->output_ms < arm.joint[i]->config.feedback_timeout_ms;
        motion_result_t health = qdd_status(arm.joint[i], now);
        referenced = referenced && (health == MOTION_OK || health == MOTION_BUSY);
    }
    app_game_environment_t environment = {
        .configured = configured,
        .drivers_ready = arm.ef && arm.ef->driver_ready && arm.rotation && arm.rotation->driver_ready,
        .referenced = referenced && !local_stop_wait && arm.fault != MOTION_CANCELLED,
        .host_connected = bus_healthy && host.session != 0,
        .armed = armed && !rocker_inhibits(),
        .fault = arm.fault == MOTION_CANCELLED ? MOTION_OK : arm.fault
    };
    game_actions(app_game_update(&game, &environment));
}
static void application_status(hp_reply_t *r) {
    r->value[0] = (float)game.state;
    r->value[1] = (float)game.difficulty;
    r->value[2] = (float)((game.environment.configured ? 1U : 0U) |
        (game.environment.drivers_ready ? 2U : 0U) | (game.environment.referenced ? 4U : 0U) |
        (game.environment.host_connected ? 8U : 0U) | (game.environment.armed ? 16U : 0U) |
        (local_stop_wait ? 32U : 0U) | (rocker_inhibits() ? 64U : 0U) |
        (APP_ARM_TEST ? 128U : 0U) | (APP_ARM_TEST && arm_test_requested ? 256U : 0U));
    r->value[3] = arm.rotation && arm.rotation->position_valid ? arm.rotation->absolute_angle : NAN;
    r->value[4] = labels_valid ? (float)source_square : NAN;
    r->value[5] = labels_valid ? (float)destination_square : NAN;
}
static motion_result_t select_components(uint32_t mask) {
    if (mask & ~COMPONENT_ALL)
        return MOTION_UNSUPPORTED;
    if (armed || host.active_id)
        return MOTION_BUSY;
    if ((arm.ef && (arm.ef->enabled || arm.ef->magnet_on)) ||
        (arm.rotation && arm.rotation->enabled) || local_stop_wait ||
        (arm.joint[0] &&
         (arm.joint[0]->holding || arm.joint[0]->is_busy || arm.joint[0]->stop_pending || arm.joint[0]->stop_required)) ||
        (arm.joint[1] &&
         (arm.joint[1]->holding || arm.joint[1]->is_busy || arm.joint[1]->stop_pending || arm.joint[1]->stop_required)))
        return MOTION_BUSY;
    selected = mask | COMPONENT_HOST;
    arm.selected = selected;
    stage = 0;
    display_dirty = 0;
    display_cursor = 0;
    memset(&displays, 0, sizeof(displays));
    const uint8_t om = (uint8_t)((selected >> 2) & 7U);
    if (om) {
        OledConfig c = {
            .spi = &hspi3,
            .cs = {{GPIOC, CS_SCREEN1_Pin}, {GPIOA, CS_SCREEN2_Pin}, {GPIOA, CS_SCREEN3_Pin}},
            .dc = {GPIOA, OLED_DC_Pin},
            .reset = {GPIOC, OLED_RST_Pin},
            .timeout_ms = 1};
        OledStatus os = oled_init_mask(&displays, &c, om);
        for (unsigned i = 0; i < 3; ++i)
            if (om & (1U << i))
                app_diagnostics.component_result[2 + i] = (uint32_t)os;
        if (os == OLED_OK)
            for (unsigned i = 0; i < 3; ++i)
                if (om & (1U << i)) {
                    char line[40];
                    snprintf(line, sizeof(line), "SCARA display %u - observe", i + 1);
                    (void)oled_text(&displays, (OledId)i, 0, 0, line);
                    display_dirty |= 0xffUL << (i * 8);
                }
    }
    reset_inputs();
    if (!(selected & COMPONENT_LED_STRIP))
        led_strip_stop();
    if (!(selected & COMPONENT_LED))
        board_status_led_off();
    /* HAL/SPI success never asserts that an OLED is physically connected. */
    return MOTION_OK;
}
static bool selected_all(uint32_t mask) { return (selected & mask) == mask; }
static motion_result_t dispatch_action(void *user, const hp_command_t *c, hp_reply_t *r,
                                       bool *pending) {
    (void)user;
    uint32_t now = HAL_GetTick();
    /* Expire before observing fresh traffic: reconnecting cannot resurrect an
     * abandoned button press. Read-only discovery is not owner activity. */
    expire_arm_test(now);
    if (APP_ARM_TEST && host.session && c->session == host.session) {
        arm_test_host_seen = true;
        arm_test_last_host = now;
    }
    telemetry(r);
    *pending = false;
    if (c->opcode == HP_STATUS)
        return MOTION_OK;
    if (c->opcode == HP_APP_STATUS) {
        application_status(r);
        return MOTION_OK;
    }
    if (c->opcode == HP_OPEN_SESSION) {
        if (armed || host.active_id)
            return MOTION_BUSY;
        revoke_arm_test();
        arm_test_host_seen = true;
        arm_test_last_host = now;
        return MOTION_OK;
    }
    if (c->opcode == HP_DIAG_SELECT) {
        if (!APP_DIAGNOSTIC)
            return MOTION_UNSUPPORTED;
        motion_result_t result = select_components(c->arg);
        telemetry(r);
        return result;
    }
    if (c->opcode == HP_DIAG_STAGE) {
        if (!APP_DIAGNOSTIC)
            return MOTION_UNSUPPORTED;
        if (armed || host.active_id)
            return MOTION_BUSY;
        stage = c->arg;
        telemetry(r);
        return MOTION_OK;
    }
    if (c->opcode == HP_PROBE) {
        for (unsigned i = 0; i < 2; ++i)
            r->value[i] = (selected & (COMPONENT_ENCODER0 << i)) && arm.encoder[i].valid &&
                                  now - arm.encoder[i].sample_ms <= 20U
                              ? (float)arm.encoder[i].raw
                              : NAN;
        r->value[2] = (float)app_diagnostics.raw_inputs;
        r->value[3] = (float)app_diagnostics.stable_inputs;
        r->value[4] = (float)app_diagnostics.rotary_count;
        r->value[5] = (float)app_diagnostics.configuration_bits;
        return MOTION_OK;
    }
    if (c->opcode == HP_STOP || c->opcode == HP_DISARM) {
        revoke_arm_test();
        bool stopping = local_stop_wait ||
            (host.active_id && (active_op == HP_STOP || active_op == HP_DISARM));
        if (!stopping)
            stop_mask = 0;
        for (unsigned i = 0; i < 2; ++i)
            if (arm.joint[i] &&
                (arm.joint[i]->holding || arm.joint[i]->is_busy || arm.joint[i]->stop_pending || arm.joint[i]->stop_required))
                stop_mask |= 1U << i;
        armed = false;
        local_stop_wait = false;
        if (!stopping) {
            scara_stop(&arm, MOTION_DEVICE_FAULT);
            stop_started = now;
        }
        finish(MOTION_DEVICE_FAULT);
        active_op = c->opcode;
        *pending = stop_mask != 0;
        telemetry(r);
        return MOTION_OK;
    }
    if (c->opcode == HP_PREPARE_Z || c->opcode == HP_PREPARE_ROTATION) {
        if (!arm_test_authorized())
            return MOTION_UNHOMED;
        if (armed || host.active_id || (arm.ef && (arm.ef->enabled || arm.ef->magnet_on)) ||
            (arm.rotation && arm.rotation->enabled) || local_stop_wait ||
            (arm.joint[0] &&
             (arm.joint[0]->holding || arm.joint[0]->is_busy || arm.joint[0]->stop_pending || arm.joint[0]->stop_required)) ||
            (arm.joint[1] &&
             (arm.joint[1]->holding || arm.joint[1]->is_busy || arm.joint[1]->stop_pending || arm.joint[1]->stop_required)))
            return MOTION_BUSY;
        if (!selected_all(c->opcode == HP_PREPARE_Z ? COMPONENT_Z : COMPONENT_ROTATION))
            return MOTION_NOT_CONFIGURED;
        return c->opcode == HP_PREPARE_Z ? end_effector_prepare_driver(arm.ef) :
                                         rotation_prepare_driver(arm.rotation);
    }
    if (c->opcode == HP_RECOVER) {
        if (armed || host.active_id)
            return MOTION_BUSY;
        if (!bus_healthy)
            return MOTION_COMM;
        if (local_stop_wait)
            return MOTION_BUSY;
        motion_result_t recovered = scara_recover(&arm, now);
        if (recovered == MOTION_OK) {
            update_game(now);
            if (game.state == APP_GAME_FAULT)
                (void)game_event(APP_GAME_EVENT_RECOVER, 0);
        }
        return recovered;
    }
    if (c->opcode == HP_REFERENCE) {
        if (!arm_test_authorized())
            return MOTION_UNHOMED;
        if (armed || host.active_id)
            return MOTION_BUSY;
        return scara_reference(&arm, c->arg, now);
    }
    if (c->opcode == HP_MOVE_LABELS) {
        source_square = (uint8_t)(c->arg & 63U);
        destination_square = (uint8_t)((c->arg >> 6) & 63U);
        labels_valid = true;
        return MOTION_OK;
    }
    if (c->opcode == HP_GAME_CONTROL) {
        unsigned requested = c->arg & 255U;
        if ((requested == HP_GAME_START || requested == HP_GAME_RESUME) && !arm_test_authorized())
            return MOTION_UNHOMED;
        if (requested == HP_GAME_RESET || requested == HP_GAME_RECOVER)
            revoke_arm_test();
        /* Exact retries are handled by protocol history. A new PAUSE identity
         * cannot take ownership of an outstanding stop acknowledgement. */
        if (local_stop_wait || (host.active_id && (active_op == HP_STOP || active_op == HP_DISARM ||
                                                 active_op == HP_GAME_CONTROL)))
            return MOTION_BUSY;
        /* Catch an expired lease before START/RESUME can observe stale authority. */
        if (armed && now - lease_started >= lease_ms)
            fail(MOTION_TIMEOUT);
        for (unsigned i = 0; i < 2; ++i)
            if ((selected & (COMPONENT_QDD0 << i)) && arm.joint[i]) {
                motion_result_t health = qdd_validate_active(arm.joint[i], now);
                if (health != MOTION_OK)
                    fail(health);
            }
        if ((selected & COMPONENT_Z) && arm.ef) {
            motion_result_t health = end_effector_validate_active(arm.ef, now);
            if (health != MOTION_OK)
                fail(health);
        }
        if ((selected & COMPONENT_ROTATION) && arm.rotation) {
            motion_result_t health = rotation_validate_active(arm.rotation, now);
            if (health != MOTION_OK)
                fail(health);
        }
        update_game(now);
        const app_game_event_t events[] = {APP_GAME_EVENT_SELECT_DIFFICULTY,
            APP_GAME_EVENT_CONFIRM, APP_GAME_EVENT_START, APP_GAME_EVENT_PAUSE,
            APP_GAME_EVENT_RESUME, APP_GAME_EVENT_GAME_OVER, APP_GAME_EVENT_RESET,
            APP_GAME_EVENT_RECOVER};
        unsigned action = c->arg & 255U;
        motion_result_t result = game_event(events[action - 1U], (int32_t)(c->arg >> 8));
        if (result == MOTION_OK && local_stop_wait) {
            active_op = HP_GAME_CONTROL;
            *pending = true;
        }
        return result;
    }
    if (c->opcode == HP_ARM && host.active_id && !armed)
        return MOTION_BUSY; /* Preserve an outstanding STOP acknowledgement. */
    if (!arm_test_authorized())
        return MOTION_UNHOMED;
    /* FIFO0 feedback is drained before FIFO1 host commands. Enforce already
     * observed faults and active-motion checks before any output or lease
     * renewal, using the same predicates as the later joint tick. Unselected
     * diagnostic components remain isolated. */
    for (unsigned i = 0; i < 2; ++i) {
        QDDJoint_t *j = arm.joint[i];
        if (!j || !(selected & (COMPONENT_QDD0 << i)))
            continue;
        motion_result_t fault = qdd_validate_active(j, now);
        if (fault != MOTION_OK) {
            fail(fault);
            return fault;
        }
    }
    if ((selected & COMPONENT_Z) && arm.ef) {
        motion_result_t fault = end_effector_validate_active(arm.ef, now);
        if (fault != MOTION_OK) {
            fail(fault);
            return fault;
        }
    }
    if ((selected & COMPONENT_ROTATION) && arm.rotation) {
        motion_result_t fault = rotation_validate_active(arm.rotation, now);
        if (fault != MOTION_OK) {
            fail(fault);
            return fault;
        }
    }
    if (c->opcode == HP_ARM) {
        /* A new identity can extend an already-authorized, unexpired session.
         * Expiration is checked here as well as in supervise: receive processing
         * runs first, so a late renewal must not revive an expired lease.
         * Exact retry identities never reach dispatch and cannot renew it. */
        if (armed && now - lease_started >= lease_ms) {
            fail(MOTION_TIMEOUT);
            telemetry(r);
            return MOTION_TIMEOUT;
        }
        if (!bus_healthy)
            return MOTION_COMM;
        if (local_stop_wait || rocker_inhibits())
            return MOTION_UNHOMED;
        if ((selected & COMPONENT_ROCKER) && !arm.config.rocker_confirmed)
            return MOTION_NOT_CONFIGURED;
        if (arm.fault != MOTION_OK)
            return arm.fault;
        if (!host.boot_token || !arm.config.wiring_confirmed || !arm.config.stop_plan_confirmed)
            return MOTION_NOT_CONFIGURED;
        if (APP_DIAGNOSTIC && stage < 2)
            return MOTION_INVALID;
        armed = true;
        lease_started = now;
        lease_ms = c->arg;
        telemetry(r);
        return MOTION_OK;
    }
    /* RX dispatch precedes the supervisory tick. Expired authority must be
     * rejected before any new motor, Z or magnet operation can reach a driver. */
    if (armed && now - lease_started >= lease_ms) {
        fail(MOTION_TIMEOUT);
        telemetry(r);
        return MOTION_TIMEOUT;
    }
    if (!armed)
        return MOTION_UNHOMED;
    if (arm.fault != MOTION_OK)
        return arm.fault;
    motion_result_t result = MOTION_UNSUPPORTED;
    switch (c->opcode) {
    case HP_HOME_Z:
        if (!selected_all(COMPONENT_Z | COMPONENT_HALL2))
            return MOTION_NOT_CONFIGURED;
        if (!arm.ef->driver_ready)
            return MOTION_NOT_CONFIGURED;
        result = end_effector_home(arm.ef, now);
        break;
    case HP_MOVE_Z:
        if (!selected_all(COMPONENT_Z))
            return MOTION_NOT_CONFIGURED;
        result = end_effector_start_z(arm.ef, c->value[0], now);
        break;
    case HP_HOME_ROTATION:
        if (!selected_all(COMPONENT_ROTATION | COMPONENT_HALL_EF) || !arm.rotation)
            return MOTION_NOT_CONFIGURED;
        if (!arm.rotation->driver_ready)
            return MOTION_NOT_CONFIGURED;
        /* Production homing must also keep the tool clear of the board. */
        if ((!APP_DIAGNOSTIC || stage >= 3) &&
            (!arm.config.sequence.confirmed || !scara_clearance(&arm, arm.config.sequence.clearance_mm)))
            return MOTION_UNHOMED;
        result = rotation_home(arm.rotation, now);
        break;
    case HP_MOVE_ROTATION:
        if (!selected_all(COMPONENT_ROTATION))
            return MOTION_NOT_CONFIGURED;
        result = APP_DIAGNOSTIC && stage == 2 ? rotation_start(arm.rotation, c->value[0], now) :
                 scara_move_rotation(&arm, c->value[0], now);
        break;
    case HP_MOVE_JOINT:
        if (!selected_all((COMPONENT_QDD0 | COMPONENT_ENCODER0) << c->arg))
            return MOTION_NOT_CONFIGURED;
        if (!APP_DIAGNOSTIC || stage == 3) {
            if (!arm.config.sequence.confirmed ||
                !scara_clearance(&arm, arm.config.sequence.clearance_mm))
                return MOTION_UNHOMED;
        }
        result = qdd_start(arm.joint[c->arg], c->value[0], now);
        active_axis = c->arg;
        break;
    case HP_MOVE_XY:
        if (APP_DIAGNOSTIC && stage < 3)
            return MOTION_INVALID;
        result = scara_move_xy(&arm, c->value[0], c->value[1], now);
        break;
    case HP_PICK_PLACE:
    case HP_PICK_PLACE_ORIENTED:
        if (APP_DIAGNOSTIC && stage < 3)
            return MOTION_INVALID;
        update_game(now);
        if (!APP_DIAGNOSTIC && !app_game_can_dispatch(&game))
            return MOTION_UNHOMED;
        result = c->opcode == HP_PICK_PLACE ? sequence_start(&arm.sequence, c->value, now) :
                 sequence_start_oriented(&arm.sequence, c->value, c->value[6], c->value[7], now);
        if (result == MOTION_OK && game.state == APP_GAME_PLAYING)
            (void)game_event(APP_GAME_EVENT_CHILD_STARTED, 0);
        break;
    case HP_MAGNET:
        if (!selected_all(COMPONENT_MAGNET))
            return MOTION_NOT_CONFIGURED;
        result = end_effector_set_magnet(arm.ef, c->arg != 0);
        telemetry(r);
        return result;
    default:
        break;
    }
    if (result == MOTION_OK) {
        active_op = c->opcode;
        *pending = true;
    } else if (arm.fault != MOTION_OK) {
        armed = false;
    }
    return result;
}
static motion_result_t dispatch(void *user, const hp_command_t *c, hp_reply_t *r, bool *pending) {
    motion_result_t result = dispatch_action(user, c, r, pending);
    /* Replies describe the resulting state, including a failed partial start,
     * recovery or homing invalidation. PROBE has its own six-value payload. */
    hp_reply_t current = {0};
    telemetry(&current);
    r->flags = current.flags;
    r->detail = current.detail;
    if (c->opcode != HP_PROBE && c->opcode != HP_APP_STATUS)
        memcpy(r->value, current.value, sizeof(r->value));
    return result;
}
static void check_bus_health(void) {
    FDCAN_ProtocolStatusTypeDef ps;
    bus_healthy = HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps) == HAL_OK && !ps.BusOff;
    if (!bus_healthy && armed)
        fail(MOTION_COMM);
}
static void poll_can(void) {
    /* A queued host command must not actuate before a known bus fault is read. */
    check_bus_health();
    const uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    for (unsigned fifo = 0; fifo < 2; ++fifo) {
        uint32_t which = fifo ? FDCAN_RX_FIFO1 : FDCAN_RX_FIFO0;
        uint32_t lost = fifo ? FDCAN_FLAG_RX_FIFO1_MESSAGE_LOST : FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST;
        if (__HAL_FDCAN_GET_FLAG(&hfdcan1, lost)) {
            __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, lost);
            ++app_diagnostics.rx_lost;
            if (armed)
                fail(MOTION_COMM);
        }
        for (unsigned n = 0; n < (fifo ? 1U : 3U) && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, which);
             ++n) {
            FDCAN_RxHeaderTypeDef h;
            uint8_t data[64];
            if (HAL_FDCAN_GetRxMessage(&hfdcan1, which, &h, data) != HAL_OK) {
                if (armed)
                    fail(MOTION_COMM);
                break;
            }
            unsigned len = lengths[h.DataLength & 15U];
            if (!fifo) {
                moteus_process_rx(&h, data, len);
                continue;
            }
            if (h.Identifier != HP_REQUEST_CAN_ID || h.IdType != FDCAN_STANDARD_ID ||
                h.RxFrameType != FDCAN_DATA_FRAME || h.FDFormat != FDCAN_FD_CAN)
                continue;
            /* Compile-time single host ingress: the other transport cannot
             * take a session, replay a command or redirect asynchronous replies. */
            if (APP_HOST_UART)
                continue;
            hp_reply_t r;
            if (hp_receive(&host, data, len, dispatch, NULL, &r))
                queue_reply(&r);
        }
    }
    if (!APP_HOST_UART && tx_count && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1)) {
        FDCAN_TxHeaderTypeDef h = {0};
        h.Identifier = HP_REPLY_CAN_ID;
        h.IdType = FDCAN_STANDARD_ID;
        h.TxFrameType = FDCAN_DATA_FRAME;
        h.DataLength = FDCAN_DLC_BYTES_64;
        h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        h.BitRateSwitch = FDCAN_BRS_ON;
        h.FDFormat = FDCAN_FD_CAN;
        h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, tx_queue[tx_head]) == HAL_OK) {
            tx_head = (tx_head + 1) % 8;
            --tx_count;
        }
    }
    check_bus_health();
}
#if APP_HOST_UART
static bool uart_health(void) {
    uint32_t errors = host_uart_take_errors();
    bool healthy = host_uart_healthy();
    if (errors || !healthy) {
        revoke_arm_test();
        if (armed)
            fail(MOTION_COMM);
        return false;
    }
    return true;
}
static void poll_host_uart(void) {
    uint8_t data[HP_FRAME_SIZE];
    if (uart_health() && host_uart_receive(data) && uart_health()) {
        hp_reply_t r;
        if (hp_receive(&host, data, sizeof(data), dispatch, NULL, &r))
            queue_reply(&r);
    }
    if (tx_count) {
        HAL_StatusTypeDef result = host_uart_try_send(tx_queue[tx_head]);
        if (result == HAL_OK) {
            tx_head = (tx_head + 1U) % 8U;
            --tx_count;
        } else if (result != HAL_BUSY) {
            revoke_arm_test();
            if (armed)
                fail(MOTION_COMM);
        }
    }
}
#endif
static void inputs(uint32_t now) {
    ui_inputs_snapshot_t snapshot;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    ui_inputs_take(&ui, &snapshot);
    __set_PRIMASK(irq);
    app_diagnostics.raw_inputs = snapshot.raw_levels;
    app_diagnostics.stable_inputs = snapshot.stable_levels;
    app_diagnostics.rotary_count = snapshot.rotary_count;
    app_diagnostics.input_missed_samples = snapshot.missed_samples;
    app_diagnostics.input_illegal_transitions = snapshot.illegal_transitions;
    app_diagnostics.input_saturated = snapshot.saturated;
    update_game(now);
    /* GPIO controls cannot substitute for a physical emergency stop. */
    if ((snapshot.pressed & (1U << 4)) || (armed && rocker_inhibits())) {
        (void)game_event(APP_GAME_EVENT_STOP, 0);
        return;
    }
    if (APP_ARM_TEST) {
        bool playing = game.state == APP_GAME_PLAYING || game.state == APP_GAME_CHILD_BUSY;
        if (playing && (snapshot.pressed & ((1U << 3) | (1U << 6)))) {
            (void)game_event(APP_GAME_EVENT_PAUSE, 0);
        } else if ((snapshot.pressed & (1U << 3)) && !armed && !host.active_id &&
                   !local_stop_wait && arm.fault == MOTION_OK && bus_healthy &&
                   arm_test_link_recent(now) && !rocker_inhibits() &&
                   (game.state == APP_GAME_SETUP || game.state == APP_GAME_DIFFICULTY ||
                    game.state == APP_GAME_READY)) {
            arm_test_requested = true;
            arm_test_session = host.session;
        }
        /* The PC owns difficulty/confirm/start in this mode. Ignore rotary
         * setup navigation so a second button cannot race the setup script. */
        return;
    }
    if (snapshot.rotary_delta)
        (void)game_event(APP_GAME_EVENT_ROTATE, snapshot.rotary_delta);
    if (snapshot.pressed & ((1U << 3) | (1U << 6)))
        (void)game_event(APP_GAME_EVENT_BUTTON, 0);
}
static void passive(uint32_t now) {
    if (selected & COMPONENT_LED_STRIP) {
        if (game.state == APP_GAME_FAULT)
            (void)led_strip_set_status(25, 0, 0);
        else if (game.state == APP_GAME_PAUSED || game.state == APP_GAME_SETUP)
            (void)led_strip_set_status(18, 8, 0);
        else if (game.state == APP_GAME_PLAYING || game.state == APP_GAME_CHILD_BUSY)
            (void)led_strip_set_status(0, 0, 20);
        else
            (void)led_strip_set_status(0, 18, 0);
    }
    led_strip_tick(now); /* Includes the black frame queued on deselection. */
    if (now - last_probe >= 100) {
        last_probe = now;
        if (selected & COMPONENT_Z)
            app_diagnostics.component_result[5] =
                arm.ef->driver_ready ? arm.ef->result : arm.probe_result;
        if (selected & COMPONENT_LED)
            board_status_led_toggle();
    }
    if (displays.ready) {
        static uint32_t last_state = UINT32_MAX, last_command = UINT32_MAX;
        uint32_t state =
            (uint32_t)arm.sequence.stage | ((uint32_t)arm.fault << 8) | (armed ? 0x10000U : 0U) |
            ((uint32_t)game.state << 17) | ((uint32_t)game.difficulty << 21) |
            (arm_test_requested ? 0x1000000U : 0U) |
            (APP_ARM_TEST && arm_test_link_recent(now) ? 0x2000000U : 0U);
        static uint32_t last_labels = UINT32_MAX;
        uint32_t labels = (labels_valid ? 0x10000U : 0U) | source_square | ((uint32_t)destination_square << 8);
        bool changed = state != last_state || host.active_id != last_command;
        changed = changed || labels != last_labels;
        if (changed ||
            (stage >= 1 && now - last_display >= 100 && !display_dirty)) {
            last_state = state;
            last_command = host.active_id;
            last_labels = labels;
            last_display = now;
            for (unsigned i = 0; i < 3; ++i)
                if (displays.selected_mask & (1U << i)) {
                    char text[48];
                    if (APP_DIAGNOSTIC)
                        snprintf(text, sizeof(text), "%u cmd %lu stage %u fault %u", i + 1,
                                 (unsigned long)host.active_id, (unsigned)arm.sequence.stage,
                                 (unsigned)arm.fault);
                    else
                        snprintf(text, sizeof(text), "%s %s", APP_ARM_TEST ? "ARM TEST" : "SCARA",
                                 app_game_state_name(game.state));
                    (void)oled_clear(&displays, (OledId)i);
                    (void)oled_text(&displays, (OledId)i, 0, 0, text);
                    if (i == 0 && APP_ARM_TEST)
                        snprintf(text, sizeof(text), "%s", armed ? "PC control active" :
                            arm_test_requested ? "PC running setup" :
                            game.state == APP_GAME_PAUSED || game.state == APP_GAME_FAULT ? "Stopped - inspect arm" :
                            arm_test_link_recent(now) ? "Press BUTTON1 (PB0)" : "Connect PC console");
                    else if (i == 0 && !APP_DIAGNOSTIC)
                        snprintf(text, sizeof(text), "Difficulty %u  %s", game.difficulty,
                                 app_game_setup_ready(&game) ? "Setup ready" : "Setup required");
                    else if (i == 1 && labels_valid && !APP_DIAGNOSTIC)
                        snprintf(text, sizeof(text), "Move %c%u to %c%u", 'a' + source_square % 8,
                            1U + source_square / 8, 'a' + destination_square % 8, 1U + destination_square / 8);
                    else
                        snprintf(text, sizeof(text), "armed %u config %lu", armed ? 1U : 0U,
                                 (unsigned long)app_diagnostics.configuration_bits);
                    (void)oled_text(&displays, (OledId)i, 0, 16, text);
                    if (!APP_DIAGNOSTIC)
                        snprintf(text, sizeof(text), "Step %u  fault %u", (unsigned)arm.sequence.stage,
                                 (unsigned)arm.fault);
                    else
                        snprintf(text, sizeof(text), "inputs %lu loop max %lu us",
                                 (unsigned long)app_diagnostics.stable_inputs,
                                 (unsigned long)app_diagnostics.max_loop_us);
                    (void)oled_text(&displays, (OledId)i, 0, 32, text);
                    display_dirty |= 0xffUL << (i * 8);
                }
        }
        unsigned d = (display_cursor / 8) % 3, row = display_cursor % 8;
        ++display_cursor;
        if (display_dirty & (1UL << (d * 8 + row))) {
            app_diagnostics.component_result[2 + d] =
                oled_refresh_row(&displays, (OledId)d, (uint8_t)row);
            display_dirty &= ~(1UL << (d * 8 + row));
        }
    }
}
static void supervise(uint32_t now) {
#if APP_HOST_UART
    /* UART loss can interrupt the preceding SPI work. Consume it before the
     * sequence is allowed to advance and issue the next stage's outputs. */
    if (!uart_health())
        return;
#endif
    if (armed && now - lease_started >= lease_ms) {
        fail(MOTION_TIMEOUT);
        return;
    }
    for (unsigned i = 0; i < 2; ++i)
        if ((selected & (COMPONENT_QDD0 << i)) && arm.joint[i] &&
            (arm.fault == MOTION_OK || arm.fault == MOTION_CANCELLED)) {
            /* SPI work can update an encoder or cross a deadline after the
             * QDD tick. Revalidate before any completion or sequence action. */
            motion_result_t fault = qdd_validate_active(arm.joint[i], now);
            if (fault != MOTION_OK) {
                fail(fault);
                return;
            }
        }
    if (arm.ef && arm.ef->enabled && (arm.fault == MOTION_OK || arm.fault == MOTION_CANCELLED)) {
        /* A successful SPI job can cross a deadline after the EF tick.
         * Validate selected Z at the updated time before the FSM can actuate. */
        motion_result_t fault = (selected & COMPONENT_Z)
            ? end_effector_validate_active(arm.ef, now) : arm.ef->result;
        if (fault != MOTION_OK && fault != MOTION_BUSY && fault != MOTION_UNHOMED) {
            fail(fault);
            return;
        }
    }
    if ((selected & COMPONENT_ROTATION) && arm.rotation && arm.rotation->enabled &&
        (arm.fault == MOTION_OK || arm.fault == MOTION_CANCELLED)) {
        motion_result_t fault = rotation_validate_active(arm.rotation, now);
        if (fault != MOTION_OK) {
            fail(fault);
            return;
        }
    }
    if (local_stop_wait) {
        bool stopped = true;
        for (unsigned i = 0; i < 2; ++i)
            if ((stop_mask & (1U << i)) && !qdd_stop_confirmed(arm.joint[i], now))
                stopped = false;
        if (stopped)
            local_stop_wait = false;
        else if (now - stop_started >= 2000U) {
            local_stop_wait = false;
            fail(MOTION_TIMEOUT);
            return;
        }
    }
    if (!host.active_id)
        return;
    motion_result_t r = MOTION_BUSY;
    switch (active_op) {
    case HP_STOP:
    case HP_DISARM:
        r = MOTION_OK;
        for (unsigned i = 0; i < 2; ++i)
            if (stop_mask & (1U << i)) {
                QDDJoint_t *j = arm.joint[i];
                if (!qdd_stop_confirmed(j, now))
                    r = MOTION_BUSY;
            }
        if (now - stop_started >= 2000U && r == MOTION_BUSY)
            r = MOTION_TIMEOUT;
        break;
    case HP_HOME_Z:
    case HP_MOVE_Z:
        r = arm.ef->result;
        break;
    case HP_HOME_ROTATION:
    case HP_MOVE_ROTATION:
        r = arm.rotation->result;
        break;
    case HP_GAME_CONTROL:
        r = local_stop_wait ? MOTION_BUSY : MOTION_OK;
        break;
    case HP_MOVE_JOINT:
        r = qdd_status(arm.joint[active_axis], now);
        break;
    case HP_MOVE_XY:
        r = scara_status(&arm, now);
        break;
    case HP_PICK_PLACE:
    case HP_PICK_PLACE_ORIENTED:
        r = sequence_tick(&arm.sequence, now);
        break;
    default:
        r = MOTION_INVALID;
        break;
    }
    if (r != MOTION_BUSY) {
        if (r != MOTION_OK && active_op != HP_STOP && active_op != HP_DISARM)
            fail(r);
        else
            finish(r);
    }
}
void app_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    board_config_t c;
    board_config_load(&c);
    scara_init(&arm, &c);
    app_game_init(&game);
    led_strip_init();
    hp_init(&host, boot_token());
    revoke_arm_test();
    arm_test_host_seen = false;
    for (unsigned i = 0; i < 21; ++i)
        app_diagnostics.component_result[i] = MOTION_NOT_CONFIGURED;
    motion_result_t selection =
        select_components(APP_DIAGNOSTIC ? APP_DIAGNOSTIC_MASK : c.production_mask);
    ready = can_start();
#if APP_HOST_UART
    if (!host_uart_init(board_uart_handle()))
        arm.fault = MOTION_COMM;
#endif
    if (!ready)
        arm.fault = MOTION_COMM;
    else if (selection != MOTION_OK)
        arm.fault = selection;
    last_cycles = DWT->CYCCNT;
    last_tick_ms = HAL_GetTick();
}
void app_tick(void) {
    uint32_t start = DWT->CYCCNT, now = HAL_GetTick(), gap = elapsed_us(start - last_cycles);
    uint32_t started_ms = now, gap_ms = now - last_tick_ms;
    last_cycles = start;
    last_tick_ms = now;
    if (gap > app_diagnostics.max_gap_us)
        app_diagnostics.max_gap_us = gap;
    /* CYCCNT wraps about every 25 seconds at this clock. The slower tick keeps
     * a long foreground stall from masquerading as a short cycle-count gap. */
    bool overrun = gap > 20000U || gap_ms > 20U;
    if (overrun) {
        ++app_diagnostics.loop_overruns;
        if (armed)
            fail(MOTION_TIMEOUT);
    }
    /* Consume sampled local stop controls before a queued host request. */
    inputs(now);
    if (ready)
        poll_can();
#if APP_HOST_UART
    poll_host_uart();
#endif
    now = HAL_GetTick();
    scara_tick(&arm, now);
    now = HAL_GetTick();
    if (elapsed_us(DWT->CYCCNT - start) > 20000U || now - started_ms > 20U) {
        if (!overrun)
            ++app_diagnostics.loop_overruns;
        overrun = true;
        if (armed)
            fail(MOTION_TIMEOUT);
    }
    supervise(now);
    update_game(HAL_GetTick());
    passive(now);
    app_diagnostics.selected = selected;
    app_diagnostics.stage = stage;
    app_diagnostics.armed = armed;
    app_diagnostics.fault = arm.fault;
    app_diagnostics.active_id = host.active_id;
    app_diagnostics.malformed = host.malformed_count;
    app_diagnostics.duplicates = host.duplicate_count;
    app_diagnostics.rejected = host.rejected_count;
    app_diagnostics.sequence_stage = arm.sequence.stage;
    app_diagnostics.game_state = game.state;
    app_diagnostics.difficulty = game.difficulty;
    app_diagnostics.rotation_valid = arm.rotation && arm.rotation->position_valid;
    app_diagnostics.component_result[18] = arm.rotation ? arm.rotation->result : MOTION_NOT_CONFIGURED;
    app_diagnostics.component_result[20] = led_strip_last_result();
    app_diagnostics.configuration_bits =
        (arm.config.wiring_confirmed ? 1U : 0U) | (arm.config.stop_plan_confirmed ? 2U : 0U) |
        (arm.joint[0] && arm.joint[0]->configured ? 4U : 0U) |
        (arm.joint[1] && arm.joint[1]->configured ? 8U : 0U) |
        (arm.ef && arm.ef->configured ? 16U : 0U) |
        (arm.ef && arm.ef->magnet_configured ? 32U : 0U) |
        (arm.encoder[0].calibration.valid ? 64U : 0U) |
        (arm.encoder[1].calibration.valid ? 128U : 0U) |
        (arm.config.sequence.confirmed ? 256U : 0U) | (host.boot_token ? 512U : 0U) |
        (arm.rotation && arm.rotation->configured ? 1024U : 0U) |
        (arm.config.rocker_confirmed ? 2048U : 0U);
    for (unsigned i = 0; i < 2; ++i) {
        app_diagnostics.feedback_age[i] = qdd_feedback_age(arm.joint[i], now);
        app_diagnostics.encoder_raw[i] = arm.encoder[i].raw;
        app_diagnostics.component_result[7 + i] = arm.encoder[i].result;
        if (arm.joint[i]) {
            app_diagnostics.component_result[i] = qdd_status(arm.joint[i], now);
            app_diagnostics.motor_rx[i] = arm.joint[i]->motor->rx_count;
            app_diagnostics.motor_bad_rx[i] = arm.joint[i]->motor->invalid_rx_count;
            app_diagnostics.motor_mode[i] = arm.joint[i]->motor->result.mode;
            app_diagnostics.motor_fault[i] = arm.joint[i]->motor->result.fault;
        }
    }
    uint32_t duration = elapsed_us(DWT->CYCCNT - start);
    if (duration > app_diagnostics.max_loop_us)
        app_diagnostics.max_loop_us = duration;
    if (duration > 20000U || HAL_GetTick() - started_ms > 20U) {
        if (!overrun)
            ++app_diagnostics.loop_overruns;
        if (armed)
            fail(MOTION_TIMEOUT);
    }
}
