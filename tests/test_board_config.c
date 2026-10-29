/* Actual defaults and QDD configuration/start rejection, with no hardware I/O. */
#include "runtime_stubs/stm32g4xx_hal.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "board_config.h"
typedef struct { unsigned unused; } UART_HandleTypeDef;
#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_1 (1U << 1)
#define GPIO_PIN_2 (1U << 2)
#define GPIO_PIN_3 (1U << 3)
#define GPIO_PIN_4 (1U << 4)
#define GPIO_PIN_5 (1U << 5)
#define GPIO_PIN_6 (1U << 6)
#define GPIO_PIN_7 (1U << 7)
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
#include "../mcu_src/scara_chess_embedded/Core/Inc/main.h"

GPIO_TypeDef fake_gpio[3];
static unsigned io_calls;
uint32_t HAL_GetTick(void) { return 100; }
moteus_motor_t *moteus_init(FDCAN_HandleTypeDef *h, uint8_t id) { (void)h; (void)id; ++io_calls; return NULL; }
moteus_motor_t *moteus_get_motor_by_id(uint8_t id) { (void)id; ++io_calls; return NULL; }
void moteus_deinit(moteus_motor_t *m) { (void)m; ++io_calls; }
void moteus_set_response_callback(moteus_motor_t *m, moteus_response_cb_t cb, void *u) { (void)m; (void)cb; (void)u; ++io_calls; }
void moteus_set_query_resolution(moteus_motor_t *m, const moteus_query_resolution_t *r) { (void)m; (void)r; ++io_calls; }
void moteus_set_command_resolution(moteus_motor_t *m, const moteus_position_resolution_t *r) { (void)m; (void)r; ++io_calls; }
HAL_StatusTypeDef moteus_begin_stop(moteus_motor_t *m) { (void)m; ++io_calls; return HAL_ERROR; }
HAL_StatusTypeDef moteus_begin_brake(moteus_motor_t *m) { (void)m; ++io_calls; return HAL_ERROR; }
HAL_StatusTypeDef moteus_begin_query(moteus_motor_t *m) { (void)m; ++io_calls; return HAL_ERROR; }
HAL_StatusTypeDef moteus_begin_position(moteus_motor_t *m, const moteus_position_cmd_t *c) { (void)m; (void)c; ++io_calls; return HAL_ERROR; }

int main(void) {
    board_config_t c;
    memset(&c, 0xa5, sizeof(c));
    board_config_load(&c);
    assert(c.motor_id[0] == 1 && c.motor_id[1] == 2);
    const uint32_t passive = COMPONENT_OLED0 | COMPONENT_OLED1 | COMPONENT_OLED2 |
        COMPONENT_BUTTON1 | COMPONENT_BUTTON2 | COMPONENT_ROTARY | COMPONENT_LED_STRIP | COMPONENT_HOST;
    assert(c.production_mask == passive);
    assert(!(c.production_mask & (COMPONENT_ARM | COMPONENT_ROTATION | COMPONENT_HALL_EF | COMPONENT_ROCKER)));
    assert(COMPONENT_ROTATION == (1UL << 18) && COMPONENT_HALL_EF == (1UL << 19));
    assert(COMPONENT_LED_STRIP == (1UL << 20) && COMPONENT_LED == (1UL << 16));
    assert(COMPONENT_ALL == 0x1fffffUL);
    assert(!c.wiring_confirmed && !c.stop_plan_confirmed && !c.magnet_confirmed && !c.rocker_confirmed);
    assert(c.magnet_active == GPIO_PIN_SET);
    assert(c.z.timer_tick_hz == 1000000 && c.rotation.timer_tick_hz == 1000000);
    assert(c.z.enable_active_level == GPIO_PIN_RESET && c.rotation.enable_active_level == GPIO_PIN_RESET);
    assert(!c.z.valid && !c.z.homing_valid && !c.z.tmc_valid && !c.z.stop_hold_confirmed);
    assert(!c.rotation.valid && !c.rotation.homing_valid && !c.rotation.tmc_valid && !c.rotation.stop_hold_confirmed);
    assert(isnan(c.z.steps_per_mm) && isnan(c.z.min_mm) && isnan(c.z.max_mm) && isnan(c.z.home_mm) && isnan(c.z.home_search_mm));
    assert(isnan(c.rotation.steps_per_degree) && isnan(c.rotation.min_deg) && isnan(c.rotation.max_deg) &&
           isnan(c.rotation.home_deg) && isnan(c.rotation.home_search_deg));
    assert(!c.z.pulse_hz && !c.z.home_pulse_hz && !c.z.tmc_chopconf && !c.z.tmc_ihold_irun);
    assert(!c.rotation.pulse_hz && !c.rotation.home_pulse_hz && !c.rotation.tmc_chopconf && !c.rotation.tmc_ihold_irun);
    assert(!c.sequence.confirmed && isnan(c.sequence.clearance_mm));
    assert(!c.sequence.pickup_dwell_ms && !c.sequence.release_dwell_ms && !c.sequence.timeout_ms);
    for (unsigned i = 0; i < 2; ++i) {
        assert(!c.encoder[i].valid && !c.encoder[i].direction && !c.encoder[i].lut_count);
        assert(isnan(c.encoder[i].zero_joint_rev) && isnan(c.encoder[i].min_joint_rev) && isnan(c.encoder[i].max_joint_rev));
        qdd_config_t *q = &c.joint[i];
        const float unknown[] = {q->motor_rev_per_joint_rev, q->motor_zero_rev, q->min_rad, q->max_rad,
            q->max_velocity_rad_s, q->max_accel_rad_s2, q->max_torque_nm, q->position_tolerance_rad,
            q->velocity_tolerance_rad_s, q->watchdog_s, q->feedback_agreement_rad};
        for (unsigned n = 0; n < sizeof(unknown) / sizeof(unknown[0]); ++n) assert(isnan(unknown[n]));
        assert(!q->confirmed && !q->direction && q->stop_policy == QDD_STOP_UNSET);
        assert(!q->command_period_ms && !q->feedback_timeout_ms && !q->motion_timeout_ms && !q->settle_samples);
        moteus_motor_t motor = {0};
        QDDJoint_t joint = {.allocated = true, .motor = &motor};
        assert(qdd_configure(&joint, q) == MOTION_NOT_CONFIGURED);
        assert(!joint.configured && !joint.calibrated);
        assert(qdd_start(&joint, 0.0f, 100) == MOTION_NOT_CONFIGURED);
        /* Flipping a signoff alone cannot turn unknown geometry into authority. */
        qdd_config_t claimed = *q; claimed.confirmed = true;
        assert(qdd_configure(&joint, &claimed) == MOTION_NOT_CONFIGURED);
        assert(qdd_start(&joint, 0.0f, 100) == MOTION_NOT_CONFIGURED);
    }
    ef_z_plan_t z;
    rotation_plan_t rotation;
    assert(!ef_position_config_valid(&c.z) && ef_plan_z(&c.z, 0, 0, &z) == MOTION_INVALID);
    assert(!rotation_position_config_valid(&c.rotation) && rotation_plan(&c.rotation, 0, 0, &rotation) == MOTION_INVALID);
    assert(STEP_J2_GPIO_Port == GPIOC && STEP_J2_Pin == GPIO_PIN_0);
    assert(DIR_J2_GPIO_Port == GPIOC && DIR_J2_Pin == GPIO_PIN_1);
    assert(STEP_J2_EN_GPIO_Port == GPIOA && STEP_J2_EN_Pin == GPIO_PIN_6);
    assert(J2_HALL_GPIO_Port == GPIOC && J2_HALL_Pin == GPIO_PIN_2);
    assert(CS_J2_SETUP_GPIO_Port == GPIOC && CS_J2_SETUP_Pin == GPIO_PIN_8);
    assert(STEP_EF_GPIO_Port == GPIOA && STEP_EF_Pin == GPIO_PIN_7);
    assert(STEP_EF_DIR_GPIO_Port == GPIOB && STEP_EF_DIR_Pin == GPIO_PIN_2);
    assert(STEP_EF_EN_GPIO_Port == GPIOB && STEP_EF_EN_Pin == GPIO_PIN_10);
    assert(STEP_EF_CS_GPIO_Port == GPIOA && STEP_EF_CS_Pin == GPIO_PIN_15);
    assert(EF_HALL_GPIO_Port == GPIOC && EF_HALL_Pin == GPIO_PIN_5);
    assert(ELECTRO_MAGNET_TOGGLE_GPIO_Port == GPIOB && ELECTRO_MAGNET_TOGGLE_Pin == GPIO_PIN_12);
    assert(LED_DATA_TIMER_GPIO_Port == GPIOA && LED_DATA_TIMER_Pin == GPIO_PIN_1);
#if defined(J0_HALL_Pin) || defined(J1_HALL_Pin)
#error "Reserved Hall telemetry must not resurrect unpopulated PCB sensors"
#endif
    assert(io_calls == 0);
    puts("Board defaults: actual pin map, passive selection, unknown calibration and zero-I/O QDD rejection PASS");
    return 0;
}
