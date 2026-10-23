#ifndef INC_END_EFFECTOR_H_
#define INC_END_EFFECTOR_H_
#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "control_types.h"
#define EF_DRIVER_POLL_MS 20U
#define EF_DRIVER_MAX_AGE_MS 40U

/* Physical values have no defaults. valid is an explicit wiring/mechanics signoff. */
typedef struct {
    bool valid, homing_valid, tmc_valid, stop_hold_confirmed;
    float steps_per_mm, min_mm, max_mm;
    uint32_t timer_tick_hz, pulse_hz, move_timeout_ms;
    GPIO_PinState positive_dir_level, enable_active_level;
    float home_mm, home_search_mm;
    int8_t home_direction;
    GPIO_PinState hall_active_level;
    uint32_t home_pulse_hz, home_timeout_ms, hall_debounce_ms;
    /* Exact reviewed register values, including current, microsteps and chopper. */
    uint32_t tmc_gconf, tmc_drv_conf, tmc_global_scaler, tmc_ihold_irun, tmc_chopconf;
} ef_config_t;

typedef enum { EF_IDLE, EF_SETUP, EF_MOVING, EF_HOME_SETUP, EF_HOMING, EF_HOME_DEBOUNCE } ef_phase_t;
typedef struct __EndEffector {
    SPI_HandleTypeDef *spi_bus;
    TIM_HandleTypeDef *htim;
    uint32_t step_ch;
    ef_config_t config;
    bool configured, driver_ready, position_valid, enabled;
    bool magnet_configured, magnet_on;
    GPIO_PinState magnet_active_level;
    /* Estimated pulse position relative to the last successful home;
     * this is not an independent physical position measurement. */
    int64_t position_steps, pending_steps;
    /* Rounded telemetry only; never use this cache for motion/clearance decisions. */
    float absolute_height, pending_height;
    uint32_t pulses, start_ms, setup_ms, hall_since_ms, last_driver_check_ms;
    uint32_t driver_status;
    ef_phase_t phase;
    motion_result_t result;
} EndEffector_t;

/* Pure shared arithmetic for execution and hypothetical sequence preflight. */
typedef struct {
    int64_t target_steps;
    uint32_t pulses;
    bool positive;
    double achieved_mm;
} ef_z_plan_t;
bool ef_position_config_valid(const ef_config_t *);
double ef_height_from_steps(const ef_config_t *, int64_t steps);
bool ef_steps_reach_height(const ef_config_t *, int64_t steps, float height_mm);
motion_result_t ef_plan_z(const ef_config_t *, int64_t from_steps, float target_mm, ef_z_plan_t *);

EndEffector_t *end_effector_init(SPI_HandleTypeDef *, TIM_HandleTypeDef *, uint32_t);
motion_result_t end_effector_configure(EndEffector_t *, const ef_config_t *);
motion_result_t end_effector_probe(EndEffector_t *);
motion_result_t end_effector_prepare_driver(EndEffector_t *);
motion_result_t end_effector_preflight(const EndEffector_t *, float absolute_mm);
motion_result_t end_effector_start_z(EndEffector_t *, float absolute_mm, uint32_t now_ms);
motion_result_t end_effector_home(EndEffector_t *, uint32_t now_ms);
/* Read-only validation of faults already actionable by tick/supervision.
 * OK is neither physical completion nor authorization to command an output. */
motion_result_t end_effector_validate_active(const EndEffector_t *, uint32_t now_ms);
motion_result_t end_effector_tick(EndEffector_t *, uint32_t now_ms);
/* Foreground SPI job, scheduled separately from fast pulse/homing supervision. */
motion_result_t end_effector_service_driver(EndEffector_t *, uint32_t now_ms);
/* Stops STEP immediately, retains enable/current and magnet; invalidates Z reference. */
motion_result_t end_effector_stop(EndEffector_t *, motion_result_t reason);
motion_result_t end_effector_recover(EndEffector_t *);
motion_result_t end_effector_configure_magnet(EndEffector_t *, bool confirmed, GPIO_PinState active);
motion_result_t end_effector_set_magnet(EndEffector_t *, bool on);
bool ef_distance_to_steps(float distance_mm, float steps_per_mm, uint32_t *steps);
/* Compatibility wrappers now use absolute Z; no blocking waits or automatic tests. */
bool end_effector_move_z(EndEffector_t *, float absolute_mm);
bool end_effector_check_busy(EndEffector_t *);
bool end_effector_magnetize(EndEffector_t *);
bool end_effector_demagnetize(EndEffector_t *);
bool end_effector_destroy(EndEffector_t *, bool block);
void calibrate_end_effector(EndEffector_t *);
bool tmc2240_test_spi(SPI_HandleTypeDef spi_bus);
#endif
