#ifndef ROTATION_AXIS_H
#define ROTATION_AXIS_H
#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "control_types.h"
#include "tmc2240_port.h"

#define ROTATION_DRIVER_POLL_MS 20U
#define ROTATION_DRIVER_MAX_AGE_MS 40U
#define ROTATION_MAX_PULSES 65536U
/* Software scheduling cap for the per-pulse ISR until its timing budget is
 * measured under full load. This is neither a motor rating nor a default. */
#define ROTATION_MAX_PULSE_HZ 1000U

/* No physical defaults. Degrees refer to the end-effector output, including
 * any gearing and the explicitly reviewed microstep configuration. */
typedef struct {
    bool valid, homing_valid, tmc_valid, stop_hold_confirmed;
    float steps_per_degree, min_deg, max_deg, home_deg, home_search_deg;
    uint32_t timer_tick_hz, pulse_hz, move_timeout_ms;
    GPIO_PinState positive_dir_level, enable_active_level, hall_active_level;
    int8_t home_direction;
    uint32_t home_pulse_hz, home_timeout_ms, hall_debounce_ms;
    uint32_t tmc_gconf, tmc_drv_conf, tmc_global_scaler, tmc_ihold_irun, tmc_chopconf;
} rotation_config_t;

typedef enum {
    ROTATION_IDLE,
    ROTATION_SETUP,
    ROTATION_MOVING,
    ROTATION_HOME_SETUP,
    ROTATION_HOMING,
    ROTATION_HOME_DEBOUNCE
} rotation_phase_t;

typedef struct {
    tmc2240_device_t driver;
    TIM_HandleTypeDef *htim;
    rotation_config_t config;
    bool configured, driver_ready, position_valid, enabled;
    /* Commanded pulse estimate; Hall supplies a reference, not continuous
     * physical position feedback. Degrees below are telemetry only. */
    int64_t position_steps, pending_steps;
    float absolute_angle, pending_angle;
    uint32_t pulses, start_ms, setup_ms, hall_since_ms, driver_status;
    volatile uint32_t last_driver_check_ms;
    rotation_phase_t phase;
    motion_result_t result;
    /* ISR mailbox: foreground accesses under a short interrupt mask. */
    volatile uint32_t pulses_completed;
    volatile bool pulse_active, burst_done, home_edge;
    volatile uint32_t home_edge_ms;
    volatile motion_result_t irq_fault;
} RotationAxis_t;

typedef struct {
    int64_t target_steps;
    uint32_t pulses;
    bool positive;
    double achieved_deg;
} rotation_plan_t;

bool rotation_position_config_valid(const rotation_config_t *);
double rotation_angle_from_steps(const rotation_config_t *, int64_t);
motion_result_t rotation_plan(const rotation_config_t *, int64_t from_steps, float target_deg, rotation_plan_t *);
RotationAxis_t *rotation_init(SPI_HandleTypeDef *, TIM_HandleTypeDef *, uint32_t channel);
motion_result_t rotation_configure(RotationAxis_t *, const rotation_config_t *);
motion_result_t rotation_probe(RotationAxis_t *);
motion_result_t rotation_prepare_driver(RotationAxis_t *);
motion_result_t rotation_preflight(const RotationAxis_t *, float absolute_deg);
motion_result_t rotation_start(RotationAxis_t *, float absolute_deg, uint32_t now_ms);
motion_result_t rotation_home(RotationAxis_t *, uint32_t now_ms);
motion_result_t rotation_validate_active(const RotationAxis_t *, uint32_t now_ms);
motion_result_t rotation_tick(RotationAxis_t *, uint32_t now_ms);
motion_result_t rotation_service_driver(RotationAxis_t *, uint32_t now_ms);
/* Retain EN/current on STOP and recovery; always invalidate position. */
motion_result_t rotation_stop(RotationAxis_t *, motion_result_t reason);
motion_result_t rotation_recover(RotationAxis_t *);
/* Dedicated TIM3_IRQHandler hook. No SPI, allocation, waits or HAL timer
 * callbacks. TIM3 CH2 is exclusively owned; each OPM pulse stops in hardware.
 * pulse_hz is the upper cadence bound: ISR latency extends the low interval.
 * A stalled foreground fails the driver-freshness gate before rearming. */
void rotation_timer_irq(void);
#endif
