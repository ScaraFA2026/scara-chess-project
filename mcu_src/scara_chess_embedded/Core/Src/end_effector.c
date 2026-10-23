#include "end_effector.h"
#include "main.h"
#include "TMC2240.h"
#include "tmc2240_port.h"
#include <math.h>
#include <string.h>
#include <limits.h>

static EndEffector_t instance;
static bool allocated;
static bool level_valid(GPIO_PinState s) { return s == GPIO_PIN_SET || s == GPIO_PIN_RESET; }
static GPIO_PinState opposite(GPIO_PinState s) { return s == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET; }
static bool interval_valid(uint32_t v) { return v > 0 && v <= INT32_MAX; }
static void output_pin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level) {
    GPIO_InitTypeDef gpio = {0};
    HAL_GPIO_WritePin(port, pin, level);
    gpio.Pin = pin; gpio.Mode = GPIO_MODE_OUTPUT_PP; gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &gpio);
}
static bool pulse_rate_valid(const ef_config_t *c, uint32_t hz) {
    if (!hz || !c->timer_tick_hz || hz > c->timer_tick_hz / 2) return false;
    const uint32_t ticks = c->timer_tick_hz / hz;
    const uint32_t microsteps = 256U >> ((c->tmc_chopconf >> 24) & 15U);
    /* At least 1 us high and low, comfortably above tCLK+20 ns for the
     * manufacturer's supported internal/external clock range. */
    /* fFS <= fCLK/512; use the supported 8 MHz external-clock minimum and
     * check the quantized timer frequency, which may exceed requested hz. */
    return ticks >= 2 && ticks <= 65536 &&
           (uint64_t)c->timer_tick_hz <= (uint64_t)15625U * microsteps * ticks &&
           (uint64_t)(ticks / 2U) * 1000000U >= c->timer_tick_hz;
}
static bool home_steps(const ef_config_t *c, uint32_t *steps) {
    double count = (double)c->home_search_mm * c->steps_per_mm;
    if (!isfinite(count) || count < 1.0 || count > 65536.0) return false;
    *steps = (uint32_t)floor(count); /* A search limit must never round upward. */
    return true;
}
bool ef_distance_to_steps(float distance_mm, float steps_per_mm, uint32_t *steps) {
    if (!steps || !isfinite(distance_mm) || !isfinite(steps_per_mm) || steps_per_mm <= 0) return false;
    double n = fabs((double)distance_mm) * steps_per_mm;
    if (!isfinite(n) || n > 65536.0) return false;
    *steps = (uint32_t)floor(n + 0.5);
    return true;
}
EndEffector_t *end_effector_init(SPI_HandleTypeDef *spi, TIM_HandleTypeDef *tim, uint32_t channel) {
    if (!spi || !tim || tim->Instance != TIM1 || channel != TIM_CHANNEL_1 || allocated) return NULL;
    memset(&instance, 0, sizeof(instance));
    instance.spi_bus = spi; instance.htim = tim; instance.step_ch = channel;
    instance.absolute_height = NAN; instance.pending_height = NAN;
    instance.result = MOTION_NOT_CONFIGURED;
    allocated = true;
    /* Allocation only. Other diagnostics may run with no Z driver attached. */
    return &instance;
}
motion_result_t end_effector_configure(EndEffector_t *ef, const ef_config_t *c) {
    if (!ef || !c) return MOTION_INVALID;
    if (ef->phase != EF_IDLE || ef->enabled) return MOTION_BUSY;
    ef->configured = ef->driver_ready = ef->position_valid = false;
    ef->absolute_height = NAN; ef->result = MOTION_NOT_CONFIGURED;
    if (!c->valid || !c->tmc_valid || !c->stop_hold_confirmed) return MOTION_NOT_CONFIGURED;
    if (!isfinite(c->steps_per_mm) || c->steps_per_mm <= 0 || !isfinite(c->min_mm) ||
        !isfinite(c->max_mm) || c->max_mm <= c->min_mm || !pulse_rate_valid(c, c->pulse_hz) ||
        !interval_valid(c->move_timeout_ms) || !level_valid(c->positive_dir_level) ||
        !level_valid(c->enable_active_level) || c->tmc_global_scaler > 255 ||
        (c->tmc_gconf & ~0x1f7feU) || (c->tmc_drv_conf & ~0x33U) ||
        (c->tmc_ihold_irun & ~0x0f0f1f1fU) ||
        (c->tmc_global_scaler > 0 && c->tmc_global_scaler < 32) ||
        (c->tmc_gconf & TMC2240_DIRECT_MODE_MASK) ||
        (c->tmc_chopconf & (0x00022000U | TMC2240_DEDGE_MASK | TMC2240_DISS2G_MASK | TMC2240_DISS2VS_MASK)) ||
        !(c->tmc_chopconf & TMC2240_TOFF_MASK) || ((c->tmc_chopconf >> 24) & 15) > 8)
        return MOTION_INVALID;
    /* TIM1's configured prescaler must agree with the declared timer tick. */
    uint32_t apb = HAL_RCC_GetPCLK2Freq();
    uint32_t timer_clock = (RCC->CFGR & RCC_CFGR_PPRE2) ? apb * 2U : apb;
    if (ef->htim->Init.Prescaler > 65535U ||
        timer_clock % (ef->htim->Init.Prescaler + 1U) ||
        timer_clock / (ef->htim->Init.Prescaler + 1U) != c->timer_tick_hz) return MOTION_INVALID;
    if (c->homing_valid) {
        uint32_t steps;
        if (!isfinite(c->home_mm) || c->home_mm < c->min_mm || c->home_mm > c->max_mm ||
            !isfinite(c->home_search_mm) || c->home_search_mm <= 0 || c->home_search_mm > c->max_mm - c->min_mm ||
            !home_steps(c, &steps) ||
            (c->home_direction != -1 && c->home_direction != 1) || !level_valid(c->hall_active_level) ||
            !pulse_rate_valid(c, c->home_pulse_hz) || !interval_valid(c->home_timeout_ms) ||
            !interval_valid(c->hall_debounce_ms) || c->hall_debounce_ms >= c->home_timeout_ms)
            return MOTION_INVALID;
    }
    ef->config = *c; ef->configured = true; ef->driver_ready = false;
    ef->position_valid = false; ef->absolute_height = NAN; ef->result = MOTION_UNHOMED;
    output_pin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, opposite(c->enable_active_level));
    output_pin(DIR_J2_GPIO_Port, DIR_J2_Pin, c->positive_dir_level);
    return MOTION_OK;
}
motion_result_t end_effector_probe(EndEffector_t *ef) {
    uint32_t value;
    if (!ef || !ef->spi_bus) return MOTION_INVALID;
    tmc2240_port_bind(ef->spi_bus);
    if (!tmc2240_port_read(TMC2240_IOIN, &value)) return MOTION_COMM;
    return (value >> 24) == 0x40 ? MOTION_OK : MOTION_DEVICE_FAULT;
}
motion_result_t end_effector_prepare_driver(EndEffector_t *ef) {
    if (!ef || !ef->configured) return MOTION_NOT_CONFIGURED;
    if (ef->phase != EF_IDLE || ef->enabled) return MOTION_BUSY;
    /* Any failed repeat attempt must invalidate the previous register proof. */
    ef->driver_ready = ef->position_valid = false; ef->absolute_height = NAN;
    ef->result = MOTION_NOT_CONFIGURED;
    motion_result_t p = end_effector_probe(ef);
    if (p != MOTION_OK) return ef->result = p;
    uint32_t gstat;
    if (!tmc2240_port_read(TMC2240_GSTAT, &gstat) ||
        !tmc2240_port_read(TMC2240_DRVSTATUS, &ef->driver_status)) return ef->result = MOTION_COMM;
    if ((gstat & ~0x1dU) || (ef->driver_status & 0x1e003000U)) return ef->result = MOTION_DEVICE_FAULT;
    /* GSTAT's documented boot history includes both undervoltage flags.
     * Acknowledge it only while disabled, before the register proof below:
     * a reset during configuration must remain latched for the final check. */
    if (!tmc2240_port_write(TMC2240_GSTAT, gstat & 0x1dU)) return ef->result = MOTION_COMM;
    const ef_config_t *c = &ef->config;
    const uint8_t reg[] = { TMC2240_GCONF, TMC2240_DRV_CONF, TMC2240_GLOBAL_SCALER, TMC2240_IHOLD_IRUN, TMC2240_CHOPCONF };
    const uint32_t value[] = { c->tmc_gconf, c->tmc_drv_conf, c->tmc_global_scaler, c->tmc_ihold_irun, c->tmc_chopconf };
    const uint32_t mask[] = { 0x1f7fe, 0x33, 0xff, 0x0f0f1f1f, 0xfffddfff };
    for (unsigned i = 0; i < 5; ++i) {
        if (!tmc2240_port_write_checked(reg[i], value[i], mask[i])) return ef->result = MOTION_COMM;
    }
    if (!tmc2240_port_read(TMC2240_GSTAT, &gstat) ||
        !tmc2240_port_read(TMC2240_DRVSTATUS, &ef->driver_status)) return ef->result = MOTION_COMM;
    if (gstat || (ef->driver_status & 0x1e003000U)) return ef->result = MOTION_DEVICE_FAULT;
    ef->driver_ready = true; ef->last_driver_check_ms = HAL_GetTick();
    ef->result = MOTION_UNHOMED;
    return MOTION_OK;
}
motion_result_t end_effector_preflight(const EndEffector_t *ef, float mm) {
    if (!ef || !isfinite(mm)) return MOTION_INVALID;
    if (!ef->configured || !ef->driver_ready) return MOTION_NOT_CONFIGURED;
    if (ef->phase != EF_IDLE) return MOTION_BUSY;
    if (!ef->position_valid || !isfinite(ef->absolute_height)) return MOTION_UNHOMED;
    if (ef->result != MOTION_OK) return ef->result;
    if (mm < ef->config.min_mm || mm > ef->config.max_mm) return MOTION_INVALID;
    uint32_t pulses;
    if (!ef_distance_to_steps(mm - ef->absolute_height, ef->config.steps_per_mm, &pulses)) return MOTION_INVALID;
    float achieved = ef->absolute_height + copysignf((float)pulses / ef->config.steps_per_mm, mm - ef->absolute_height);
    if (!isfinite(achieved) || (pulses && achieved == ef->absolute_height) ||
        achieved < ef->config.min_mm || achieved > ef->config.max_mm) return MOTION_INVALID;
    const uint32_t period = ef->config.timer_tick_hz / ef->config.pulse_hz;
    double duration_ms = (double)pulses * period * 1000.0 / ef->config.timer_tick_hz;
    if (duration_ms + 2.0 >= ef->config.move_timeout_ms) return MOTION_INVALID;
    return MOTION_OK;
}
static motion_result_t driver_health(EndEffector_t *ef, uint32_t now) {
    uint32_t gstat, ioin;
    tmc2240_port_bind(ef->spi_bus);
    if (!tmc2240_port_read(TMC2240_IOIN, &ioin) || !tmc2240_port_read(TMC2240_GSTAT, &gstat) ||
        !tmc2240_port_read(TMC2240_DRVSTATUS, &ef->driver_status)) return MOTION_COMM;
    if ((ioin >> 24) != 0x40 || gstat || (ef->driver_status & 0x1e003000U)) {
        ef->driver_ready = false;
        return MOTION_DEVICE_FAULT;
    }
    ef->last_driver_check_ms = now;
    return MOTION_OK;
}
static motion_result_t queue_burst(EndEffector_t *ef, uint32_t pulses, bool positive, uint32_t now, bool homing) {
    if (!pulses || pulses > 65536) return MOTION_INVALID;
    if (ef->htim->Instance->CR1 & TIM_CR1_CEN) return MOTION_BUSY;
    /* Scheduled SPI service supplies real health. Dispatch never adds another bus job. */
    if ((uint32_t)(now - ef->last_driver_check_ms) > EF_DRIVER_MAX_AGE_MS)
        return end_effector_stop(ef, MOTION_STALE);
    HAL_GPIO_WritePin(DIR_J2_GPIO_Port, DIR_J2_Pin,
                     positive ? ef->config.positive_dir_level : opposite(ef->config.positive_dir_level));
    HAL_GPIO_WritePin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, ef->config.enable_active_level);
    ef->enabled = true; ef->pulses = pulses; ef->start_ms = now; ef->setup_ms = now;
    ef->phase = homing ? EF_HOME_SETUP : EF_SETUP; ef->result = MOTION_BUSY;
    return MOTION_OK;
}
motion_result_t end_effector_start_z(EndEffector_t *ef, float mm, uint32_t now) {
    motion_result_t r = end_effector_preflight(ef, mm);
    if (r != MOTION_OK) return r;
    uint32_t pulses;
    if (!ef_distance_to_steps(mm - ef->absolute_height, ef->config.steps_per_mm, &pulses)) return MOTION_INVALID;
    /* Rounded zero is a no-op. Never load RCR with zero minus one. */
    if (!pulses) return MOTION_OK;
    ef->pending_height = ef->absolute_height + copysignf((float)pulses / ef->config.steps_per_mm, mm - ef->absolute_height);
    return queue_burst(ef, pulses, mm > ef->absolute_height, now, false);
}
motion_result_t end_effector_home(EndEffector_t *ef, uint32_t now) {
    if (!ef || !ef->configured || !ef->driver_ready || !ef->config.homing_valid) return MOTION_NOT_CONFIGURED;
    if (ef->phase != EF_IDLE) return MOTION_BUSY;
    if (ef->result != MOTION_OK && ef->result != MOTION_UNHOMED) return ef->result;
    /* Do not declare a stuck/initially-active switch to be a measured reference. */
    if (HAL_GPIO_ReadPin(J2_HALL_GPIO_Port, J2_HALL_Pin) == ef->config.hall_active_level)
        return end_effector_stop(ef, MOTION_DEVICE_FAULT);
    uint32_t pulses;
    if (!home_steps(&ef->config, &pulses)) return MOTION_INVALID;
    ef->position_valid = false; ef->absolute_height = NAN;
    return queue_burst(ef, pulses, ef->config.home_direction > 0, now, true);
}
static bool start_timer(EndEffector_t *ef, uint32_t hz) {
    TIM_TypeDef *t = ef->htim->Instance;
    if (HAL_TIM_PWM_Stop(ef->htim, TIM_CHANNEL_1) != HAL_OK) return false;
    const uint32_t ticks = ef->config.timer_tick_hz / hz;
    t->CR1 = (t->CR1 & ~(TIM_CR1_DIR | TIM_CR1_CMS)) | TIM_CR1_OPM;
    /* PWM2 starts and ends low. Exactly RCR+1 rising edges, including one pulse. */
    t->CCMR1 = (t->CCMR1 & ~(TIM_CCMR1_OC1M | TIM_CCMR1_CC1S)) | TIM_OCMODE_PWM2;
    t->CCER &= ~TIM_CCER_CC1P;
    t->ARR = ticks - 1; t->CCR1 = ticks / 2; t->RCR = ef->pulses - 1;
    ef->htim->Init.Period = ticks - 1; ef->htim->Init.RepetitionCounter = ef->pulses - 1;
    if (HAL_TIM_GenerateEvent(ef->htim, TIM_EVENTSOURCE_UPDATE) != HAL_OK) return false;
    __HAL_TIM_SET_COUNTER(ef->htim, 0); __HAL_TIM_CLEAR_FLAG(ef->htim, TIM_FLAG_UPDATE);
    return HAL_TIM_PWM_Start(ef->htim, TIM_CHANNEL_1) == HAL_OK;
}
motion_result_t end_effector_stop(EndEffector_t *ef, motion_result_t reason) {
    if (!ef) return MOTION_INVALID;
    /* Also clear CEN/MOE directly if the HAL state machine rejects a stop. */
    ef->htim->Instance->CR1 &= ~TIM_CR1_CEN;
    ef->htim->Instance->BDTR &= ~TIM_BDTR_MOE;
    (void)HAL_TIM_PWM_Stop(ef->htim, ef->step_ch);
    ef->phase = EF_IDLE; ef->position_valid = false; ef->absolute_height = NAN;
    ef->result = (reason == MOTION_OK || reason == MOTION_BUSY) ? MOTION_UNHOMED : reason;
    /* Deliberately retain enable and magnet. A load may fall if either is removed. */
    return ef->result;
}
motion_result_t end_effector_tick(EndEffector_t *ef, uint32_t now) {
    if (!ef) return MOTION_INVALID;
    if (!ef->driver_ready) return ef->result;
    bool home = ef->phase >= EF_HOME_SETUP;
    if (ef->phase != EF_IDLE && (uint32_t)(now - ef->start_ms) >=
        (home ? ef->config.home_timeout_ms : ef->config.move_timeout_ms))
        return end_effector_stop(ef, MOTION_TIMEOUT);
    if (ef->enabled && (uint32_t)(now - ef->last_driver_check_ms) > EF_DRIVER_MAX_AGE_MS)
        return end_effector_stop(ef, MOTION_STALE);
    if (home) {
        bool active = HAL_GPIO_ReadPin(J2_HALL_GPIO_Port, J2_HALL_Pin) == ef->config.hall_active_level;
        if (ef->phase == EF_HOME_DEBOUNCE) {
            if (!active) return end_effector_stop(ef, MOTION_DEVICE_FAULT);
            if ((uint32_t)(now - ef->hall_since_ms) >= ef->config.hall_debounce_ms) {
                ef->absolute_height = ef->config.home_mm; ef->position_valid = true;
                ef->phase = EF_IDLE; ef->result = MOTION_OK;
            }
        } else if (active) {
            if (ef->phase == EF_HOME_SETUP) return end_effector_stop(ef, MOTION_DEVICE_FAULT);
            /* Stop on first edge; debounce only while stationary, never drive farther into the sensor. */
            (void)HAL_TIM_PWM_Stop(ef->htim, ef->step_ch);
            ef->htim->Instance->CR1 &= ~TIM_CR1_CEN;
            ef->htim->Instance->BDTR &= ~TIM_BDTR_MOE;
            ef->phase = EF_HOME_DEBOUNCE; ef->hall_since_ms = now;
        }
    }
    /* Two tick transitions guarantee >=1 ms despite sub-ms tick quantization. */
    if ((ef->phase == EF_SETUP || ef->phase == EF_HOME_SETUP) && (uint32_t)(now - ef->setup_ms) >= 2) {
        if (!start_timer(ef, home ? ef->config.home_pulse_hz : ef->config.pulse_hz))
            return end_effector_stop(ef, MOTION_DEVICE_FAULT);
        ef->phase = home ? EF_HOMING : EF_MOVING;
    } else if ((ef->phase == EF_MOVING || ef->phase == EF_HOMING) && !(ef->htim->Instance->CR1 & TIM_CR1_CEN)) {
        if (!(ef->htim->Instance->SR & TIM_FLAG_UPDATE)) return end_effector_stop(ef, MOTION_DEVICE_FAULT);
        (void)HAL_TIM_PWM_Stop(ef->htim, ef->step_ch);
        if (home) return end_effector_stop(ef, MOTION_TIMEOUT);
        ef->absolute_height = ef->pending_height; ef->phase = EF_IDLE; ef->result = MOTION_OK;
    }
    return ef->result;
}
motion_result_t end_effector_service_driver(EndEffector_t *ef, uint32_t now) {
    if (!ef) return MOTION_INVALID;
    if (!ef->driver_ready) return ef->result;
    if ((uint32_t)(now - ef->last_driver_check_ms) >= EF_DRIVER_POLL_MS) {
        motion_result_t health = driver_health(ef, now);
        if (health != MOTION_OK) return end_effector_stop(ef, health);
    }
    return ef->result;
}
motion_result_t end_effector_recover(EndEffector_t *ef) {
    if (!ef || !ef->configured) return MOTION_NOT_CONFIGURED;
    if (ef->phase != EF_IDLE) return MOTION_BUSY;
    /* Recovery never resets a loaded driver or removes holding current. */
    if (!ef->driver_ready) return MOTION_NOT_CONFIGURED;
    motion_result_t health = driver_health(ef, HAL_GetTick());
    if (health != MOTION_OK) return end_effector_stop(ef, health);
    ef->last_driver_check_ms = HAL_GetTick();
    ef->position_valid = false; ef->absolute_height = NAN; ef->result = MOTION_UNHOMED;
    return MOTION_OK;
}
motion_result_t end_effector_configure_magnet(EndEffector_t *ef, bool confirmed, GPIO_PinState active) {
    if (!ef) return MOTION_INVALID;
    if (ef->magnet_on) return MOTION_BUSY;
    if (!confirmed) return MOTION_NOT_CONFIGURED;
    if (!level_valid(active)) return MOTION_INVALID;
    ef->magnet_active_level = active;
    output_pin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin, opposite(active));
    ef->magnet_configured = true;
    return MOTION_OK;
}
motion_result_t end_effector_set_magnet(EndEffector_t *ef, bool on) {
    if (!ef || !ef->magnet_configured) return MOTION_NOT_CONFIGURED;
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                     on ? ef->magnet_active_level : opposite(ef->magnet_active_level));
    ef->magnet_on = on;
    return MOTION_OK; /* GPIO commanded, not proof of physical pickup or release. */
}
bool end_effector_move_z(EndEffector_t *ef, float mm) { return end_effector_start_z(ef, mm, HAL_GetTick()) == MOTION_OK; }
bool end_effector_check_busy(EndEffector_t *ef) { return ef && ef->phase != EF_IDLE; }
bool end_effector_magnetize(EndEffector_t *ef) { return end_effector_set_magnet(ef, true) == MOTION_OK; }
bool end_effector_demagnetize(EndEffector_t *ef) { return end_effector_set_magnet(ef, false) == MOTION_OK; }
void calibrate_end_effector(EndEffector_t *ef) { if (ef) (void)end_effector_home(ef, HAL_GetTick()); }
bool end_effector_destroy(EndEffector_t *ef, bool block) {
    (void)block;
    if (ef != &instance || ef->phase != EF_IDLE || ef->enabled || ef->magnet_on) return false;
    allocated = false; return true;
}
bool tmc2240_test_spi(SPI_HandleTypeDef spi) {
    uint32_t value;
    tmc2240_port_bind(&spi);
    bool ok = tmc2240_port_read(TMC2240_IOIN, &value) && (value >> 24) == 0x40;
    tmc2240_port_bind(NULL);
    return ok;
}
