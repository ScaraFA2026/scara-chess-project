#include "rotation_axis.h"
#include "main.h"
#include "TMC2240.h"
#include <math.h>
#include <limits.h>
#include <string.h>

static RotationAxis_t instance;
static bool allocated;
static bool level_valid(GPIO_PinState s) { return s == GPIO_PIN_SET || s == GPIO_PIN_RESET; }
static GPIO_PinState opposite(GPIO_PinState s) { return s == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET; }
static bool interval_valid(uint32_t n) { return n > 0 && n <= INT32_MAX; }
static uint32_t lock_irq(void) {
    uint32_t p = __get_PRIMASK();
    __disable_irq();
    return p;
}
static void unlock_irq(uint32_t p) { __set_PRIMASK(p); }
static void invalidate_position(RotationAxis_t *a) {
    a->position_valid = false;
    a->position_steps = a->pending_steps = 0;
    a->absolute_angle = a->pending_angle = NAN;
}
static void output_pin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level) {
    GPIO_InitTypeDef gpio = {0};
    HAL_GPIO_WritePin(port, pin, level);
    gpio.Pin = pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &gpio);
}
static bool pulse_rate_valid(const rotation_config_t *c, uint32_t hz) {
    if (!hz || hz > ROTATION_MAX_PULSE_HZ || !c->timer_tick_hz || hz > c->timer_tick_hz / 2)
        return false;
    uint32_t ticks = c->timer_tick_hz / hz + (c->timer_tick_hz % hz != 0);
    uint32_t microsteps = 256U >> ((c->tmc_chopconf >> 24) & 15U);
    /* >=1 us high/low and conservative fFS <= 8 MHz/512. IRQ delays only
     * lengthen the low interval; neither electrical limit assumes a motor. */
    return ticks >= 2 && ticks <= 65536 && (uint64_t)c->timer_tick_hz <= (uint64_t)15625U * microsteps * ticks &&
           (uint64_t)(ticks / 2U) * 1000000U >= c->timer_tick_hz;
}
static bool home_steps(const rotation_config_t *c, uint32_t *count) {
    double n = (double)c->home_search_deg * c->steps_per_degree;
    if (!isfinite(n) || n < 1 || n > ROTATION_MAX_PULSES)
        return false;
    *count = (uint32_t)floor(n); /* Never exceed the signed-off search distance. */
    return true;
}
RotationAxis_t *rotation_init(SPI_HandleTypeDef *spi, TIM_HandleTypeDef *tim, uint32_t channel) {
    if (!spi || !tim || tim->Instance != TIM3 || channel != TIM_CHANNEL_2 || allocated)
        return NULL;
    memset(&instance, 0, sizeof(instance));
    tmc2240_device_init(&instance.driver, spi, STEP_EF_CS_GPIO_Port, STEP_EF_CS_Pin);
    instance.htim = tim;
    instance.result = MOTION_NOT_CONFIGURED;
    invalidate_position(&instance);
    allocated = true;
    return &instance; /* Allocation makes no output changes. */
}
motion_result_t rotation_configure(RotationAxis_t *a, const rotation_config_t *c) {
    if (!a || !c || !a->htim || a->htim->Instance != TIM3)
        return MOTION_INVALID;
    if (a->phase != ROTATION_IDLE || a->enabled)
        return MOTION_BUSY;
    a->configured = a->driver_ready = false;
    invalidate_position(a);
    a->result = MOTION_NOT_CONFIGURED;
    if (!c->valid || !c->tmc_valid || !c->stop_hold_confirmed)
        return MOTION_NOT_CONFIGURED;
    if (!isfinite(c->steps_per_degree) || c->steps_per_degree <= 0 || !isfinite(c->min_deg) || !isfinite(c->max_deg) ||
        c->min_deg >= c->max_deg || !pulse_rate_valid(c, c->pulse_hz) || !interval_valid(c->move_timeout_ms) ||
        !level_valid(c->positive_dir_level) || !level_valid(c->enable_active_level) || c->tmc_global_scaler > 255 ||
        (c->tmc_gconf & ~0x1f7feU) || (c->tmc_drv_conf & ~0x33U) || (c->tmc_ihold_irun & ~0x0f0f1f1fU) ||
        (c->tmc_global_scaler > 0 && c->tmc_global_scaler < 32) || (c->tmc_gconf & TMC2240_DIRECT_MODE_MASK) ||
        (c->tmc_chopconf & (0x00022000U | TMC2240_DEDGE_MASK | TMC2240_DISS2G_MASK | TMC2240_DISS2VS_MASK)) ||
        !(c->tmc_chopconf & TMC2240_TOFF_MASK) || ((c->tmc_chopconf >> 24) & 15U) > 8)
        return MOTION_INVALID;
    uint32_t apb = HAL_RCC_GetPCLK1Freq();
    uint32_t clock = (RCC->CFGR & RCC_CFGR_PPRE1) ? apb * 2U : apb;
    if (a->htim->Init.Prescaler > 65535U || clock % (a->htim->Init.Prescaler + 1U) ||
        clock / (a->htim->Init.Prescaler + 1U) != c->timer_tick_hz)
        return MOTION_INVALID;
    if (c->homing_valid) {
        uint32_t count;
        if (!rotation_position_config_valid(c) || !isfinite(c->home_search_deg) || c->home_search_deg <= 0 ||
            c->home_search_deg > (double)c->max_deg - c->min_deg || !home_steps(c, &count) ||
            (c->home_direction != -1 && c->home_direction != 1) || !level_valid(c->hall_active_level) ||
            !pulse_rate_valid(c, c->home_pulse_hz) || !interval_valid(c->home_timeout_ms) ||
            !interval_valid(c->hall_debounce_ms) || c->hall_debounce_ms >= c->home_timeout_ms)
            return MOTION_INVALID;
    }
    a->config = *c;
    a->configured = true;
    a->result = MOTION_UNHOMED;
    output_pin(STEP_EF_EN_GPIO_Port, STEP_EF_EN_Pin, opposite(c->enable_active_level));
    output_pin(STEP_EF_DIR_GPIO_Port, STEP_EF_DIR_Pin, c->positive_dir_level);
    return MOTION_OK;
}
motion_result_t rotation_probe(RotationAxis_t *a) {
    uint32_t ioin;
    if (!a)
        return MOTION_INVALID;
    if (!tmc2240_device_read(&a->driver, TMC2240_IOIN, &ioin))
        return MOTION_COMM;
    return (ioin >> 24) == 0x40 ? MOTION_OK : MOTION_DEVICE_FAULT;
}
motion_result_t rotation_prepare_driver(RotationAxis_t *a) {
    if (!a || !a->configured)
        return MOTION_NOT_CONFIGURED;
    if (a->phase != ROTATION_IDLE || a->enabled)
        return MOTION_BUSY;
    a->driver_ready = false;
    invalidate_position(a);
    a->result = MOTION_NOT_CONFIGURED;
    motion_result_t r = rotation_probe(a);
    if (r != MOTION_OK)
        return a->result = r;
    uint32_t gstat;
    if (!tmc2240_device_read(&a->driver, TMC2240_GSTAT, &gstat) ||
        !tmc2240_device_read(&a->driver, TMC2240_DRVSTATUS, &a->driver_status))
        return a->result = MOTION_COMM;
    if ((gstat & ~0x1dU) || (a->driver_status & 0x1e003000U))
        return a->result = MOTION_DEVICE_FAULT;
    if (!tmc2240_device_write(&a->driver, TMC2240_GSTAT, gstat & 0x1dU))
        return a->result = MOTION_COMM;
    const rotation_config_t *c = &a->config;
    const uint8_t reg[] = {TMC2240_GCONF, TMC2240_DRV_CONF, TMC2240_GLOBAL_SCALER, TMC2240_IHOLD_IRUN,
                           TMC2240_CHOPCONF};
    const uint32_t val[] = {c->tmc_gconf, c->tmc_drv_conf, c->tmc_global_scaler, c->tmc_ihold_irun, c->tmc_chopconf};
    const uint32_t mask[] = {0x1f7fe, 0x33, 0xff, 0x0f0f1f1f, 0xfffddfff};
    for (unsigned i = 0; i < 5; ++i)
        if (!tmc2240_device_write_checked(&a->driver, reg[i], val[i], mask[i]))
            return a->result = MOTION_COMM;
    if (!tmc2240_device_read(&a->driver, TMC2240_GSTAT, &gstat) ||
        !tmc2240_device_read(&a->driver, TMC2240_DRVSTATUS, &a->driver_status))
        return a->result = MOTION_COMM;
    if (gstat || (a->driver_status & 0x1e003000U))
        return a->result = MOTION_DEVICE_FAULT;
    a->driver_ready = true;
    a->last_driver_check_ms = HAL_GetTick();
    a->result = MOTION_UNHOMED;
    return MOTION_OK;
}
static motion_result_t plan_move(const RotationAxis_t *a, float deg, rotation_plan_t *plan) {
    if (!a || !isfinite(deg))
        return MOTION_INVALID;
    if (!a->configured || !a->driver_ready)
        return MOTION_NOT_CONFIGURED;
    if (a->phase != ROTATION_IDLE)
        return MOTION_BUSY;
    if (!a->position_valid)
        return MOTION_UNHOMED;
    if (a->result != MOTION_OK)
        return a->result;
    return rotation_plan(&a->config, a->position_steps, deg, plan);
}
motion_result_t rotation_preflight(const RotationAxis_t *a, float deg) {
    rotation_plan_t plan;
    return plan_move(a, deg, &plan);
}
static motion_result_t driver_health(RotationAxis_t *a, uint32_t now) {
    uint32_t ioin, gstat;
    if (!tmc2240_device_read(&a->driver, TMC2240_IOIN, &ioin) ||
        !tmc2240_device_read(&a->driver, TMC2240_GSTAT, &gstat) ||
        !tmc2240_device_read(&a->driver, TMC2240_DRVSTATUS, &a->driver_status))
        return MOTION_COMM;
    if ((ioin >> 24) != 0x40 || gstat || (a->driver_status & 0x1e003000U)) {
        a->driver_ready = false;
        return MOTION_DEVICE_FAULT;
    }
    a->last_driver_check_ms = now;
    return MOTION_OK;
}
/* Caller masks IRQs, or is the dedicated ISR. Force STEP inactive while the
 * channel remains enabled: CC2E=0 alone leaves the AF pad undefined. */
static void halt_pulses(RotationAxis_t *a) {
    TIM_TypeDef *t = a->htim->Instance;
    t->DIER = 0;
    t->CR1 &= ~TIM_CR1_CEN;
    t->CCMR1 = TIM_OCMODE_FORCED_INACTIVE << 8U;
    t->CCER = TIM_CCER_CC2E;
    t->CNT = 0;
    __HAL_TIM_CLEAR_FLAG(a->htim, TIM_FLAG_UPDATE);
    a->pulse_active = false;
}
static motion_result_t queue_burst(RotationAxis_t *a, uint32_t count, bool positive, uint32_t now, bool home) {
    if (!count || count > ROTATION_MAX_PULSES)
        return MOTION_INVALID;
    if (a->htim->Instance->CR1 & TIM_CR1_CEN)
        return MOTION_BUSY;
    if ((uint32_t)(now - a->last_driver_check_ms) > ROTATION_DRIVER_MAX_AGE_MS)
        return rotation_stop(a, MOTION_STALE);
    uint32_t p = lock_irq();
    /* Establish a driven-low AF output before enabling the driver, including
     * the first move after reset when CC2E was still disabled. */
    halt_pulses(a);
    HAL_GPIO_WritePin(STEP_EF_DIR_GPIO_Port, STEP_EF_DIR_Pin,
                      positive ? a->config.positive_dir_level : opposite(a->config.positive_dir_level));
    HAL_GPIO_WritePin(STEP_EF_EN_GPIO_Port, STEP_EF_EN_Pin, a->config.enable_active_level);
    a->enabled = true;
    a->pulses = count;
    a->start_ms = a->setup_ms = now;
    a->pulses_completed = 0;
    a->pulse_active = a->burst_done = a->home_edge = false;
    a->irq_fault = MOTION_OK;
    a->phase = home ? ROTATION_HOME_SETUP : ROTATION_SETUP;
    a->result = MOTION_BUSY;
    unlock_irq(p);
    return MOTION_OK;
}
motion_result_t rotation_start(RotationAxis_t *a, float deg, uint32_t now) {
    rotation_plan_t plan;
    motion_result_t r = plan_move(a, deg, &plan);
    if (r != MOTION_OK || !plan.pulses)
        return r;
    a->pending_steps = plan.target_steps;
    a->pending_angle = (float)plan.achieved_deg;
    return queue_burst(a, plan.pulses, plan.positive, now, false);
}
motion_result_t rotation_home(RotationAxis_t *a, uint32_t now) {
    if (!a || !a->configured || !a->driver_ready || !a->config.homing_valid)
        return MOTION_NOT_CONFIGURED;
    if (a->phase != ROTATION_IDLE)
        return MOTION_BUSY;
    if (a->result != MOTION_OK && a->result != MOTION_UNHOMED)
        return a->result;
    if (HAL_GPIO_ReadPin(EF_HALL_GPIO_Port, EF_HALL_Pin) == a->config.hall_active_level)
        return rotation_stop(a, MOTION_DEVICE_FAULT);
    uint32_t count;
    if (!home_steps(&a->config, &count))
        return MOTION_INVALID;
    invalidate_position(a);
    return queue_burst(a, count, a->config.home_direction > 0, now, true);
}
/* TIM3 has no RCR or MOE. RM0440 TIM2/3/4/5 CR1.OPM clears CEN at UEV;
 * PWM2 is low at CNT=0 and high from CCR2 to ARR. One launch => one rise.
 * URS excludes software UG from update interrupt requests. No slave trigger,
 * DMA request, continuous PWM, or interrupt latency assumption is used. */
static void begin_pulses(RotationAxis_t *a, uint32_t hz) {
    TIM_TypeDef *t = a->htim->Instance;
    uint32_t ticks = a->config.timer_tick_hz / hz + (a->config.timer_tick_hz % hz != 0);
    t->DIER = 0;
    t->CR1 = TIM_CR1_OPM | TIM_CR1_ARPE | TIM_CR1_URS;
    t->SMCR = 0;
    t->CCER = 0;
    t->CCMR1 = (TIM_OCMODE_PWM2 << 8U) | TIM_CCMR1_OC2PE;
    t->PSC = a->htim->Init.Prescaler;
    t->ARR = ticks - 1U;
    t->CCR2 = ticks / 2U;
    t->EGR = TIM_EGR_UG;
    t->CNT = 0;
    __HAL_TIM_CLEAR_FLAG(a->htim, TIM_FLAG_UPDATE);
    t->CCER = TIM_CCER_CC2E;
    a->pulse_active = true;
    t->DIER = TIM_DIER_UIE;
    t->CR1 |= TIM_CR1_CEN;
}
motion_result_t rotation_stop(RotationAxis_t *a, motion_result_t reason) {
    if (!a || !a->htim)
        return MOTION_INVALID;
    uint32_t p = lock_irq();
    halt_pulses(a);
    a->phase = ROTATION_IDLE;
    a->burst_done = a->home_edge = false;
    a->irq_fault = MOTION_OK;
    invalidate_position(a);
    a->result = (reason == MOTION_OK || reason == MOTION_BUSY) ? MOTION_UNHOMED : reason;
    unlock_irq(p);
    return a->result; /* Deliberately retain EN and current; never touch magnet. */
}
motion_result_t rotation_validate_active(const RotationAxis_t *a, uint32_t now) {
    if (!a)
        return MOTION_INVALID;
    if (a->irq_fault != MOTION_OK)
        return a->irq_fault;
    if (a->enabled && a->result != MOTION_OK && a->result != MOTION_BUSY && a->result != MOTION_UNHOMED &&
        a->result != MOTION_CANCELLED)
        return a->result;
    if (!a->driver_ready)
        return MOTION_OK;
    bool home = a->phase >= ROTATION_HOME_SETUP;
    if (a->phase != ROTATION_IDLE &&
        (uint32_t)(now - a->start_ms) >= (home ? a->config.home_timeout_ms : a->config.move_timeout_ms))
        return MOTION_TIMEOUT;
    if (a->enabled && (uint32_t)(now - a->last_driver_check_ms) > ROTATION_DRIVER_MAX_AGE_MS)
        return MOTION_STALE;
    return MOTION_OK;
}
void rotation_timer_irq(void) {
    TIM_TypeDef *t = TIM3;
    if (!(t->SR & TIM_FLAG_UPDATE) || !(t->DIER & TIM_DIER_UIE))
        return;
    if (!allocated) {
        t->DIER = 0;
        t->CR1 &= ~TIM_CR1_CEN;
        t->SR = 0;
        return;
    }
    RotationAxis_t *a = &instance;
    __HAL_TIM_CLEAR_FLAG(a->htim, TIM_FLAG_UPDATE);
    if (!a->pulse_active) {
        halt_pulses(a);
        return;
    }
    if (!a->driver_ready || (t->CR1 & TIM_CR1_CEN) || (a->phase != ROTATION_MOVING && a->phase != ROTATION_HOMING) ||
        a->pulses_completed >= a->pulses) {
        halt_pulses(a);
        a->irq_fault = MOTION_DEVICE_FAULT;
        return;
    }
    a->pulses_completed++;
    uint32_t now = HAL_GetTick();
    motion_result_t r = rotation_validate_active(a, now);
    if (r != MOTION_OK) {
        halt_pulses(a);
        a->irq_fault = r;
        return;
    }
    if (a->phase == ROTATION_HOMING &&
        HAL_GPIO_ReadPin(EF_HALL_GPIO_Port, EF_HALL_Pin) == a->config.hall_active_level) {
        halt_pulses(a);
        a->home_edge_ms = now;
        a->home_edge = true;
        return;
    }
    if (a->pulses_completed == a->pulses) {
        halt_pulses(a);
        a->burst_done = true;
        return;
    }
    /* Previous OPM pulse is complete and low. No re-arm after any gate fails. */
    t->CNT = 0;
    t->CR1 |= TIM_CR1_CEN;
}
motion_result_t rotation_tick(RotationAxis_t *a, uint32_t now) {
    if (!a)
        return MOTION_INVALID;
    uint32_t p = lock_irq();
    motion_result_t r = rotation_validate_active(a, now);
    if (r != MOTION_OK) {
        r = rotation_stop(a, r);
        unlock_irq(p);
        return r;
    }
    if (!a->driver_ready) {
        unlock_irq(p);
        return a->result;
    }
    bool home = a->phase >= ROTATION_HOME_SETUP;
    if (home) {
        bool active = HAL_GPIO_ReadPin(EF_HALL_GPIO_Port, EF_HALL_Pin) == a->config.hall_active_level;
        if (a->phase == ROTATION_HOME_DEBOUNCE) {
            if (!active)
                r = MOTION_DEVICE_FAULT;
            else if ((uint32_t)(now - a->hall_since_ms) >= a->config.hall_debounce_ms) {
                a->position_steps = a->pending_steps = 0;
                a->absolute_angle = a->pending_angle = a->config.home_deg;
                a->position_valid = true;
                a->phase = ROTATION_IDLE;
                a->result = MOTION_OK;
            }
        } else if (a->home_edge || active) {
            if (a->phase == ROTATION_HOME_SETUP || !active)
                r = MOTION_DEVICE_FAULT;
            else {
                halt_pulses(a);
                /* Start debounce on this observed active sample. A delayed main
                 * loop must not credit an unobserved interval after the IRQ. */
                a->hall_since_ms = now;
                a->phase = ROTATION_HOME_DEBOUNCE;
            }
        }
    }
    if (r == MOTION_OK && (a->phase == ROTATION_SETUP || a->phase == ROTATION_HOME_SETUP) &&
        (uint32_t)(now - a->setup_ms) >= 2U) {
        a->phase = home ? ROTATION_HOMING : ROTATION_MOVING;
        begin_pulses(a, home ? a->config.home_pulse_hz : a->config.pulse_hz);
    } else if (r == MOTION_OK && (a->phase == ROTATION_MOVING || a->phase == ROTATION_HOMING)) {
        if (a->burst_done) {
            if (home)
                r = MOTION_TIMEOUT;
            else {
                a->position_steps = a->pending_steps;
                a->absolute_angle = a->pending_angle;
                a->phase = ROTATION_IDLE;
                a->result = MOTION_OK;
            }
        } else if (!a->pulse_active ||
                   (!(a->htim->Instance->CR1 & TIM_CR1_CEN) && !(a->htim->Instance->SR & TIM_FLAG_UPDATE)))
            r = MOTION_DEVICE_FAULT;
    }
    r = r == MOTION_OK ? a->result : rotation_stop(a, r);
    unlock_irq(p);
    return r;
}
motion_result_t rotation_service_driver(RotationAxis_t *a, uint32_t now) {
    if (!a)
        return MOTION_INVALID;
    if (!a->driver_ready)
        return a->result;
    if ((uint32_t)(now - a->last_driver_check_ms) >= ROTATION_DRIVER_POLL_MS) {
        motion_result_t r = driver_health(a, now);
        if (r != MOTION_OK)
            return rotation_stop(a, r);
    }
    return a->result;
}
motion_result_t rotation_recover(RotationAxis_t *a) {
    if (!a || !a->configured || !a->driver_ready)
        return MOTION_NOT_CONFIGURED;
    if (a->phase != ROTATION_IDLE)
        return MOTION_BUSY;
    motion_result_t r = driver_health(a, HAL_GetTick());
    if (r != MOTION_OK)
        return rotation_stop(a, r);
    invalidate_position(a);
    a->result = MOTION_UNHOMED;
    return MOTION_OK;
}
