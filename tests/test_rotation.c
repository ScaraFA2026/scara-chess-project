#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "rotation_axis.h"
#include "main.h"
#include "TMC2240.h"
TIM_TypeDef test_tim3;
RCC_TypeDef test_rcc;
GPIO_TypeDef test_gpio;
uint32_t test_primask;
static uint32_t now_ms, fractional_ticks, frames, edges, writes;
static uint32_t regmap[2][128];
static uint8_t pending[2];
static int spi_failure, ignored_reg = -1;
static bool reset_on_write, spi_busy;
static SPI_HandleTypeDef spi = {.Init = {SPI_DATASIZE_8BIT, SPI_POLARITY_HIGH, SPI_PHASE_2EDGE, SPI_FIRSTBIT_MSB}};
static TIM_HandleTypeDef tim = {.Instance = TIM3, .Init = {.Prescaler = 169}};
static RotationAxis_t *axis;
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 170000000; }
uint32_t HAL_GetTick(void) { return now_ms; }
void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pin, GPIO_PinState s) {
    if (pin == STEP_EF_EN_Pin && s == GPIO_PIN_RESET) {
        assert(test_tim3.CCER == TIM_CCER_CC2E);
        assert((test_tim3.CCMR1 & TIM_CCMR1_OC2M) == (TIM_OCMODE_FORCED_INACTIVE << 8));
    }
    ++writes;
    if (s)
        p->odr |= pin;
    else
        p->odr &= ~pin;
}
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) {
    (void)p;
    (void)g;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *p, uint16_t pin) { return p->idr & pin ? GPIO_PIN_SET : GPIO_PIN_RESET; }
int HAL_SPI_GetState(SPI_HandleTypeDef *s) {
    (void)s;
    return spi_busy ? 1 : HAL_SPI_STATE_READY;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *s, uint8_t *tx, uint8_t *rx, uint16_t n,
                                          uint32_t timeout) {
    (void)s;
    assert(n == 5 && timeout == 2);
    ++frames;
    unsigned selected = (~test_gpio.odr) & (STEP_EF_CS_Pin | CS_J2_SETUP_Pin);
    assert(selected == STEP_EF_CS_Pin || selected == CS_J2_SETUP_Pin);
    if (spi_failure)
        return HAL_TIMEOUT;
    unsigned id = selected == STEP_EF_CS_Pin ? 1 : 0;
    uint32_t value = regmap[id][pending[id]];
    uint8_t r = tx[0] & 127;
    if ((tx[0] & 128) && r != ignored_reg) {
        uint32_t v = ((uint32_t)tx[1] << 24) | ((uint32_t)tx[2] << 16) | ((uint32_t)tx[3] << 8) | tx[4];
        if (r == TMC2240_GSTAT)
            regmap[id][r] &= ~v;
        else
            regmap[id][r] = v;
        if (reset_on_write && r == TMC2240_GCONF)
            regmap[id][TMC2240_GSTAT] |= 1;
    }
    pending[id] = r;
    rx[0] = id;
    rx[1] = value >> 24;
    rx[2] = value >> 16;
    rx[3] = value >> 8;
    rx[4] = value;
    return HAL_OK;
}
static rotation_config_t config(void) {
    return (rotation_config_t){.valid = true,
                               .homing_valid = true,
                               .tmc_valid = true,
                               .stop_hold_confirmed = true,
                               .steps_per_degree = 1,
                               .min_deg = -100000,
                               .max_deg = 100000,
                               .home_deg = 0,
                               .home_search_deg = 30,
                               .timer_tick_hz = 1000000,
                               .pulse_hz = 1000,
                               .move_timeout_ms = 200000,
                               .positive_dir_level = GPIO_PIN_SET,
                               .enable_active_level = GPIO_PIN_RESET,
                               .hall_active_level = GPIO_PIN_RESET,
                               .home_direction = -1,
                               .home_pulse_hz = 500,
                               .home_timeout_ms = 1000,
                               .hall_debounce_ms = 5,
                               .tmc_gconf = 0,
                               .tmc_drv_conf = 0,
                               .tmc_global_scaler = 148,
                               .tmc_ihold_irun = 0x00061f10,
                               .tmc_chopconf = 0x04000003};
}
/* Test fixture, not a deployable physical calibration. Reset memory between
 * independent cases; production never drops a loaded enable for recovery. */
static void fixture(rotation_config_t c) {
    memset(axis, 0, sizeof(*axis));
    memset(&test_tim3, 0, sizeof(test_tim3));
    memset(regmap, 0, sizeof(regmap));
    memset(pending, 0, sizeof(pending));
    test_primask = 0;
    now_ms = 100;
    fractional_ticks = frames = edges = writes = 0;
    spi_failure = 0;
    ignored_reg = -1;
    reset_on_write = spi_busy = false;
    spi.Init.DataSize = SPI_DATASIZE_8BIT;
    tim.Init.Prescaler = 169;
    test_rcc.CFGR = 0;
    test_gpio.odr = STEP_EF_CS_Pin | CS_J2_SETUP_Pin | STEP_EF_EN_Pin | TEST_MAGNET_Pin;
    test_gpio.idr = EF_HALL_Pin;
    axis->htim = &tim;
    tmc2240_device_init(&axis->driver, &spi, STEP_EF_CS_GPIO_Port, STEP_EF_CS_Pin);
    regmap[0][TMC2240_IOIN] = regmap[1][TMC2240_IOIN] = 0x40000000;
    assert(rotation_configure(axis, &c) == MOTION_OK);
    assert(rotation_prepare_driver(axis) == MOTION_OK);
}
static void advance_ms(uint32_t n) { now_ms += n; }
/* Register-level timer model follows the documented OPM/PWM2 semantics. A
 * delayed handler must not turn a hardware one-shot into a pulse train. */
static void timer_advance(uint32_t ticks) {
    while (ticks--) {
        if (++fractional_ticks == 1000) {
            fractional_ticks = 0;
            ++now_ms;
        }
        if (!(test_tim3.CR1 & TIM_CR1_CEN))
            continue;
        assert(test_tim3.CR1 & TIM_CR1_OPM);
        assert(test_tim3.CR1 & TIM_CR1_URS);
        assert(test_tim3.SMCR == 0 && test_tim3.DIER == TIM_DIER_UIE);
        assert(test_tim3.CCMR1 == ((TIM_OCMODE_PWM2 << 8) | TIM_CCMR1_OC2PE));
        assert(test_tim3.CCER == TIM_CCER_CC2E);
        if (test_tim3.CNT == test_tim3.ARR) {
            test_tim3.CNT = 0;
            test_tim3.CR1 &= ~TIM_CR1_CEN;
            test_tim3.SR |= TIM_FLAG_UPDATE;
        } else if (++test_tim3.CNT == test_tim3.CCR2)
            ++edges;
    }
}
static void irq(void) {
    uint32_t old = frames;
    assert(!test_primask);
    rotation_timer_irq();
    assert(frames == old);
}
static motion_result_t tick(void) {
    uint32_t old = frames;
    motion_result_t r = rotation_tick(axis, now_ms);
    assert(frames == old);
    assert(!test_primask);
    return r;
}
static void synthetic_home(void) {
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    assert(!(test_tim3.CR1 & TIM_CR1_CEN));
    advance_ms(1);
    assert(tick() == MOTION_BUSY);
    assert(!(test_tim3.CR1 & TIM_CR1_CEN));
    advance_ms(1);
    assert(tick() == MOTION_BUSY);
    assert(test_tim3.CR1 & TIM_CR1_CEN);
    timer_advance(2000);
    test_gpio.idr = 0;
    irq();
    assert(axis->home_edge && !(test_tim3.CR1 & TIM_CR1_CEN));
    assert(tick() == MOTION_BUSY);
    assert(axis->phase == ROTATION_HOME_DEBOUNCE);
    advance_ms(4);
    assert(tick() == MOTION_BUSY);
    advance_ms(1);
    assert(tick() == MOTION_OK);
    assert(axis->position_valid && axis->position_steps == 0 && axis->enabled);
    test_gpio.idr = EF_HALL_Pin;
    edges = 0;
}
static void start(float target) {
    assert(rotation_start(axis, target, now_ms) == MOTION_OK);
    advance_ms(2);
    assert(tick() == MOTION_BUSY);
}
static void test_counts(void) {
    const uint32_t counts[] = {1, 2, 17, 65536};
    for (unsigned n = 0; n < sizeof(counts) / sizeof(counts[0]); ++n) {
        fixture(config());
        synthetic_home();
        start((float)counts[n]);
        for (uint32_t i = 0; i < counts[n]; ++i) {
            timer_advance(test_tim3.ARR + 1);
            assert(edges == i + 1);
            irq();
            if ((uint32_t)(now_ms - axis->last_driver_check_ms) >= 20)
                (void)rotation_service_driver(axis, now_ms);
        }
        assert(axis->pulses_completed == counts[n] && axis->burst_done);
        assert(!(test_tim3.CR1 & TIM_CR1_CEN));
        timer_advance(1000);
        irq();
        assert(edges == counts[n]);
        assert(tick() == MOTION_OK);
        assert(axis->position_steps == (int64_t)counts[n]);
        uint32_t previous = edges;
        assert(rotation_start(axis, (float)counts[n], now_ms) == MOTION_OK);
        timer_advance(1000);
        irq();
        assert(edges == previous);
        assert(axis->phase == ROTATION_IDLE);
    }
    fixture(config());
    synthetic_home();
    start(-2);
    assert(!(test_gpio.odr & STEP_EF_DIR_Pin));
    timer_advance(test_tim3.ARR + 1);
    irq();
    timer_advance(test_tim3.ARR + 1);
    irq();
    assert(tick() == MOTION_OK);
    assert(axis->position_steps == -2);
}
static void test_stalls_stop_and_recover(void) {
    fixture(config());
    synthetic_home();
    start(10);
    timer_advance(10000);
    assert(edges == 1 && !(test_tim3.CR1 & TIM_CR1_CEN));
    timer_advance(10000);
    assert(edges == 1);
    irq(); /* delayed but still fresh, exactly next pulse */
    timer_advance(test_tim3.ARR + 1);
    assert(edges == 2);
    advance_ms(41);
    irq();
    assert(axis->irq_fault == MOTION_STALE && !(test_tim3.CR1 & TIM_CR1_CEN));
    assert(tick() == MOTION_STALE && !axis->position_valid);
    assert(!(test_gpio.odr & STEP_EF_EN_Pin) && (test_gpio.odr & TEST_MAGNET_Pin));
    uint32_t old = frames;
    assert(rotation_prepare_driver(axis) == MOTION_BUSY);
    assert(frames == old);
    assert(rotation_recover(axis) == MOTION_OK && axis->result == MOTION_UNHOMED);
    assert(!(test_gpio.odr & STEP_EF_EN_Pin));
    assert(rotation_start(axis, 2, now_ms) == MOTION_UNHOMED);
    synthetic_home();
    start(5);
    timer_advance(test_tim3.CCR2 + 1);
    assert(edges == 1);
    assert(rotation_stop(axis, MOTION_COMM) == MOTION_COMM);
    timer_advance(100000);
    irq();
    assert(edges == 1 && !axis->position_valid);
    assert(!(test_gpio.odr & STEP_EF_EN_Pin) && (test_gpio.odr & TEST_MAGNET_Pin));
    fixture(config());
    synthetic_home();
    start(10);
    axis->config.move_timeout_ms = 3;
    timer_advance(test_tim3.ARR + 1);
    advance_ms(1);
    irq();
    assert(axis->irq_fault == MOTION_TIMEOUT);
    assert(tick() == MOTION_TIMEOUT);
    fixture(config());
    synthetic_home();
    start(10);
    test_tim3.CR1 &= ~TIM_CR1_CEN;
    assert(tick() == MOTION_DEVICE_FAULT);
    fixture(config());
    synthetic_home();
    start(10);
    timer_advance(test_tim3.ARR + 1);
    assert(test_tim3.SR & TIM_FLAG_UPDATE);
    test_primask = 1;
    assert(rotation_stop(axis, MOTION_COMM) == MOTION_COMM);
    assert(test_primask == 1);
    test_primask = 0;
    irq();
    timer_advance(10000);
    assert(edges == 1 && !(test_tim3.DIER & TIM_DIER_UIE));
    assert((test_tim3.CCMR1 & TIM_CCMR1_OC2M) == (TIM_OCMODE_FORCED_INACTIVE << 8));
    fixture(config());
    synthetic_home();
    start(10);
    test_tim3.SR |= TIM_FLAG_UPDATE;
    irq();
    assert(tick() == MOTION_DEVICE_FAULT && edges == 0);
}
static void test_homing(void) {
    fixture(config());
    test_gpio.idr = 0;
    assert(rotation_home(axis, now_ms) == MOTION_DEVICE_FAULT);
    assert(edges == 0);
    fixture(config());
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    test_gpio.idr = 0;
    advance_ms(2);
    assert(tick() == MOTION_DEVICE_FAULT && edges == 0);
    fixture(config());
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    advance_ms(2);
    tick();
    timer_advance(2000);
    test_gpio.idr = 0;
    irq();
    tick();
    test_gpio.idr = EF_HALL_Pin;
    assert(tick() == MOTION_DEVICE_FAULT && !axis->position_valid);
    fixture(config());
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    advance_ms(2);
    tick();
    for (unsigned i = 0; i < 30; ++i) {
        timer_advance(2000);
        irq();
        if (now_ms - axis->last_driver_check_ms >= 20)
            (void)rotation_service_driver(axis, now_ms);
    }
    assert(edges == 30);
    assert(tick() == MOTION_TIMEOUT && !axis->position_valid);
    fixture(config());
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    advance_ms(2);
    tick();
    timer_advance(2000);
    test_gpio.idr = 0;
    irq();
    advance_ms(10);
    tick();
    assert(axis->phase == ROTATION_HOME_DEBOUNCE);
    advance_ms(4);
    assert(tick() == MOTION_BUSY);
    advance_ms(1);
    assert(tick() == MOTION_OK);
    fixture(config());
    assert(rotation_home(axis, now_ms) == MOTION_OK);
    advance_ms(2);
    tick();
    timer_advance(2000);
    test_gpio.idr = 0;
    irq();
    test_gpio.idr = EF_HALL_Pin;
    assert(tick() == MOTION_DEVICE_FAULT && !axis->position_valid);
}
static void test_driver_and_config(void) {
    fixture(config());
    assert(rotation_start(axis, 1, now_ms) == MOTION_UNHOMED);
    uint32_t v;
    tmc2240_port_bind(&spi);
    assert(tmc2240_port_write(0x10, 0xabc));
    assert(tmc2240_device_write(&axis->driver, 0x10, 0xdef));
    assert(tmc2240_port_read(0x10, &v) && v == 0xabc);
    assert(tmc2240_device_read(&axis->driver, 0x10, &v) && v == 0xdef);
    assert(tmc2240_port_status() == 0 && axis->driver.last_status == 1);
    spi_failure = 1;
    assert(rotation_probe(axis) == MOTION_COMM);
    assert((test_gpio.odr & (STEP_EF_CS_Pin | CS_J2_SETUP_Pin)) == (STEP_EF_CS_Pin | CS_J2_SETUP_Pin));
    spi_failure = 0;
    spi_busy = true;
    uint32_t old = frames;
    assert(rotation_probe(axis) == MOTION_COMM && frames == old);
    spi_busy = false;
    fixture(config());
    ignored_reg = TMC2240_CHOPCONF;
    regmap[1][TMC2240_CHOPCONF] = 0;
    assert(rotation_prepare_driver(axis) == MOTION_COMM && !axis->driver_ready);
    fixture(config());
    reset_on_write = true;
    assert(rotation_prepare_driver(axis) == MOTION_DEVICE_FAULT);
    fixture(config());
    synthetic_home();
    regmap[1][TMC2240_GSTAT] = 1;
    advance_ms(20);
    assert(rotation_service_driver(axis, now_ms) == MOTION_DEVICE_FAULT && !axis->driver_ready);
    assert(rotation_recover(axis) == MOTION_NOT_CONFIGURED && !(test_gpio.odr & STEP_EF_EN_Pin));
    fixture(config());
    rotation_config_t c = config();
    c.valid = false;
    assert(rotation_configure(axis, &c) == MOTION_NOT_CONFIGURED);
    c = config();
    c.steps_per_degree = NAN;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.pulse_hz = ROTATION_MAX_PULSE_HZ + 1;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.home_pulse_hz = ROTATION_MAX_PULSE_HZ + 1;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.hall_active_level = (GPIO_PinState)99;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.tmc_chopconf |= TMC2240_DEDGE_MASK;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.home_search_deg = .1f;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    tim.Init.Prescaler = 168;
    assert(rotation_configure(axis, &c) == MOTION_INVALID);
    c = config();
    c.pulse_hz = 900;
    fixture(c);
    synthetic_home();
    start(2);
    assert(test_tim3.ARR == 1111); /* ceil(1 MHz / 900 Hz), never exceed requested cadence */
    timer_advance(1112);
    irq();
    timer_advance(1112);
    irq();
    assert(tick() == MOTION_OK && edges == 2);
}
static void test_planner_and_wrap(void) {
    rotation_config_t c = config();
    rotation_plan_t p;
    assert(rotation_plan(&c, 0, 0.5f, &p) == MOTION_OK && p.target_steps == 1);
    assert(rotation_plan(&c, 1, 0.5f, &p) == MOTION_OK && p.pulses == 0);
    assert(rotation_plan(&c, 0, -0.5f, &p) == MOTION_OK && p.target_steps == -1);
    assert(rotation_plan(&c, 0, 65537, &p) == MOTION_INVALID);
    assert(rotation_plan(&c, 0, NAN, &p) == MOTION_INVALID);
    c.min_deg = -.75f;
    c.max_deg = .75f;
    assert(rotation_plan(&c, 0, .75f, &p) == MOTION_INVALID);
    fixture(config());
    synthetic_home();
    now_ms = UINT32_MAX - 1;
    axis->last_driver_check_ms = now_ms;
    assert(rotation_start(axis, 1, now_ms) == MOTION_OK);
    advance_ms(2);
    assert(tick() == MOTION_BUSY);
    timer_advance(test_tim3.ARR + 1);
    irq();
    assert(tick() == MOTION_OK && axis->position_steps == 1);
    RotationAxis_t before = *axis;
    TIM_TypeDef timer = test_tim3;
    GPIO_TypeDef gpio = test_gpio;
    uint32_t oldframes = frames, oldwrites = writes;
    assert(rotation_validate_active(axis, now_ms) == MOTION_OK);
    assert(memcmp(&before, axis, sizeof(before)) == 0 && memcmp(&timer, &test_tim3, sizeof(timer)) == 0);
    assert(memcmp(&gpio, &test_gpio, sizeof(gpio)) == 0 && frames == oldframes && writes == oldwrites);
    axis->result=MOTION_CANCELLED;
    assert(rotation_validate_active(axis,now_ms)==MOTION_OK);
    assert(rotation_validate_active(axis,axis->last_driver_check_ms+ROTATION_DRIVER_MAX_AGE_MS+1)==MOTION_STALE);
    axis->result=MOTION_DEVICE_FAULT;
    assert(rotation_validate_active(axis,now_ms)==MOTION_DEVICE_FAULT);
}
int main(void) {
    assert(rotation_init(NULL, &tim, TIM_CHANNEL_2) == NULL);
    axis = rotation_init(&spi, &tim, TIM_CHANNEL_2);
    assert(axis);
    assert(rotation_init(&spi, &tim, TIM_CHANNEL_2) == NULL);
    test_counts();
    test_stalls_stop_and_recover();
    test_homing();
    test_driver_and_config();
    test_planner_and_wrap();
    puts("rotation: exact counts, stalls, hold recovery, homing, SPI isolation, calibration and wrap PASS");
    return 0;
}
