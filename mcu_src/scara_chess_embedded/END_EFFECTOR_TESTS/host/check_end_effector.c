/* Production end_effector and TMC transport/register logic, simulated GPIO/SPI
 * and timer update events. These checks cannot establish mechanical motion. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "end_effector.h"
#include "TMC2240.h"

GPIO_TypeDef gpio_a, gpio_b, gpio_c;
TIM_TypeDef host_lift_timer, host_rotation_timer;
TIM_HandleTypeDef htim1 = { &host_lift_timer }, htim3 = { &host_rotation_timer };
SPI_HandleTypeDef hspi3;
RCC_TypeDef rcc;
static EndEffector_t *ef;
static uint32_t now, fraction_us, primask, pulses[2], transfers[2];
static uint32_t registers[2][128], input_xor[2];
static uint8_t requested[2];
static bool spi_failure[2], timer_failure[2], in_interrupt;
extern void TIM1_UP_TIM16_IRQHandler(void);
extern void TIM3_IRQHandler(void);

uint32_t host_get_primask(void) { return primask; }
void host_disable_irq(void) { primask = 1; }
void host_set_primask(uint32_t value) { primask = value; }
uint32_t HAL_GetTick(void) { return now; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 85000000U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 170000000U; }
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    if (state) port->pins |= pin;
    else port->pins &= ~pin;
}
static unsigned channel_id(TIM_HandleTypeDef *timer, uint32_t channel)
{
    if (timer == &htim1) { assert(channel == TIM_CHANNEL_1); return 0; }
    assert(timer == &htim3 && channel == TIM_CHANNEL_2);
    return 1;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx,
                                         uint8_t *rx, uint16_t count, uint32_t timeout)
{
    assert(spi == &hspi3 && count == 5 && timeout == 2);
    assert(!in_interrupt); /* No bus transaction from timer/SysTick callbacks. */
    bool lift_selected = !(gpio_c.pins & CS_J2_SETUP_Pin);
    bool rotation_selected = !(gpio_a.pins & STEP_EF_CS_Pin);
    assert(lift_selected != rotation_selected);
    assert((gpio_c.pins & CS_SCREEN1_Pin) &&
           (gpio_a.pins & CS_SCREEN2_Pin) && (gpio_a.pins & CS_SCREEN3_Pin));
    unsigned id = rotation_selected ? 1 : 0;
    ++transfers[id];
    if (spi_failure[id]) return HAL_ERROR;
    bool disabled = id ? !!(gpio_b.pins & STEP_EF_EN_Pin) : !!(gpio_a.pins & STEP_J2_EN_Pin);
    bool direction = id ? !!(gpio_b.pins & STEP_EF_DIR_Pin) : !!(gpio_c.pins & DIR_J2_Pin);
    registers[id][TMC2240_IOIN] = (0x40000000U |
        (disabled ? TMC2240_DRV_ENN_MASK : 0) |
        (direction ? TMC2240_DIR_MASK : 0)) ^ input_xor[id];
    uint32_t value = registers[id][requested[id]];
    rx[0] = 0; rx[1] = value >> 24; rx[2] = value >> 16; rx[3] = value >> 8; rx[4] = value;
    uint8_t address = tx[0] & 0x7f;
    if (tx[0] & 0x80) {
        value = (uint32_t)tx[1] << 24 | (uint32_t)tx[2] << 16 | (uint32_t)tx[3] << 8 | tx[4];
        if (address == TMC2240_GSTAT) registers[id][address] &= ~value;
        else registers[id][address] = value;
    } else requested[id] = address;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer,
                                            TIM_OC_InitTypeDef *pwm, uint32_t channel)
{
    unsigned id = channel_id(timer, channel);
    assert(pwm->OCMode == TIM_OCMODE_PWM2);
    assert(pwm->Pulse == (id ? 1000U : 62U));
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)channel_id(timer, channel);
    timer->Instance->CR1 &= ~TIM_CR1_CEN;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    unsigned id = channel_id(timer, channel);
    assert(timer->Instance->CNT == 0 && !(timer->Instance->SR & TIM_FLAG_UPDATE));
    assert(timer->Instance->DIER & TIM_IT_UPDATE);
    if (timer_failure[id]) return HAL_ERROR;
    timer->Instance->CR1 |= TIM_CR1_CEN;
    return HAL_OK;
}
void HAL_NVIC_SetPriority(IRQn_Type irq, unsigned priority, unsigned subpriority)
{
    assert(irq == TIM1_UP_TIM16_IRQn || irq == TIM3_IRQn);
    assert(priority == 2 && subpriority == 0);
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq)
{
    assert(irq == TIM1_UP_TIM16_IRQn || irq == TIM3_IRQn);
}
static bool enabled(unsigned id)
{
    return id ? !(gpio_b.pins & STEP_EF_EN_Pin) : !(gpio_a.pins & STEP_J2_EN_Pin);
}
static bool running(unsigned id)
{
    return !!((id ? host_rotation_timer.CR1 : host_lift_timer.CR1) & TIM_CR1_CEN);
}
static void tick(void)
{
    assert(primask == 0);
    in_interrupt = true;
    end_effector_tick();
    in_interrupt = false;
}
static void advance_ms(uint32_t milliseconds)
{
    now += milliseconds;
    tick();
    end_effector_run(ef);
}
static void pulse(unsigned id)
{
    TIM_TypeDef *timer = id ? &host_rotation_timer : &host_lift_timer;
    assert(running(id) && enabled(id) && (timer->DIER & TIM_IT_UPDATE));
    assert(primask == 0);
    fraction_us += id ? 2000U : 125U;
    now += fraction_us / 1000U;
    fraction_us %= 1000U;
    ++pulses[id];
    timer->SR |= TIM_FLAG_UPDATE;
    in_interrupt = true;
    if (id) TIM3_IRQHandler(); else TIM1_UP_TIM16_IRQHandler();
    in_interrupt = false;
    tick();
}
static void finish(unsigned id, unsigned count)
{
    uint32_t other_count = pulses[!id];
    for (unsigned i = 0; i < count; ++i) pulse(id);
    assert(!running(id));
    assert((id ? host_rotation_timer.CNT : host_lift_timer.CNT) == 0);
    assert(pulses[!id] == other_count);
    end_effector_run(ef);
    assert(end_effector_error(ef) == EF_OK);
}
void host_wfi(void)
{
    /* Blocking destroy can finish outstanding movement with interrupts alive. */
    if (running(0)) pulse(0);
    else if (running(1)) pulse(1);
    else { ++now; tick(); }
}
static void destroy(void)
{
    if (!ef) return;
    end_effector_halt(ef);
    assert(end_effector_destroy(ef, false));
    assert(!enabled(0) && !enabled(1));
    assert(!(gpio_b.pins & ELECTRO_MAGNET_TOGGLE_Pin));
    ef = NULL;
}
static void reset(void)
{
    destroy();
    memset(registers, 0, sizeof registers);
    memset(spi_failure, 0, sizeof spi_failure);
    memset(timer_failure, 0, sizeof timer_failure);
    memset(input_xor, 0, sizeof input_xor);
    memset(requested, 0, sizeof requested);
    memset(pulses, 0, sizeof pulses);
    memset(transfers, 0, sizeof transfers);
    host_lift_timer = (TIM_TypeDef){0}; host_rotation_timer = (TIM_TypeDef){0};
    gpio_a = (GPIO_TypeDef){0}; gpio_b = (GPIO_TypeDef){0}; gpio_c = (GPIO_TypeDef){0};
    now = fraction_us = primask = 0;
    rcc.CFGR = RCC_CFGR_PPRE1; /* APB1 divided, APB2 undivided: both timers 170 MHz. */
    registers[0][TMC2240_GSTAT] = registers[1][TMC2240_GSTAT] = 0x1f;
    ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    assert(ef && end_effector_error(ef) == EF_OK);
    assert(host_lift_timer.PSC == 169 && host_lift_timer.ARR == 124);
    assert(host_rotation_timer.PSC == 169 && host_rotation_timer.ARR == 1999);
    assert(!enabled(0) && !enabled(1));
    assert(transfers[0] && transfers[1]);
    assert(!end_effector_magnet_is_on(ef));
    assert(end_effector_height(ef) == 0 && end_effector_rotation(ef) == 0);
}
static void motion_checks(void)
{
    reset();
    assert(!end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1));
    assert(!end_effector_move_to_height(ef, NAN));
    assert(!end_effector_move_to_height(ef, -1));
    assert(!end_effector_move_to_height(ef, 201));
    assert(!end_effector_move_z(ef, INFINITY));
    assert(!end_effector_rotate(ef, NAN));
    assert(!end_effector_rotate(ef, 361));
    assert(!end_effector_rotate(ef, -361));
    assert(!end_effector_pickup(ef, 0, 0, 90));
    assert(!end_effector_pickup(ef, 70, 71, 90));
    assert(!end_effector_pickup(ef, 70, 0, INFINITY));
    assert(!end_effector_check_busy(ef));
    assert(end_effector_move_to_height(ef, 0));
    assert(!end_effector_check_busy(ef) && !running(0));
    assert(end_effector_rotate(ef, 0));
    assert(!end_effector_check_busy(ef) && !running(1));

    /* 80,000 lift pulses exceed the obsolete TIM1 repetition-counter limit. */
    assert(end_effector_move_to_height(ef, 200));
    assert(!!(gpio_c.pins & DIR_J2_Pin) == EF_LIFT_DOWN_DIR_HIGH);
    assert(!end_effector_rotate(ef, 90));
    assert(!end_effector_move_to_height(ef, 0));
    assert(!end_effector_destroy(ef, false));
    /* An update on the inactive rotation timer must not consume lift pulses. */
    host_rotation_timer.SR |= TIM_FLAG_UPDATE;
    in_interrupt = true; TIM3_IRQHandler(); in_interrupt = false;
    finish(0, 80000);
    assert(end_effector_height(ef) == 200 && enabled(0));
    assert(!end_effector_check_busy(ef));
    assert(end_effector_move_z(ef, -200));
    assert(!!(gpio_c.pins & DIR_J2_Pin) == !EF_LIFT_DOWN_DIR_HIGH);
    finish(0, 80000);
    assert(end_effector_height(ef) == 0);

    assert(end_effector_move_to_height(ef, .002f)); finish(0, 1);
    assert(end_effector_move_to_height(ef, .0022f));
    assert(!end_effector_check_busy(ef));
    assert(end_effector_move_to_height(ef, 0)); finish(0, 1);
    assert(end_effector_height(ef) == 0);

    assert(end_effector_rotate(ef, 90));
    assert(!!(gpio_b.pins & STEP_EF_DIR_Pin) == EF_ROTATION_POSITIVE_DIR_HIGH);
    assert(!end_effector_move_z(ef, 1));
    finish(1, 1600); assert(fabsf(end_effector_rotation(ef) - 90) < 1e-4f && enabled(1));
    assert(end_effector_rotate(ef, 90)); finish(1, 1600);
    assert(fabsf(end_effector_rotation(ef) - 180) < 1e-4f); /* Relative, not absolute target. */
    assert(end_effector_rotate(ef, -180));
    assert(!!(gpio_b.pins & STEP_EF_DIR_Pin) == !EF_ROTATION_POSITIVE_DIR_HIGH);
    finish(1, 3200); assert(end_effector_rotation(ef) == 0);
    assert(!end_effector_check_busy(ef));
}
static void sequence_checks(void)
{
    reset();
    assert(end_effector_pickup(ef, 1, 0, 90));
    assert(end_effector_check_busy(ef));
    assert(!end_effector_magnet_is_on(ef) && !running(1));
    assert(!end_effector_pickup(ef, 1, 0, 90));
    finish(0, 400);
    assert(end_effector_magnet_is_on(ef));
    assert(!running(0) && !running(1) && end_effector_check_busy(ef));
    assert(!end_effector_rotate(ef, 10));
    advance_ms(EF_PICKUP_DWELL_MS - 1);
    assert(!running(0) && !running(1));
    advance_ms(1);
    assert(running(0) && !running(1));
    assert(!!(gpio_c.pins & DIR_J2_Pin) == !EF_LIFT_DOWN_DIR_HIGH);
    finish(0, 400);
    assert(end_effector_height(ef) == 0 && running(1));
    assert(end_effector_magnet_is_on(ef));
    finish(1, 1600);
    assert(!end_effector_check_busy(ef) && end_effector_magnet_is_on(ef));
    assert(fabsf(end_effector_rotation(ef) - 90) < 1e-4f && enabled(0) && enabled(1));
    assert(end_effector_place(ef, 1, 0));
    finish(0, 400);
    assert(!end_effector_magnet_is_on(ef) && !running(0));
    advance_ms(EF_RELEASE_DWELL_MS - 1);
    assert(!running(0) && !running(1) && end_effector_check_busy(ef));
    advance_ms(1);
    assert(running(0));
    finish(0, 400);
    assert(!end_effector_check_busy(ef) && end_effector_height(ef) == 0);
    assert(fabsf(end_effector_rotation(ef) - 90) < 1e-4f); /* Place never resets orientation. */
    advance_ms(100);
    assert(!running(0) && !running(1)); /* Rejected requests were not queued. */
}
static void lifetime_checks(void)
{
    reset();
    assert(!end_effector_place(ef, 1, 0)); /* No piece is held yet. */
    assert(!end_effector_move_to_height(NULL, 1));
    assert(!end_effector_rotate(NULL, 90));
    assert(!end_effector_magnetize(NULL));
    assert(!end_effector_demagnetize(NULL));
    assert(!end_effector_destroy(NULL, false));
    assert(end_effector_move_to_height(ef, .32f));
    assert(end_effector_destroy(ef, true));
    assert(pulses[0] == 128 && !running(0) && !enabled(0) && !enabled(1));
    ef = NULL;
    /* A failed second-driver startup must leave neither motor energized, and
     * should not permanently claim the singleton or SPI error latch. */
    spi_failure[1] = true;
    assert(!end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1));
    assert(!enabled(0) && !enabled(1));
    assert((gpio_c.pins & CS_J2_SETUP_Pin) && (gpio_a.pins & STEP_EF_CS_Pin));
    spi_failure[1] = false;
    ef = end_effector_init(&hspi3, &htim1, TIM_CHANNEL_1);
    assert(ef && end_effector_error(ef) == EF_OK);
}
static void fault_checks(void)
{
    reset();
    assert(end_effector_magnetize(ef));
    assert(end_effector_move_to_height(ef, 1));
    pulse(0); pulse(0);
    end_effector_halt(ef);
    assert(end_effector_error(ef) == EF_HALTED && !end_effector_check_busy(ef));
    assert(!running(0) && !running(1) && enabled(0));
    assert(end_effector_magnet_is_on(ef));
    assert(fabsf(end_effector_height(ef) - .005f) < 1e-6f);
    assert(!end_effector_move_to_height(ef, 0));
    assert(end_effector_demagnetize(ef) && !end_effector_magnet_is_on(ef));

    reset(); assert(end_effector_magnetize(ef));
    assert(end_effector_move_to_height(ef, 1));
    advance_ms(1049);
    assert(end_effector_error(ef) == EF_OK && running(0));
    advance_ms(1);
    assert(end_effector_error(ef) == EF_DEADLINE_ERROR);
    assert(!running(0) && enabled(0) && end_effector_magnet_is_on(ef));

    reset(); assert(end_effector_magnetize(ef));
    assert(end_effector_rotate(ef, 90));
    advance_ms(4199);
    assert(end_effector_error(ef) == EF_OK && running(1));
    advance_ms(1);
    assert(end_effector_error(ef) == EF_DEADLINE_ERROR);
    assert(!running(1) && enabled(1) && end_effector_magnet_is_on(ef));

    for (unsigned id = 0; id < 2; ++id) {
        reset(); assert(end_effector_magnetize(ef));
        assert(id ? end_effector_rotate(ef, 90) : end_effector_move_to_height(ef, 1));
        registers[id][TMC2240_GSTAT] = 0x10;
        advance_ms(100);
        assert(end_effector_error(ef) == EF_DRIVER_ERROR);
        assert(!running(0) && !running(1) && !enabled(id));
        assert(end_effector_magnet_is_on(ef));

        reset(); assert(end_effector_magnetize(ef));
        assert(id ? end_effector_rotate(ef, 90) : end_effector_move_to_height(ef, 1));
        spi_failure[id] = true;
        advance_ms(100);
        assert(end_effector_error(ef) == EF_SPI_ERROR);
        assert(!running(0) && !running(1) && !enabled(id));
        assert(end_effector_magnet_is_on(ef));
        assert((gpio_c.pins & CS_J2_SETUP_Pin) && (gpio_a.pins & STEP_EF_CS_Pin));
        uint32_t failed_transfers = transfers[id];
        spi_failure[id] = false;
        assert(!end_effector_rotate(ef, 1));
        advance_ms(100);
        assert(transfers[id] == failed_transfers); /* Latched, no silent recovery. */

        reset(); input_xor[id] = TMC2240_DIR_MASK;
        assert(!(id ? end_effector_rotate(ef, 90) : end_effector_move_to_height(ef, 1)));
        assert(end_effector_error(ef) == EF_INPUT_ERROR && !enabled(id));
        assert(!running(0) && !running(1));

        reset(); timer_failure[id] = true;
        assert(!(id ? end_effector_rotate(ef, 90) : end_effector_move_to_height(ef, 1)));
        assert(end_effector_error(ef) == EF_TIMER_ERROR);
        assert(!running(0) && !running(1));
    }
    reset();
    now = UINT32_MAX - 20U;
    assert(end_effector_pickup(ef, .0025f, 0, 0)); finish(0, 1);
    advance_ms(EF_PICKUP_DWELL_MS - 1); assert(!running(0));
    advance_ms(1); assert(running(0)); finish(0, 1);
    end_effector_run(ef);
    assert(!end_effector_check_busy(ef)); /* Millisecond rollover preserves dwell. */
    destroy();
}
int main(void)
{
    if (EF_ROTATION_GEAR_RATIO > 100000.0f) {
        /* 200,000:1 keeps 360 degrees within int32 pulse coordinates, but its
         * 500 Hz duration exceeds the allowed deadline. Reject the entire
         * pickup before lowering, rather than silently skipping rotation. */
        reset();
        assert(!end_effector_rotate(ef, 360));
        assert(!end_effector_rotate(ef, -360));
        assert(!end_effector_pickup(ef, 1, 0, 360));
        assert(!end_effector_pickup(ef, 1, 0, -360));
        assert(!running(0) && !running(1) && !end_effector_check_busy(ef));
        assert(!end_effector_magnet_is_on(ef) && pulses[0] == 0 && pulses[1] == 0);
        assert(end_effector_error(ef) == EF_OK);
        assert(end_effector_move_to_height(ef, .0025f)); finish(0, 1);
        destroy();
        puts("PASS end-effector: oversized rotation deadline rejected before pickup motion");
        return 0;
    }
    motion_checks();
    sequence_checks();
    lifetime_checks();
    fault_checks();
    puts("PASS end-effector: dual SPI/pulse routing, relative rotation, pickup/place ordering, dwell, holds, halt and faults");
    return 0;
}
