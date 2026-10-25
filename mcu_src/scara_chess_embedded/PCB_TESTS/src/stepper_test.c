#include "stepper_test.h"
#include "TMC2240.h"
#include "tests.h"

#if PCB_TEST_MODE
extern TIM_HandleTypeDef htim1, htim3;
static StepperTestChannel channels[2] = {
    {.timer=&htim1, .channel=TIM_CHANNEL_1, .dir_port=DIR_J2_GPIO_Port,
     .dir_pin=DIR_J2_Pin, .enable_port=STEP_J2_EN_GPIO_Port,
     .enable_pin=STEP_J2_EN_Pin, .name="J2"},
    {.timer=&htim3, .channel=TIM_CHANNEL_2, .dir_port=STEP_EF_DIR_GPIO_Port,
     .dir_pin=STEP_EF_DIR_Pin, .enable_port=STEP_EF_EN_GPIO_Port,
     .enable_pin=STEP_EF_EN_Pin, .name="EF"}
};
static bool selected[2];
static unsigned active, direction;
static bool running;
static uint32_t changed_at, diagnostics_at;

static void stop(StepperTestChannel *motor)
{
    __HAL_TIM_DISABLE_IT(motor->timer, TIM_IT_UPDATE);
    motor->timer->Instance->CR1 &= ~TIM_CR1_CEN;
    HAL_GPIO_WritePin(motor->enable_port, motor->enable_pin, GPIO_PIN_SET);
    motor->remaining = 0;
}

static void fail(const char *reason)
{
    stop(&channels[0]);
    stop(&channels[1]);
    printf("Stepper %s FAIL: %s. Both disabled; reset to retry.\r\n",
           channels[active].name, reason);
    active = 2;
}

static bool input_matches(unsigned id, bool enabled, unsigned dir)
{
    uint32_t input = tmc2240_readRegister(id, TMC2240_IOIN);
    bool spi_ok = stepper_test_spi_ok(id);
    bool matches = spi_ok && (input >> 24) == 0x40 &&
        !!(input & TMC2240_DRV_ENN_MASK) == !enabled &&
        !!(input & TMC2240_DIR_MASK) == !!dir;
    if (!matches) {
        stop(&channels[0]);
        stop(&channels[1]);
        printf("Stepper %s IOIN=0x%08lX SPI_transfer=%s VERSION=0x%02lX EN=%u DIR=%u; expected VERSION=0x40 EN=%u DIR=%u\r\n",
               channels[id].name, (unsigned long)input, spi_ok ? "OK" : "FAIL",
               (unsigned long)(input >> 24), !!(input & TMC2240_DRV_ENN_MASK),
               !!(input & TMC2240_DIR_MASK), !enabled, !!dir);
    }
    return matches;
}

static bool configure(unsigned id)
{
    StepperTestChannel *motor = &channels[id];
    HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin, GPIO_PIN_RESET);
    if (!input_matches(id, false, 0)) return false;
    tmc2240_fieldWrite(id, TMC2240_CURRENT_RANGE_FIELD, 0);
    tmc2240_fieldWrite(id, TMC2240_GLOBALSCALER_FIELD, STEPPER_TEST_GLOBALSCALER);
    tmc2240_fieldWrite(id, TMC2240_IRUN_FIELD, STEPPER_TEST_RUN_CURRENT);
    tmc2240_fieldWrite(id, TMC2240_IHOLD_FIELD, 16);
    tmc2240_fieldWrite(id, TMC2240_EN_PWM_MODE_FIELD, 0); /* SpreadCycle. */
    tmc2240_fieldWrite(id, TMC2240_MRES_FIELD, 4);        /* 16 microsteps. */
    tmc2240_fieldWrite(id, TMC2240_TOFF_FIELD, 5);
    /* Read real readable registers, not the cache of write-only registers. */
    uint32_t scaler = tmc2240_fieldRead(id, TMC2240_GLOBALSCALER_FIELD);
    uint32_t microsteps = tmc2240_fieldRead(id, TMC2240_MRES_FIELD);
    if (scaler != STEPPER_TEST_GLOBALSCALER || microsteps != 4 || !stepper_test_spi_ok(id)) {
        printf("Stepper %s configuration: GLOBALSCALER=%lu (expected %u), MRES=%lu (expected 4), SPI_transfer=%s\r\n",
               motor->name, (unsigned long)scaler, STEPPER_TEST_GLOBALSCALER,
               (unsigned long)microsteps, stepper_test_spi_ok(id) ? "OK" : "FAIL");
        return false;
    }
    /* Reset, register-reset and undervoltage flags are set at normal power-up.
     * Clear once after setup; later assertions are treated as real failures. */
    tmc2240_writeRegister(id, TMC2240_GSTAT, 0x1f);
    if (!stepper_test_spi_ok(id)) {
        printf("Stepper %s: SPI transfer failed while clearing GSTAT.\r\n", motor->name);
        return false;
    }
    TIM_OC_InitTypeDef pwm = {0};
    pwm.OCMode = TIM_OCMODE_PWM2;
    pwm.Pulse = 1000;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    /* 170 MHz / 170 / 2000 = 500 Hz; each level lasts 1 ms. */
    motor->timer->Instance->PSC = 169;
    motor->timer->Instance->ARR = 1999;
    motor->timer->Instance->CR1 &= ~TIM_CR1_OPM;
    if (id == 0) motor->timer->Instance->RCR = 0;
    if (HAL_TIM_PWM_ConfigChannel(motor->timer, &pwm, motor->channel) != HAL_OK) {
        printf("Stepper %s: PWM channel configuration failed.\r\n", motor->name);
        return false;
    }
    IRQn_Type irq = id == 0 ? TIM1_UP_TIM16_IRQn : TIM3_IRQn;
    HAL_NVIC_SetPriority(irq, 2, 0);
    HAL_NVIC_EnableIRQ(irq);
    printf("Stepper %s SPI PASS: version 0x40, disabled EN, DIR and configuration readback.\r\n",
           motor->name);
    return true;
}

void stepper_test_init(bool j2, bool ef)
{
    selected[0] = j2;
    selected[1] = ef;
    active = direction = 0;
    running = false;
    stop(&channels[0]);
    stop(&channels[1]);
    tmc2240_initCache();
    for (unsigned id = 0; id < 2; ++id) {
        if (selected[id] && !configure(id)) {
            active = id;
            fail("SPI/configuration or EN/DIR wiring");
            return;
        }
    }
    changed_at = HAL_GetTick();
}

void stepper_test_run(void)
{
    if (active >= 2) return;
    if (!selected[active]) { ++active; return; }
    StepperTestChannel *motor = &channels[active];
    uint32_t now = HAL_GetTick();
    if (running) {
        if (now - diagnostics_at >= 100) {
            diagnostics_at = now;
            uint32_t status = tmc2240_readRegister(active, TMC2240_GSTAT);
            if (!stepper_test_spi_ok(active)) {
                fail("SPI transfer while reading GSTAT");
                return;
            }
            if (status & 0x1f) {
                /* Capture driver detail before disabling, then stop before printing. */
                uint32_t driver = tmc2240_readRegister(active, TMC2240_DRVSTATUS);
                bool detail_ok = stepper_test_spi_ok(active);
                fail("GSTAT fault");
                printf("GSTAT=0x%08lX reset=%u drv_err=%u uv_cp=%u register_reset=%u vm_uvlo=%u\r\n",
                       (unsigned long)status,
                       !!(status & TMC2240_RESET_MASK), !!(status & TMC2240_DRV_ERR_MASK),
                       !!(status & TMC2240_UV_CP_MASK), !!(status & TMC2240_REGISTER_RESET_MASK),
                       !!(status & TMC2240_VM_UVLO_MASK));
                if (detail_ok) {
                    printf("DRV_STATUS=0x%08lX ot=%u otpw=%u s2ga=%u s2gb=%u s2vsa=%u s2vsb=%u\r\n",
                           (unsigned long)driver,
                           !!(driver & TMC2240_OT_MASK), !!(driver & TMC2240_OTPW_MASK),
                           !!(driver & TMC2240_S2GA_MASK), !!(driver & TMC2240_S2GB_MASK),
                           !!(driver & TMC2240_S2VSA_MASK), !!(driver & TMC2240_S2VSB_MASK));
                } else {
                    printf("DRV_STATUS unavailable: SPI transfer failed.\r\n");
                }
                return;
            }
        }
        if (motor->remaining != 0) {
            if (now - changed_at > 2000) fail("pulse timer timeout");
            return;
        }
        running = false;
        if (!input_matches(active, false, direction)) {
            fail("disabled EN/DIR readback");
            return;
        }
        printf("Stepper %s: %u pulses completed, DIR=%u. Driver disabled.\r\n",
               motor->name, STEPPER_TEST_PULSES, direction);
        if (++direction == 2) {
            printf("Stepper %s sequence complete; confirm forward/reverse shaft movement.\r\n", motor->name);
            ++active;
            direction = 0;
        }
        changed_at = now;
    } else if (now - changed_at >= 500) {
        HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin,
                          direction ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(motor->enable_port, motor->enable_pin, GPIO_PIN_RESET);
        if (!input_matches(active, true, direction)) {
            fail("enabled EN/DIR readback");
            return;
        }
        (void)HAL_TIM_PWM_Stop(motor->timer, motor->channel);
        motor->timer->Instance->EGR = TIM_EGR_UG;
        __HAL_TIM_SET_COUNTER(motor->timer, 0);
        __HAL_TIM_CLEAR_FLAG(motor->timer, TIM_FLAG_UPDATE);
        motor->remaining = STEPPER_TEST_PULSES;
        __HAL_TIM_ENABLE_IT(motor->timer, TIM_IT_UPDATE);
        if (HAL_TIM_PWM_Start(motor->timer, motor->channel) != HAL_OK) {
            fail("PWM start");
            return;
        }
        running = true;
        changed_at = diagnostics_at = now;
        printf("Stepper %s: 500 Hz, %u pulses, DIR=%u\r\n",
               motor->name, STEPPER_TEST_PULSES, direction);
    }
}

static void pulse_finished(StepperTestChannel *motor)
{
    if (__HAL_TIM_GET_FLAG(motor->timer, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(motor->timer, TIM_FLAG_UPDATE);
        if (motor->remaining && --motor->remaining == 0) stop(motor);
    }
}

/* PWM2 falls at the update event. Stop before the next rising edge, 1 ms later. */
void TIM1_UP_TIM16_IRQHandler(void) { pulse_finished(&channels[0]); }
void TIM3_IRQHandler(void) { pulse_finished(&channels[1]); }
#endif

