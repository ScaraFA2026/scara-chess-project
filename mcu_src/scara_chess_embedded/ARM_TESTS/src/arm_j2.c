#include "arm_tests.h"

#if ARM_TEST_MODE
#include "arm_j2.h"
#include "main.h"
#include "TMC2240.h"
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

extern TIM_HandleTypeDef htim1;
extern SPI_HandleTypeDef hspi3;

typedef enum {
    J2_OK, J2_CONFIG_ERROR, J2_SPI_ERROR, J2_INPUT_ERROR,
    J2_DRIVER_ERROR, J2_TIMER_ERROR, J2_DEADLINE_ERROR
} J2Error;

static volatile bool initialized, moving;
static volatile uint32_t remaining;
static volatile int32_t position_steps;
static volatile int32_t pulse_direction;
static volatile J2Error error;
static bool spi_ok, enabled, error_reported;
static unsigned dir_level;
static uint32_t started_at, duration_limit_ms, diagnostics_at;
static float steps_per_mm;

/* SPI3 transactions stay in foreground context and always release CS. This is
 * the bounded PCB transport, scoped to the J2 driver (instance zero). */
TMC2240BusType tmc2240_getBusType(uint16_t id)
{
    (void)id;
    return IC_BUS_SPI;
}

void tmc2240_readWriteSPI(uint16_t id, uint8_t *data, size_t length)
{
    if (id != 0 || length != 5 || data == NULL || !spi_ok) {
        spi_ok = false;
        if (data != NULL) memset(data, 0, length);
        HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_SET);
        return;
    }
    uint8_t received[5];
    HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi3, data, received, 5, 2);
    HAL_GPIO_WritePin(CS_J2_SETUP_GPIO_Port, CS_J2_SETUP_Pin, GPIO_PIN_SET);
    spi_ok = status == HAL_OK;
    if (spi_ok) memcpy(data, received, 5);
    else memset(data, 0, 5);
}

bool tmc2240_readWriteUART(uint16_t id, uint8_t *data, size_t write_size, size_t read_size)
{
    (void)id; (void)data; (void)write_size; (void)read_size;
    return false;
}

uint8_t tmc2240_getNodeAddress(uint16_t id)
{
    (void)id;
    return 0;
}

static void stop_pulses(void)
{
    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);
    htim1.Instance->CR1 &= ~TIM_CR1_CEN;
    /* PWM2 is LOW at CNT=0. Keep the channel enabled and driver energized. */
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    remaining = 0;
}

static void fail(J2Error reason, bool disable_driver)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    stop_pulses();
    moving = false;
    if (error == J2_OK) error = reason;
    if (disable_driver) {
        HAL_GPIO_WritePin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, GPIO_PIN_SET);
        enabled = false;
    }
    __set_PRIMASK(mask);
}

static bool input_matches(void)
{
    uint32_t input = tmc2240_readRegister(0, TMC2240_IOIN);
    if (!spi_ok) {
        fail(J2_SPI_ERROR, true);
        return false;
    }
    if ((input >> 24) != 0x40 ||
        !!(input & TMC2240_DRV_ENN_MASK) != !enabled ||
        !!(input & TMC2240_DIR_MASK) != dir_level) {
        fail(J2_INPUT_ERROR, true);
        printf("ARM J2 IOIN=0x%08lX; expected version 0x40, EN=%u, DIR=%u\r\n",
               (unsigned long)input, !enabled, dir_level);
        return false;
    }
    return true;
}

static bool check_driver(void)
{
    uint32_t status = tmc2240_readRegister(0, TMC2240_GSTAT);
    if (!spi_ok) {
        fail(J2_SPI_ERROR, true);
        return false;
    }
    if (status & 0x1fU) {
        uint32_t detail = tmc2240_readRegister(0, TMC2240_DRVSTATUS);
        bool detail_ok = spi_ok;
        fail(J2_DRIVER_ERROR, true);
        printf("ARM J2 GSTAT=0x%08lX DRV_STATUS=0x%08lX detail_SPI=%s\r\n",
               (unsigned long)status, (unsigned long)detail, detail_ok ? "OK" : "FAIL");
        return false;
    }
    return true;
}

bool arm_j2_init(void)
{
    initialized = false;
    moving = false;
    error = J2_OK;
    error_reported = false;
    spi_ok = true;
    enabled = false;
    position_steps = 0;
    pulse_direction = 1;
    dir_level = 0;
    stop_pulses();
    HAL_GPIO_WritePin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEP_EF_EN_GPIO_Port, STEP_EF_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DIR_J2_GPIO_Port, DIR_J2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CS_J2_SETUP_Pin | CS_SCREEN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, STEP_EF_CS_Pin | CS_SCREEN2_Pin | CS_SCREEN3_Pin, GPIO_PIN_SET);

    /* The checked TMC configuration below is fixed at 16 microsteps. */
    if (ARM_J2_STEPS_PER_REV == 0 || ARM_J2_MICROSTEPS != 16 ||
        !isfinite(ARM_J2_LEAD_MM) || ARM_J2_LEAD_MM <= 0 ||
        !isfinite(ARM_J2_MAX_DEPTH_MM) || ARM_J2_MAX_DEPTH_MM <= 0 ||
        ARM_J2_STEP_HZ == 0 || ARM_J2_STEP_HZ > 10000 ||
        (ARM_J2_DOWN_DIR_HIGH != 0 && ARM_J2_DOWN_DIR_HIGH != 1)) {
        fail(J2_CONFIG_ERROR, true);
        return false;
    }
    steps_per_mm = ((float)ARM_J2_STEPS_PER_REV * ARM_J2_MICROSTEPS) / ARM_J2_LEAD_MM;
    double maximum_steps = (double)steps_per_mm * ARM_J2_MAX_DEPTH_MM;
    if (!isfinite(steps_per_mm) || steps_per_mm <= 0 ||
        maximum_steps > INT32_MAX - 1.0 || maximum_steps < 1) {
        fail(J2_CONFIG_ERROR, true);
        return false;
    }

    tmc2240_initCache();
    if (!input_matches()) return false;
    tmc2240_fieldWrite(0, TMC2240_CURRENT_RANGE_FIELD, 0);
    tmc2240_fieldWrite(0, TMC2240_GLOBALSCALER_FIELD, 148);
    tmc2240_fieldWrite(0, TMC2240_IRUN_FIELD, 31);
    tmc2240_fieldWrite(0, TMC2240_IHOLD_FIELD, 16);
    tmc2240_fieldWrite(0, TMC2240_EN_PWM_MODE_FIELD, 0);
    tmc2240_fieldWrite(0, TMC2240_MRES_FIELD, 4);
    tmc2240_fieldWrite(0, TMC2240_TOFF_FIELD, 5);
    uint32_t scaler = tmc2240_fieldRead(0, TMC2240_GLOBALSCALER_FIELD);
    uint32_t microsteps = tmc2240_fieldRead(0, TMC2240_MRES_FIELD);
    if (!spi_ok || scaler != 148 || microsteps != 4) {
        fail(spi_ok ? J2_CONFIG_ERROR : J2_SPI_ERROR, true);
        printf("ARM J2 configuration: GLOBALSCALER=%lu MRES=%lu SPI=%s\r\n",
               (unsigned long)scaler, (unsigned long)microsteps, spi_ok ? "OK" : "FAIL");
        return false;
    }
    tmc2240_writeRegister(0, TMC2240_GSTAT, 0x1f);
    if (!check_driver()) return false;

    uint32_t timer_clock = HAL_RCC_GetPCLK2Freq();
    if (RCC->CFGR & RCC_CFGR_PPRE2) timer_clock *= 2;
    uint32_t period = 1000000U / ARM_J2_STEP_HZ;
    if (timer_clock < 1000000U || timer_clock % 1000000U ||
        timer_clock / 1000000U > 65536U || period < 2 || period > 65536U ||
        1000000U % ARM_J2_STEP_HZ) {
        fail(J2_CONFIG_ERROR, true);
        return false;
    }
    htim1.Instance->PSC = timer_clock / 1000000U - 1;
    htim1.Instance->ARR = period - 1;
    htim1.Instance->RCR = 0;
    htim1.Instance->CR1 &= ~TIM_CR1_OPM;
    TIM_OC_InitTypeDef pwm = {0};
    pwm.OCMode = TIM_OCMODE_PWM2;
    pwm.Pulse = period / 2;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK) {
        fail(J2_TIMER_ERROR, true);
        return false;
    }
    HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    diagnostics_at = HAL_GetTick();
    initialized = true;
    printf("ARM J2 ready: manual startup zero, %lu pulses/mm, down DIR=%u; driver disabled.\r\n",
           (unsigned long)steps_per_mm, ARM_J2_DOWN_DIR_HIGH);
    return true;
}

bool arm_j2_move_to(float height_mm)
{
    if (!initialized || moving || error != J2_OK || !isfinite(height_mm) ||
        height_mm < 0 || height_mm > ARM_J2_MAX_DEPTH_MM) return false;
    /* Round the absolute coordinate, not each requested displacement. */
    int32_t target_steps = (int32_t)llround((double)height_mm * steps_per_mm);
    int32_t delta = target_steps - position_steps;
    uint32_t pulses = delta < 0 ? (uint32_t)(-delta) : (uint32_t)delta;
    uint64_t deadline = ((uint64_t)pulses * 1000U + ARM_J2_STEP_HZ - 1U) /
                        ARM_J2_STEP_HZ + 1000U;
    if (deadline > INT32_MAX) return false;
    if (!check_driver()) return false;
    dir_level = delta >= 0 ? ARM_J2_DOWN_DIR_HIGH : !ARM_J2_DOWN_DIR_HIGH;
    HAL_GPIO_WritePin(DIR_J2_GPIO_Port, DIR_J2_Pin,
                      dir_level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_J2_EN_GPIO_Port, STEP_J2_EN_Pin, GPIO_PIN_RESET);
    enabled = true;
    if (!input_matches()) return false;
    if (pulses == 0) return true;

    if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        fail(J2_TIMER_ERROR, false);
        return false;
    }
    /* The SPI readback above provides DIR/EN setup time. PWM2 starts LOW. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    htim1.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    pulse_direction = delta > 0 ? 1 : -1;
    remaining = pulses;
    started_at = HAL_GetTick();
    duration_limit_ms = (uint32_t)deadline;
    moving = true;
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
    HAL_StatusTypeDef status = HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    __set_PRIMASK(mask);
    if (status != HAL_OK) {
        fail(J2_TIMER_ERROR, false);
        return false;
    }
    printf("ARM J2: target=%ld um, %lu pulses, DIR=%u\r\n",
           (long)(height_mm * 1000), (unsigned long)pulses, dir_level);
    return true;
}

void arm_j2_tick(void)
{
    if (initialized && moving && remaining != 0 &&
        (uint32_t)(HAL_GetTick() - started_at) >= duration_limit_ms) {
        fail(J2_DEADLINE_ERROR, false);
    }
}

void arm_j2_run(void)
{
    if (error != J2_OK) {
        if (!error_reported) {
            error_reported = true;
            printf("ARM J2 FAIL %u: %s. Reset and manually establish zero before retry.\r\n",
                   (unsigned)error, enabled ? "STEP stopped; holding enabled" : "driver disabled");
        }
        return;
    }
    if (!initialized) return;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - diagnostics_at) >= 100U || (moving && remaining == 0)) {
        diagnostics_at = now;
        if (!check_driver()) return;
    }
    if (moving && remaining == 0) {
        if (!input_matches()) return;
        moving = false;
        printf("ARM J2 reached %ld um (counted steps); holding enabled.\r\n",
               (long)(arm_j2_height() * 1000));
    }
}

bool arm_j2_busy(void) { return moving; }
bool arm_j2_failed(void) { return error != J2_OK; }
float arm_j2_height(void) { return initialized ? position_steps / steps_per_mm : 0; }

void arm_j2_halt(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    stop_pulses();
    moving = false;
    __set_PRIMASK(mask);
}

void TIM1_UP_TIM16_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
        if (moving && remaining != 0) {
            position_steps += pulse_direction;
            if (--remaining == 0) stop_pulses();
        }
    }
}
#endif
