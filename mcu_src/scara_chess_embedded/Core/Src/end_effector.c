#include "tests.h"
#if !PCB_TEST_MODE && !ARM_TEST_MODE
#include "end_effector.h"
#include "end_effector_port.h"
#include "TMC2240.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

extern TIM_HandleTypeDef htim1, htim3;
extern SPI_HandleTypeDef hspi3;

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel, hz, started_at, deadline_ms;
    GPIO_TypeDef *dir_port, *en_port;
    uint16_t dir_pin, en_pin;
    unsigned id, positive_dir_high, dir_level, scaler;
    float pulses_per_unit;
    volatile int32_t position, direction;
    volatile uint32_t remaining;
    volatile bool moving, enabled;
} Axis;

typedef enum {
    IDLE, PICK_LOWER, PICK_DWELL, PICK_RAISE, PICK_ROTATE,
    PLACE_LOWER, PLACE_DWELL, PLACE_RAISE
} Sequence;

struct EndEffector {
    Axis lift, rotation;
    bool owned;
    volatile bool initialized, magnet_on;
    volatile EndEffectorError_t error;
    volatile Sequence sequence;
    uint32_t dwell_started, diagnostics_at;
    int32_t rise_target, rotation_target;
};

static EndEffector_t assembly;

<<<<<<< HEAD
static bool valid(const EndEffector_t *ef)
=======

bool check_spin_err(EndEffector_t *ef, uint32_t num_steps){
	if (ef == NULL){
		printf("Invalid end-effector type\r\n");
		return false;
	}
	else if(ef->htim == NULL){
		printf("Invalid Timer Handler\r\n");
		return false;
	}
	else if(num_steps == 0){
		printf("Sent 0 steps\r\n");
		return false;
	}
	else if(num_steps > 65536U){
		printf("Steps are out of bounds\r\n");
		return false;
	}

	return true;
}

static enum Res_t spin_motor(EndEffector_t *ef,uint32_t num_steps, GPIO_PinState dir){

	check_spin_err(ef,num_steps);

    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

    if ((tim->CR1 & TIM_CR1_CEN) != 0U)
    {
    	printf("Stepper Motor is Busy\n");
        return BUSY;
    }

    if (HAL_TIM_PWM_Stop(htim, ef->step_ch) != HAL_OK)
    {
    	printf("Failed to stop stepper motor \n");
        return ERR;
    }

    // Enable hardware one-pulse mode
    tim->CR1 |= TIM_CR1_OPM;

    // Set the number of PWM periods (Goes from 0 to num_steps -1)
    tim->RCR = num_steps - 1;
    htim->Init.RepetitionCounter = num_steps - 1;

    // Reload the timer's internal repetition counter
    if (HAL_TIM_GenerateEvent(htim, TIM_EVENTSOURCE_UPDATE) != HAL_OK)
    {
    	printf("Failed to generate timer handler information update \n");
        return ERR;
    }


    __HAL_TIM_SET_COUNTER(htim, 0);


    __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);

    HAL_Delay(1); //setup delay

    // Start hardware STEP generation
    if (HAL_TIM_PWM_Start(htim, ef->step_ch) != HAL_OK)
    {
    	printf("Failed to run stepper motor \n");
        return ERR;
    }

    printf("Running stepper motor \n");
    return DONE;
}

bool distance_to_steps(float distance_mm,uint32_t *steps)
>>>>>>> 7cfe042 (fixed build errors on main branch)
{
    return ef == &assembly && ef->owned && ef->initialized;
}

/* PWM2 falls at each update. Stopping the counter at zero keeps STEP LOW and
 * leaves the driver's holding current enabled. TIM3 does not have an RCR. */
static void stop_pulses(Axis *axis)
{
    __HAL_TIM_DISABLE_IT(axis->timer, TIM_IT_UPDATE);
    axis->timer->Instance->CR1 &= ~TIM_CR1_CEN;
    __HAL_TIM_SET_COUNTER(axis->timer, 0);
    __HAL_TIM_CLEAR_FLAG(axis->timer, TIM_FLAG_UPDATE);
    axis->remaining = 0;
}

static void disable_axis(Axis *axis)
{
    HAL_GPIO_WritePin(axis->en_port, axis->en_pin, GPIO_PIN_SET);
    axis->enabled = false;
}

/* Stop the entire sequence, but disable only an electrically faulted axis.
 * Keep the magnet state and a healthy lift's holding torque on all faults. */
static void fail(EndEffectorError_t reason, Axis *faulted_axis)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    stop_pulses(&assembly.lift);
    stop_pulses(&assembly.rotation);
    assembly.lift.moving = assembly.rotation.moving = false;
    assembly.sequence = IDLE;
    if (assembly.error == EF_OK) assembly.error = reason;
    if (faulted_axis != NULL) disable_axis(faulted_axis);
    __set_PRIMASK(mask);
}

static bool input_matches(Axis *axis)
{
    uint32_t input = (uint32_t)tmc2240_readRegister(axis->id, TMC2240_IOIN);
    if (!end_effector_port_ok(axis->id)) {
        fail(EF_SPI_ERROR, axis);
        return false;
    }
    if ((input >> 24) != 0x40 ||
        !!(input & TMC2240_DRV_ENN_MASK) != !axis->enabled ||
        !!(input & TMC2240_DIR_MASK) != axis->dir_level) {
        fail(EF_INPUT_ERROR, axis);
        return false;
    }
    return assembly.error == EF_OK;
}

static bool check_driver(Axis *axis)
{
    uint32_t status = (uint32_t)tmc2240_readRegister(axis->id, TMC2240_GSTAT);
    if (!end_effector_port_ok(axis->id)) {
        fail(EF_SPI_ERROR, axis);
        return false;
    }
    if (status & 0x1fU) {
        fail(EF_DRIVER_ERROR, axis);
        return false;
    }
    return assembly.error == EF_OK;
}

static bool configure_axis(Axis *axis)
{
    unsigned microstep_code = 0;
    for (unsigned microsteps = EF_MICROSTEPS; microsteps < 256U; microsteps *= 2U)
        ++microstep_code;
    if (!input_matches(axis)) return false;
    tmc2240_fieldWrite(axis->id, TMC2240_CURRENT_RANGE_FIELD, 0);
    tmc2240_fieldWrite(axis->id, TMC2240_GLOBALSCALER_FIELD, axis->scaler);
    tmc2240_fieldWrite(axis->id, TMC2240_IRUN_FIELD, 31);
    tmc2240_fieldWrite(axis->id, TMC2240_IHOLD_FIELD, 16);
    tmc2240_fieldWrite(axis->id, TMC2240_EN_PWM_MODE_FIELD, 0);
    tmc2240_fieldWrite(axis->id, TMC2240_MRES_FIELD, microstep_code);
    tmc2240_fieldWrite(axis->id, TMC2240_TOFF_FIELD, 5);
    uint32_t scaler = tmc2240_fieldRead(axis->id, TMC2240_GLOBALSCALER_FIELD);
    uint32_t mres = tmc2240_fieldRead(axis->id, TMC2240_MRES_FIELD);
    if (!end_effector_port_ok(axis->id) || scaler != axis->scaler || mres != microstep_code) {
        fail(end_effector_port_ok(axis->id) ? EF_CONFIG_ERROR : EF_SPI_ERROR, axis);
        return false;
    }
    tmc2240_writeRegister(axis->id, TMC2240_GSTAT, 0x1f);
    if (!check_driver(axis)) return false;

    uint32_t clock = axis->id == 0 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    uint32_t divider = axis->id == 0 ? RCC_CFGR_PPRE2 : RCC_CFGR_PPRE1;
    if (RCC->CFGR & divider) clock *= 2;
    if (axis->hz == 0 || axis->hz > 10000 || 1000000U % axis->hz ||
        clock < 1000000U || clock % 1000000U || clock / 1000000U > 65536U) {
        fail(EF_CONFIG_ERROR, axis);
        return false;
    }
    uint32_t period = 1000000U / axis->hz;
    if (period < 2 || period > 65536U) {
        fail(EF_CONFIG_ERROR, axis);
        return false;
    }
    axis->timer->Instance->PSC = clock / 1000000U - 1;
    axis->timer->Instance->ARR = period - 1;
    if (axis->id == 0) axis->timer->Instance->RCR = 0;
    axis->timer->Instance->CR1 &= ~TIM_CR1_OPM;
    TIM_OC_InitTypeDef pwm = {0};
    pwm.OCMode = TIM_OCMODE_PWM2;
    pwm.Pulse = period / 2;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    if (HAL_TIM_PWM_ConfigChannel(axis->timer, &pwm, axis->channel) != HAL_OK) {
        fail(EF_TIMER_ERROR, axis);
        return false;
    }
    IRQn_Type irq = axis->id == 0 ? TIM1_UP_TIM16_IRQn : TIM3_IRQn;
    HAL_NVIC_SetPriority(irq, 2, 0);
    HAL_NVIC_EnableIRQ(irq);
    return true;
}

EndEffector_t *end_effector_init(SPI_HandleTypeDef *spi_bus,
                               TIM_HandleTypeDef *lift_timer, uint32_t step_ch)
{
    if (assembly.owned || spi_bus != &hspi3 || lift_timer != &htim1 ||
        step_ch != TIM_CHANNEL_1 || htim1.Instance != TIM1 || htim3.Instance != TIM3)
        return NULL;
    memset(&assembly, 0, sizeof assembly);
    assembly.lift = (Axis){
        .timer = lift_timer, .channel = TIM_CHANNEL_1, .hz = EF_LIFT_STEP_HZ,
        .dir_port = DIR_J2_GPIO_Port, .dir_pin = DIR_J2_Pin,
        .en_port = STEP_J2_EN_GPIO_Port, .en_pin = STEP_J2_EN_Pin,
        .id = 0, .positive_dir_high = EF_LIFT_DOWN_DIR_HIGH,
        .scaler = EF_LIFT_GLOBAL_SCALER,
        .pulses_per_unit = (float)EF_LIFT_STEPS_PER_REV * EF_MICROSTEPS / EF_LIFT_LEAD_MM
    };
    assembly.rotation = (Axis){
        .timer = &htim3, .channel = TIM_CHANNEL_2, .hz = EF_ROTATION_STEP_HZ,
        .dir_port = STEP_EF_DIR_GPIO_Port, .dir_pin = STEP_EF_DIR_Pin,
        .en_port = STEP_EF_EN_GPIO_Port, .en_pin = STEP_EF_EN_Pin,
        .id = 1, .positive_dir_high = EF_ROTATION_POSITIVE_DIR_HIGH,
        .scaler = EF_ROTATION_GLOBAL_SCALER,
        .pulses_per_unit = (float)EF_ROTATION_STEPS_PER_REV * EF_MICROSTEPS *
                           EF_ROTATION_GEAR_RATIO / 360.0f
    };
    stop_pulses(&assembly.lift);
    stop_pulses(&assembly.rotation);
    disable_axis(&assembly.lift);
    disable_axis(&assembly.rotation);
    HAL_GPIO_WritePin(DIR_J2_GPIO_Port, DIR_J2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(STEP_EF_DIR_GPIO_Port, STEP_EF_DIR_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, CS_SCREEN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, CS_SCREEN2_Pin | CS_SCREEN3_Pin, GPIO_PIN_SET);
    end_effector_port_init(spi_bus);
    if (!isfinite(assembly.lift.pulses_per_unit) || assembly.lift.pulses_per_unit <= 0 ||
        !isfinite(assembly.rotation.pulses_per_unit) || assembly.rotation.pulses_per_unit <= 0 ||
        (double)assembly.lift.pulses_per_unit * EF_LIFT_MAX_DEPTH_MM > INT32_MAX - 1.0 ||
        (double)assembly.rotation.pulses_per_unit * EF_ROTATION_MAX_MOVE_DEG > INT32_MAX - 1.0 ||
        EF_LIFT_DOWN_DIR_HIGH > 1 || EF_ROTATION_POSITIVE_DIR_HIGH > 1 ||
        EF_LIFT_DOWN_DIR_HIGH < 0 || EF_ROTATION_POSITIVE_DIR_HIGH < 0 ||
        EF_LIFT_GLOBAL_SCALER < 32 || EF_LIFT_GLOBAL_SCALER > 255 ||
        EF_ROTATION_GLOBAL_SCALER < 32 || EF_ROTATION_GLOBAL_SCALER > 255) {
        assembly.error = EF_CONFIG_ERROR;
        return NULL;
    }
    tmc2240_initCache();
    if (!configure_axis(&assembly.lift) || !configure_axis(&assembly.rotation)) {
        disable_axis(&assembly.lift);
        disable_axis(&assembly.rotation);
        return NULL;
    }
    assembly.diagnostics_at = HAL_GetTick();
    assembly.owned = assembly.initialized = true;
    return &assembly;
}

static bool busy(const EndEffector_t *ef)
{
    return ef->lift.moving || ef->rotation.moving || ef->sequence != IDLE;
}

static bool ready(const EndEffector_t *ef)
{
    return valid(ef) && ef->error == EF_OK && !busy(ef);
}

<<<<<<< HEAD
static bool height_target(float depth_mm, int32_t *target)
{
    if (!isfinite(depth_mm) || depth_mm < 0 || depth_mm > EF_LIFT_MAX_DEPTH_MM)
        return false;
    *target = (int32_t)llround((double)depth_mm * assembly.lift.pulses_per_unit);
    return true;
=======
EndEffector_t* end_effector_init(SPI_HandleTypeDef* spi_bus,TIM_HandleTypeDef* tim_ch,uint32_t step_ch){


	bool tmc_spi_test_pass = false;
	EndEffector_t* ef = malloc(sizeof(EndEffector_t));


	ef->spi_bus = spi_bus;

	ef->dir_gpio_x = DIR_J2_GPIO_Port;
	ef->dir_pin = DIR_J2_Pin;

	ef->step_en_gpio_x = STEP_J2_EN_GPIO_Port;
	ef->step_en_pin = STEP_J2_EN_Pin;

	ef->electromagnet_gpio_x = ELECTRO_MAGNET_TOGGLE_GPIO_Port;
	ef->electromagnet_pin = ELECTRO_MAGNET_TOGGLE_Pin;

	ef->hall_gpio_x = J2_HALL_GPIO_Port;
	ef->hall_pin = J2_HALL_Pin;

	ef->htim = tim_ch;
	ef->step_ch = step_ch;


	//Disable TMC Driver starting configs
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);



	tmc2240_initCache();

	tmc_spi_test_pass = tmc2240_test_spi(*spi_bus);

	if(!tmc_spi_test_pass){
		printf("Failed to init end-effector, Failed To Communicate with TMC2240 SPI Periph\n");
		free(ef);
		return NULL;
	}

	end_effector_configure_tmc_regs(ef);

	//Enable TMC Driver, Configs are done
	HAL_GPIO_WritePin(ef->step_en_gpio_x, ef->step_en_pin,GPIO_PIN_RESET);

	return ef;
}
bool end_effector_check_busy(EndEffector_t* ef){
    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

	if((tim->CR1 & TIM_CR1_CEN) != 0U){
		return true;
	}

	return false;
}
void end_effector_configure_tmc_regs(EndEffector_t* ef){

	//Turn Off Driver (Note Driver needs to be turned on explicitly after this function call)s
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);

	//Set motor current (~400mA RMS, 12k RREF)
    tmc2240_fieldWrite(TMC_ID, TMC2240_GLOBALSCALER_FIELD, 148);

    //Set holding current equal to running current
    tmc2240_fieldWrite(
        TMC_ID, TMC2240_IHOLD_FIELD, 31
    );

    //Configure 16 microsteps
    tmc2240_fieldWrite(TMC_ID, TMC2240_MRES_FIELD, 4);

    // Enable chopper (SpreadCycle)
    tmc2240_fieldWrite(TMC_ID, TMC2240_TOFF_FIELD, 5);

    printf("TMC2240 configured\r\n");

}
bool end_effector_destroy(EndEffector_t* ef,bool block){
    TIM_HandleTypeDef *htim = ef->htim;
    TIM_TypeDef *tim = htim->Instance;

	if(!block && (tim->CR1 & TIM_CR1_CEN) != 0U){
		printf("end-effector motor busy \r\n");
		return false;
	}

	while((tim->CR1 & TIM_CR1_CEN) != 0U){
		continue;
	}

	//Disable driver
	HAL_GPIO_WritePin(ef->step_en_gpio_x,ef->step_en_pin,GPIO_PIN_SET);

	free(ef);
	return true;
}
void ef_pwm_waveform_test(EndEffector_t* ef){
	if(HAL_TIM_PWM_Start(ef->htim,ef->step_ch) != HAL_OK){
		printf("Failed to start end-effector pwm for nema14\n");
	}
>>>>>>> 7cfe042 (fixed build errors on main branch)
}

static bool rotation_target(float delta_deg, int32_t *target)
{
    if (!isfinite(delta_deg) || fabsf(delta_deg) > EF_ROTATION_MAX_MOVE_DEG) return false;
    int64_t pulses = llround((double)delta_deg * assembly.rotation.pulses_per_unit);
    int64_t final = (int64_t)assembly.rotation.position + pulses;
    if (final < INT32_MIN || final > INT32_MAX) return false;
    uint64_t count = (uint64_t)(pulses < 0 ? -pulses : pulses);
    if ((count * 1000U + assembly.rotation.hz - 1U) / assembly.rotation.hz +
        1000U > INT32_MAX) return false;
    *target = (int32_t)final;
    return true;
}

static bool move_axis(Axis *axis, int32_t target)
{
    int64_t delta = (int64_t)target - axis->position;
    uint32_t pulses = (uint32_t)(delta < 0 ? -delta : delta);
    uint64_t deadline = ((uint64_t)pulses * 1000U + axis->hz - 1U) / axis->hz + 1000U;
    if (assembly.error != EF_OK) return false;
    if (deadline > INT32_MAX || axis->moving) {
        fail(EF_CONFIG_ERROR, NULL);
        return false;
    }
    if (!check_driver(axis)) return false;
    axis->dir_level = delta >= 0 ? axis->positive_dir_high : !axis->positive_dir_high;
    HAL_GPIO_WritePin(axis->dir_port, axis->dir_pin,
                     axis->dir_level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(axis->en_port, axis->en_pin, GPIO_PIN_RESET);
    axis->enabled = true;
    if (!input_matches(axis)) return false;
    if (pulses == 0) return true;
    if (HAL_TIM_PWM_Stop(axis->timer, axis->channel) != HAL_OK) {
        fail(EF_TIMER_ERROR, NULL);
        return false;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    /* A deadline/halt may have fired while foreground SPI was in progress. */
    if (assembly.error != EF_OK) {
        __set_PRIMASK(mask);
        return false;
    }
    axis->timer->Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(axis->timer, 0);
    __HAL_TIM_CLEAR_FLAG(axis->timer, TIM_FLAG_UPDATE);
    axis->direction = delta > 0 ? 1 : -1;
    axis->remaining = pulses;
    axis->started_at = HAL_GetTick();
    axis->deadline_ms = (uint32_t)deadline;
    axis->moving = true;
    __HAL_TIM_ENABLE_IT(axis->timer, TIM_IT_UPDATE);
    HAL_StatusTypeDef status = HAL_TIM_PWM_Start(axis->timer, axis->channel);
    __set_PRIMASK(mask);
    if (status != HAL_OK) {
        fail(EF_TIMER_ERROR, NULL);
        return false;
    }
    return true;
}

bool end_effector_move_to_height(EndEffector_t *ef, float depth_mm)
{
    int32_t target;
    return ready(ef) && height_target(depth_mm, &target) && move_axis(&ef->lift, target);
}

bool end_effector_move_z(EndEffector_t *ef, float delta_mm)
{
    return ready(ef) && isfinite(delta_mm) &&
        end_effector_move_to_height(ef, end_effector_height(ef) + delta_mm);
}

bool end_effector_rotate(EndEffector_t *ef, float delta_degrees)
{
    int32_t target;
    return ready(ef) && rotation_target(delta_degrees, &target) && move_axis(&ef->rotation, target);
}

static void set_magnet(bool on)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                     on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    assembly.magnet_on = on;
}

bool end_effector_magnetize(EndEffector_t *ef)
{
    if (!ready(ef)) return false;
    set_magnet(true);
    return true;
}

bool end_effector_demagnetize(EndEffector_t *ef)
{
    if (!valid(ef) || busy(ef)) return false;
    set_magnet(false);
    return true;
}

bool end_effector_pickup(EndEffector_t *ef, float pickup_depth_mm,
                         float carry_depth_mm, float rotation_delta_degrees)
{
    int32_t lower, rise, rotate;
    if (!ready(ef) || ef->magnet_on || !height_target(pickup_depth_mm, &lower) ||
        !height_target(carry_depth_mm, &rise) || rise >= lower ||
        !rotation_target(rotation_delta_degrees, &rotate)) return false;
    ef->rise_target = rise;
    ef->rotation_target = rotate;
    ef->sequence = PICK_LOWER;
    if (!move_axis(&ef->lift, lower)) {
        ef->sequence = IDLE;
        return false;
    }
    return true;
}

bool end_effector_place(EndEffector_t *ef, float place_depth_mm, float return_depth_mm)
{
    int32_t lower, rise;
    if (!ready(ef) || !ef->magnet_on || !height_target(place_depth_mm, &lower) ||
        !height_target(return_depth_mm, &rise) || rise >= lower) return false;
    ef->rise_target = rise;
    ef->sequence = PLACE_LOWER;
    if (!move_axis(&ef->lift, lower)) {
        ef->sequence = IDLE;
        return false;
    }
    return true;
}

static bool service_axis(Axis *axis, bool diagnostics)
{
    if ((diagnostics || (axis->moving && axis->remaining == 0)) && !check_driver(axis))
        return false;
    if (axis->moving && axis->remaining == 0) {
        if (!input_matches(axis)) return false;
        axis->moving = false;
    }
    return assembly.error == EF_OK;
}

void end_effector_tick(void)
{
    if (!assembly.initialized || assembly.error != EF_OK) return;
    uint32_t now = HAL_GetTick();
    Axis *axes[] = { &assembly.lift, &assembly.rotation };
    for (unsigned i = 0; i < 2; ++i) {
        Axis *axis = axes[i];
        if (axis->moving && axis->remaining != 0 &&
            (uint32_t)(now - axis->started_at) >= axis->deadline_ms) {
            fail(EF_DEADLINE_ERROR, NULL);
            return;
        }
    }
}

void end_effector_run(EndEffector_t *ef)
{
    if (!valid(ef) || ef->error != EF_OK) return;
    end_effector_tick();
    if (ef->error != EF_OK) return;
    uint32_t now = HAL_GetTick();
    bool diagnostics = (uint32_t)(now - ef->diagnostics_at) >= 100U;
    if (diagnostics) ef->diagnostics_at = now;
    if (!service_axis(&ef->lift, diagnostics) || !service_axis(&ef->rotation, diagnostics)) return;
    if (ef->lift.moving || ef->rotation.moving) return;
    switch (ef->sequence) {
    case PICK_LOWER:
        set_magnet(true);
        ef->dwell_started = HAL_GetTick();
        ef->sequence = PICK_DWELL;
        break;
    case PICK_DWELL:
        if ((uint32_t)(now - ef->dwell_started) >= EF_PICKUP_DWELL_MS) {
            ef->sequence = PICK_RAISE;
            (void)move_axis(&ef->lift, ef->rise_target);
        }
        break;
    case PICK_RAISE:
        ef->sequence = PICK_ROTATE;
        (void)move_axis(&ef->rotation, ef->rotation_target);
        break;
    case PLACE_LOWER:
        set_magnet(false);
        ef->dwell_started = HAL_GetTick();
        ef->sequence = PLACE_DWELL;
        break;
    case PLACE_DWELL:
        if ((uint32_t)(now - ef->dwell_started) >= EF_RELEASE_DWELL_MS) {
            ef->sequence = PLACE_RAISE;
            (void)move_axis(&ef->lift, ef->rise_target);
        }
        break;
    case PICK_ROTATE:
    case PLACE_RAISE:
        ef->sequence = IDLE;
        break;
    case IDLE:
        break;
    }
}

bool end_effector_check_busy(EndEffector_t *ef)
{
    end_effector_run(ef);
    return valid(ef) && busy(ef);
}

EndEffectorError_t end_effector_error(const EndEffector_t *ef)
{
    return valid(ef) ? ef->error : EF_CONFIG_ERROR;
}

float end_effector_height(const EndEffector_t *ef)
{
    return valid(ef) ? ef->lift.position / ef->lift.pulses_per_unit : 0;
}

float end_effector_rotation(const EndEffector_t *ef)
{
    return valid(ef) ? ef->rotation.position / ef->rotation.pulses_per_unit : 0;
}

bool end_effector_magnet_is_on(const EndEffector_t *ef)
{
    return valid(ef) && ef->magnet_on;
}

void end_effector_halt(EndEffector_t *ef)
{
    if (valid(ef)) fail(EF_HALTED, NULL);
}

bool end_effector_destroy(EndEffector_t *ef, bool block)
{
    if (!valid(ef) || (!block && busy(ef))) return false;
    while (end_effector_check_busy(ef)) __WFI();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ef->initialized = false;
    stop_pulses(&ef->lift);
    stop_pulses(&ef->rotation);
    disable_axis(&ef->lift);
    disable_axis(&ef->rotation);
    set_magnet(false);
    ef->owned = false;
    __set_PRIMASK(mask);
    return true;
}

static void pulse_finished(Axis *axis)
{
    if (axis->timer == NULL) return;
    if (__HAL_TIM_GET_FLAG(axis->timer, TIM_FLAG_UPDATE) != RESET &&
        (axis->timer->Instance->DIER & TIM_IT_UPDATE)) {
        __HAL_TIM_CLEAR_FLAG(axis->timer, TIM_FLAG_UPDATE);
        if (assembly.initialized && axis->moving && axis->remaining != 0) {
            axis->position += axis->direction;
            if (--axis->remaining == 0) stop_pulses(axis);
        }
    }
}

void TIM1_UP_TIM16_IRQHandler(void) { pulse_finished(&assembly.lift); }
void TIM3_IRQHandler(void) { pulse_finished(&assembly.rotation); }
#endif
