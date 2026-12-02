#include "main.h"
#include "home_switches.h"
#include "axes.h"
#include "motion_config.h"
#include "stepper_spi.h"
#include "TMC2240.h"
#include <math.h>

extern TIM_HandleTypeDef htim1, htim3;
typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *dir_port, *enable_port;
    uint16_t dir_pin, enable_pin;
    volatile int32_t position, goal, increment;
    volatile bool running;
} PawnAxis;
static PawnAxis axes[2] = {
    {.timer=&htim1, .channel=TIM_CHANNEL_1, .dir_port=DIR_J2_GPIO_Port,
     .dir_pin=DIR_J2_Pin, .enable_port=STEP_J2_EN_GPIO_Port, .enable_pin=STEP_J2_EN_Pin},
    {.timer=&htim3, .channel=TIM_CHANNEL_2, .dir_port=STEP_EF_DIR_GPIO_Port,
     .dir_pin=STEP_EF_DIR_Pin, .enable_port=STEP_EF_EN_GPIO_Port, .enable_pin=STEP_EF_EN_Pin}
};
static volatile bool z_seeking, z_homed, z_timeout;
static volatile uint32_t z_started;
static volatile bool z_confirming;
static volatile uint32_t z_contact_at, z_contact_edges, z_rejected_glitches;

static void stop_axis(PawnAxis *a)
{
    __HAL_TIM_DISABLE_IT(a->timer, TIM_IT_UPDATE);
    a->timer->Instance->CR1 &= ~TIM_CR1_CEN;
    /* Reset HAL's channel state as well as the hardware counter. Otherwise the
     * next HAL_TIM_PWM_Start rejects this channel as BUSY after the first leg. */
    (void)HAL_TIM_PWM_Stop(a->timer, a->channel);
    __HAL_TIM_SET_COUNTER(a->timer, 0);
    __HAL_TIM_CLEAR_FLAG(a->timer, TIM_FLAG_UPDATE);
    a->running = false;
}
static bool home_contact(void)
{
    if (!z_seeking) return false;
    if (HAL_GPIO_ReadPin(Z_HOME_PORT, Z_HOME_PIN) != GPIO_PIN_RESET) {
        if (z_confirming) { z_confirming=false; ++z_rejected_glitches; }
        return false;
    }
    if (!z_confirming) {
        stop_axis(&axes[0]);
        z_confirming=true;
        z_contact_at=HAL_GetTick();
        ++z_contact_edges;
    }
    if ((uint32_t)(HAL_GetTick()-z_contact_at)>=ARM_Z_CONTACT_MS) {
        axes[0].position = axes[0].goal = 0;
        z_seeking = false;
        z_confirming = false;
        z_homed = true;
    }
    return true;
}
static void direction(unsigned id)
{
    PawnAxis *a = &axes[id];
    /* Z positive depth is DIR LOW; tool positive CCW is DIR HIGH. */
    bool high = id == 0 ? a->increment < 0 : a->increment > 0;
    HAL_GPIO_WritePin(a->dir_port, a->dir_pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static bool start_axis(unsigned id)
{
    PawnAxis *a = &axes[id];
    direction(id);
    HAL_GPIO_WritePin(a->enable_port, a->enable_pin, GPIO_PIN_RESET);
    a->timer->Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(a->timer, 0);
    __HAL_TIM_CLEAR_FLAG(a->timer, TIM_FLAG_UPDATE);
    a->running = true;
    __HAL_TIM_ENABLE_IT(a->timer, TIM_IT_UPDATE);
    if (HAL_TIM_PWM_Start(a->timer, a->channel) != HAL_OK) {
        stop_axis(a);
        return false;
    }
    return true;
}
int axes_init(void)
{
    z_seeking = z_homed = z_timeout = false;
    z_confirming=false;
    z_contact_edges=z_rejected_glitches=0;
    tmc2240_initCache();
    GPIO_InitTypeDef gpio = {.Pin=Z_HOME_PIN, .Mode=GPIO_MODE_INPUT, .Pull=GPIO_PULLUP};
    HAL_GPIO_Init(Z_HOME_PORT, &gpio);
    for (unsigned id=0; id<2; ++id) {
        PawnAxis *a = &axes[id];
        stop_axis(a);
        a->position = a->goal = a->increment = 0;
        HAL_GPIO_WritePin(a->enable_port, a->enable_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(a->dir_port, a->dir_pin, GPIO_PIN_RESET);
        tmc2240_fieldWrite(id, TMC2240_CURRENT_RANGE_FIELD, 0);
        tmc2240_fieldWrite(id, TMC2240_GLOBALSCALER_FIELD, 148U);
        tmc2240_fieldWrite(id, TMC2240_IRUN_FIELD, 31U);
        tmc2240_fieldWrite(id, TMC2240_IHOLD_FIELD, 16);
        tmc2240_fieldWrite(id, TMC2240_EN_PWM_MODE_FIELD, 0);
        tmc2240_fieldWrite(id, TMC2240_MRES_FIELD, 4);
        tmc2240_fieldWrite(id, TMC2240_TOFF_FIELD, 5);
        tmc2240_writeRegister(id, TMC2240_GSTAT, 0x1f);
        if (tmc2240_fieldRead(id, TMC2240_VERSION_FIELD) != 0x40 || !stepper_spi_ok(id)) return (int)id + 1;
        uint32_t clock = id == 0 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
        if (RCC->CFGR & (id == 0 ? RCC_CFGR_PPRE2 : RCC_CFGR_PPRE1)) clock *= 2U;
        uint32_t hz = id == 0 ? ARM_Z_STEP_HZ : ARM_TOOL_STEP_HZ;
        if (clock % 1000000U || clock < 1000000U || clock / 1000000U > 65536U) return (int)id + 1;
        a->timer->Instance->PSC = clock / 1000000U - 1U;
        a->timer->Instance->ARR = 1000000U / hz - 1U;
        a->timer->Instance->CR1 &= ~TIM_CR1_OPM;
        if (id == 0) a->timer->Instance->RCR = 0;
        TIM_OC_InitTypeDef pwm = {.OCMode=TIM_OCMODE_PWM2, .Pulse=(1000000U / hz)/2U,
            .OCPolarity=TIM_OCPOLARITY_HIGH, .OCNPolarity=TIM_OCNPOLARITY_HIGH};
        if (HAL_TIM_PWM_ConfigChannel(a->timer, &pwm, a->channel) != HAL_OK) return (int)id + 1;
        IRQn_Type irq = id == 0 ? TIM1_UP_TIM16_IRQn : TIM3_IRQn;
        HAL_NVIC_SetPriority(irq, 2, 0);
        HAL_NVIC_EnableIRQ(irq);
        HAL_GPIO_WritePin(a->enable_port, a->enable_pin, GPIO_PIN_RESET);
    }
    return 0;
}
bool axes_home_z(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    stop_axis(&axes[0]);
    z_homed = z_timeout = false;
    z_confirming=false;
    z_seeking = true;
    z_started = HAL_GetTick();
    axes[0].increment = -1;
    bool ok = home_contact() || start_axis(0);
    __set_PRIMASK(mask);
    return ok;
}
bool axes_move_z(float depth_mm)
{
    if (!z_homed || !isfinite(depth_mm) || depth_mm < 0.0f || depth_mm > 200.0f) return false;
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    PawnAxis *a=&axes[0];
    if (a->running) { __set_PRIMASK(mask); return false; }
    a->goal=(int32_t)lroundf(depth_mm * ARM_Z_PULSES_PER_MM);
    a->increment=a->goal > a->position ? 1 : -1;
    bool ok = a->goal == a->position || start_axis(0);
    __set_PRIMASK(mask);
    return ok;
}
bool axes_tool_target(int32_t target)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    PawnAxis *a=&axes[1];
    a->goal=target;
    bool ok=true;
    if (!a->running && a->goal != a->position) {
        a->increment=a->goal > a->position ? 1 : -1;
        ok=start_axis(1);
    }
    __set_PRIMASK(mask);
    return ok;
}
void axes_tick(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    (void)home_contact();
    if (z_seeking && (uint32_t)(HAL_GetTick()-z_started) >= ARM_Z_HOME_MS) {
        z_timeout=true; z_seeking=false; stop_axis(&axes[0]);
    }
    __set_PRIMASK(mask);
}
bool axes_service(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    bool ok=true;
    /* Resume after a rejected LOW without resetting the original seek deadline. */
    if (z_seeking && !z_confirming && !axes[0].running)
        ok=home_contact() || start_axis(0);
    __set_PRIMASK(mask);
    return ok;
}
void axes_stop(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    z_seeking=false;
    z_confirming=false;
    for (unsigned i=0;i<2;++i) { stop_axis(&axes[i]); axes[i].goal=axes[i].position; }
    __set_PRIMASK(mask);
}
static void finished(unsigned id)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    PawnAxis *a=&axes[id];
    if (__HAL_TIM_GET_FLAG(a->timer,TIM_FLAG_UPDATE) && (a->timer->Instance->DIER & TIM_IT_UPDATE)) {
        __HAL_TIM_CLEAR_FLAG(a->timer,TIM_FLAG_UPDATE);
        a->position += a->increment;
        if (!(id == 0 && home_contact())) {
            if (!(id == 0 && z_seeking)) {
                if (a->position == a->goal) stop_axis(a);
                else {
                    a->increment=a->goal > a->position ? 1 : -1;
                    direction(id); /* Change only after the falling STEP edge. */
                }
            }
        }
    }
    __set_PRIMASK(mask);
}
void TIM1_UP_TIM16_IRQHandler(void) { finished(0); }
void TIM3_IRQHandler(void) { finished(1); }
bool axes_z_busy(void) { return axes[0].running; }
bool axes_z_homed(void) { return z_homed; }
bool axes_home_timeout(void) { return z_timeout; }
bool axes_tool_busy(void) { return axes[1].running; }
int32_t axes_z_steps(void) { return axes[0].position; }
int32_t axes_tool_steps(void) { return axes[1].position; }
