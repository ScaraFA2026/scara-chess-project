#include "end_effector.h"
#include "end_effector_demo.h"
#include <assert.h>
#include <stdio.h>

struct EndEffector { unsigned unused; };
static struct EndEffector fake;
GPIO_TypeDef gpio_b;
SPI_HandleTypeDef hspi3;
TIM_HandleTypeDef htim1;
static uint32_t now;
static unsigned pins, pickups, placements, halts, ticks;
static bool busy, magnet, init_ok, accept_command, fail_in_busy_check;
static EndEffectorError_t error;

uint32_t HAL_GetTick(void) { return now; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == &gpio_b);
    return (pins & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
EndEffector_t *end_effector_init(SPI_HandleTypeDef *spi, TIM_HandleTypeDef *timer,
                               uint32_t channel)
{
    assert(spi == &hspi3 && timer == &htim1 && channel == TIM_CHANNEL_1);
    return init_ok ? &fake : NULL;
}
void end_effector_run(EndEffector_t *ef) { assert(ef == &fake); }
void end_effector_tick(void) { ++ticks; }
bool end_effector_check_busy(EndEffector_t *ef)
{
    assert(ef == &fake);
    if (fail_in_busy_check) error = EF_DRIVER_ERROR;
    return busy;
}
EndEffectorError_t end_effector_error(const EndEffector_t *ef)
{
    assert(ef == &fake);
    return error;
}
bool end_effector_magnet_is_on(const EndEffector_t *ef)
{
    assert(ef == &fake);
    return magnet;
}
void end_effector_halt(EndEffector_t *ef)
{
    assert(ef == &fake);
    ++halts;
    busy = false;
    error = EF_HALTED;
}
bool end_effector_pickup(EndEffector_t *ef, float depth, float carry, float degrees)
{
    assert(ef == &fake && depth == 70.0f && carry == 0.0f && degrees == 90.0f);
    if (!accept_command) return false;
    ++pickups;
    busy = magnet = true;
    return true;
}
bool end_effector_place(EndEffector_t *ef, float depth, float carry)
{
    assert(ef == &fake && depth == 70.0f && carry == 0.0f);
    if (!accept_command) return false;
    ++placements;
    busy = true;
    magnet = false;
    return true;
}

static void advance(unsigned ms) { now += ms; end_effector_demo_run(); }
static void set_button(unsigned pin, bool pressed)
{
    if (pressed) pins &= ~pin;
    else pins |= pin;
    advance(0);
    advance(20);
}
static void reset(unsigned initial_pins)
{
    now = pickups = placements = halts = ticks = 0;
    pins = initial_pins;
    busy = magnet = fail_in_busy_check = false;
    init_ok = accept_command = true;
    error = EF_OK;
    end_effector_demo_init();
}

int main(void)
{
    reset(BUTTON2_Pin); /* Button 1 held at reset must not start. */
    advance(100);
    assert(pickups == 0);
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(pickups == 1 && placements == 0);
    advance(100);
    assert(pickups == 1);
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true); /* Busy press is discarded. */
    busy = false;
    advance(0);
    advance(100);
    assert(placements == 0);
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(placements == 1);
    busy = false;
    advance(0);
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(pickups == 2);
    end_effector_demo_tick();
    assert(ticks == 1);
    set_button(BUTTON2_Pin, true);
    assert(halts == 1 && magnet);
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(pickups == 2); /* Halt is latched. */

    reset(BUTTON1_Pin | BUTTON2_Pin);
    pins &= ~BUTTON1_Pin;
    advance(0);
    advance(10);
    pins |= BUTTON1_Pin;
    advance(0);
    advance(20);
    assert(pickups == 0); /* Contact bounce is ignored. */
    set_button(BUTTON1_Pin, true);
    set_button(BUTTON1_Pin, false);
    pins &= ~BUTTON1_Pin;
    advance(0);
    busy = false;
    advance(20); /* Completion and fresh press in same pass: discard press. */
    assert(pickups == 1 && placements == 0);

    reset(BUTTON1_Pin); /* Holding halt at startup inhibits starts. */
    set_button(BUTTON1_Pin, true);
    assert(pickups == 0 && halts == 0);
    set_button(BUTTON2_Pin, false);
    set_button(BUTTON1_Pin, false);
    pins = 0; /* Simultaneous press: halt wins. */
    advance(0);
    advance(20);
    assert(halts == 1 && pickups == 0);

    reset(BUTTON1_Pin | BUTTON2_Pin);
    accept_command = false;
    set_button(BUTTON1_Pin, true);
    assert(pickups == 0);
    accept_command = true;
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(pickups == 1);
    busy = false;
    fail_in_busy_check = true;
    advance(0);
    error = EF_OK;
    set_button(BUTTON1_Pin, false);
    set_button(BUTTON1_Pin, true);
    assert(placements == 0); /* A diagnostic fault is not completion. */

    reset(BUTTON1_Pin | BUTTON2_Pin);
    init_ok = false;
    end_effector_demo_init();
    set_button(BUTTON1_Pin, true);
    assert(pickups == 0);
    puts("End-effector demo button/sequence integration PASS");
    return 0;
}
