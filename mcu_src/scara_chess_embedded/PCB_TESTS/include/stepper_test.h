#ifndef STEPPER_TEST_H
#define STEPPER_TEST_H
#include "main.h"
#include <stdbool.h>

#define STEPPER_TEST_PULSES 256U
#define STEPPER_TEST_GLOBALSCALER 148U
#define STEPPER_TEST_RUN_CURRENT 31U

typedef struct {
    /* Hardware timer that generates STEP pulses without main-loop delays. */
    TIM_HandleTypeDef *timer;
    /* PWM channel assigned to this motor's STEP pin. */
    uint32_t channel;
    /* GPIO port driving the direction signal. */
    GPIO_TypeDef *dir_port;
    /* GPIO pin driving the direction signal. */
    uint16_t dir_pin;
    /* GPIO port driving the active-low driver enable. */
    GPIO_TypeDef *enable_port;
    /* GPIO pin driving the active-low driver enable. */
    uint16_t enable_pin;
    /* Short channel name used in serial output. */
    const char *name;
    /* Pulses still to finish; decremented at falling edges in the timer ISR. */
    volatile uint32_t remaining;
} StepperTestChannel;

/**
 * @ brief : Configure selected TMC2240 channels and verify SPI before movement.
 * @ param j2: Enable the vertical-motor channel test.
 * @ param ef: Enable the end-effector rotation channel test.
 * @ return : None. SPI failures leave the affected drivers disabled.
 */
void stepper_test_init(bool j2, bool ef);
/**
 * @ brief : Run each selected motor forward and backward for 256 pulses at 500 Hz.
 * @ param : None.
 * @ return : None. Reports driver checks and pulse completion, not shaft feedback.
 */
void stepper_test_run(void);
/**
 * @ brief : Read the latched transport status for a TMC2240 test channel.
 * @ param id: Driver index, 0 for J2 or 1 for end-effector rotation.
 * @ return : True if all SPI transfers for this channel have succeeded.
 */
bool stepper_test_spi_ok(unsigned id);
#endif

