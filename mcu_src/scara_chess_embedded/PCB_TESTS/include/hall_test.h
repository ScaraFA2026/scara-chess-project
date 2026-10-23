#ifndef PCB_HALL_TEST_H
#define PCB_HALL_TEST_H
#include "stm32g4xx_hal.h"

typedef struct {
    /* GPIO port wired to the sensor's open-collector output. */
    GPIO_TypeDef *port;
    /* Pin mask identifying the sensor input. */
    uint16_t pin;
    /* Joint label printed with the sensor state. */
    const char *name;
    /* Latest raw level; a change restarts the stability interval. */
    GPIO_PinState sample;
    /* Last accepted level: LOW means magnet detected. */
    GPIO_PinState stable;
    /* Tick when the raw level last changed. */
    uint32_t changed_ms;
} HallTest;

/**
 * @ brief : Print the initial state of J0, J1 and J2 digital Hall sensors.
 *           Inputs require pull-ups to 3.3 V and a common sensor/STM32 ground.
 * @ param : None.
 * @ return : None.
 */
void hall_test_init(void);

/**
 * @ brief : Print magnet-detected/released changes after 20 ms of stability.
 *           This is a manual sensor test, not a homing or limit-stop routine.
 * @ param : None.
 * @ return : None.
 */
void hall_test_run(void);
#endif
