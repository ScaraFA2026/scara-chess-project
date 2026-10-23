#ifndef PCB_AS5048A_TEST_H
#define PCB_AS5048A_TEST_H

#include "as5048a.h"

typedef struct {
    /* Transport configuration for one independently selected encoder. */
    As5048a sensor;
    /* Human-readable identifier printed with its result. */
    const char *name;
} As5048aTest;

/**
 * @ brief : Enable CS timing and test both encoders without requiring magnets.
 *           Read zero-offset storage and verify error-register parity detection
 *           and clearing. Never write configuration or program OTP.
 * @ param : None.
 * @ return : None. Prints PASS or failure for each encoder.
 */
void as5048a_test_init(void);

/**
 * @ brief : Repeat one encoder's communication check each second.
 * @ param : None.
 * @ return : None. Prints the register values or failing protocol check.
 */
void as5048a_test_run(void);

#endif
