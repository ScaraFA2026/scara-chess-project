#ifndef PCB_TESTS_H
#define PCB_TESTS_H

/* Keep test mode enabled even when all component tests are disabled.
 * Set to 0 only when intentionally returning to the robot application. */
#ifndef PCB_TEST_MODE
#define PCB_TEST_MODE 1
#endif

/* Set to 1 to enable a test, or 0 to disable it. */
#ifndef BUTTON_COMPONENT_TEST
#define BUTTON_COMPONENT_TEST 0
#endif

#ifndef OLED_COMPONENT_TEST
#define OLED_COMPONENT_TEST 0
#endif

#ifndef LED_COMPONENT_TEST
#define LED_COMPONENT_TEST 1
#endif

#ifndef HALL_COMPONENT_TEST
#define HALL_COMPONENT_TEST 0
#endif

#ifndef AS5048A_COMPONENT_TEST
#define AS5048A_COMPONENT_TEST 0
#endif

#ifndef ROTARY_COMPONENT_TEST
#define ROTARY_COMPONENT_TEST 0
#endif

#ifndef COMPREHENSIVE_TEST
/* Runs implemented tests together; deferred EF motor and magnet remain opt-in. */
#define COMPREHENSIVE_TEST 0
#endif

#ifndef MAGNET_COMPONENT_TEST
/* Deferred hardware: comprehensive mode does not automatically enable this. */
#define MAGNET_COMPONENT_TEST 0
#endif

#ifndef STEPPER_J2_COMPONENT_TEST
#define STEPPER_J2_COMPONENT_TEST 0
#endif
#ifndef STEPPER_EF_COMPONENT_TEST
#define STEPPER_EF_COMPONENT_TEST 0
#endif

#ifndef QDD_COMPONENT_TEST
#define QDD_COMPONENT_TEST 0
#endif
#ifndef QDD_BLOCKING_TEST
#define QDD_BLOCKING_TEST 0
#endif
#if QDD_BLOCKING_TEST && (QDD_COMPONENT_TEST || COMPREHENSIVE_TEST)
#error "Select blocking QDD testing separately from the 50 Hz tests."
#endif

/**
 * @ brief : Initialize enabled PCB tests once after peripheral and serial setup.
 *           Call before the main loop because OLED and LED startup use delays.
 * @ param : None.
 * @ return : None. Test status is printed to the serial terminal.
 */
void pcb_tests_init(void);

/**
 * @ brief : Run one polling iteration of the enabled PCB component tests.
 *           Call every 20 ms from the main loop after pcb_tests_init().
 *           The caller controls loop timing. QDD_BLOCKING_TEST can wait for CAN.
 * @ param : None.
 * @ return : None.
 */
void pcb_tests_run(void);

/**
 * @ brief : Sample enabled fast inputs from the 1 ms SysTick interrupt.
 * @ param : None.
 * @ return : None.
 */
void pcb_tests_tick(void);

#endif
