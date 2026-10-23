#include "tests.h"
#include "qdd_test.h"

#if HALL_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "hall_test.h"
#endif

#if AS5048A_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "as5048a_test.h"
#endif

#if ROTARY_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "rotary_test.h"
#endif

#if LED_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "led_test.h"
#endif

#if BUTTON_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "button_test.h"
#endif

#if OLED_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "oled_test.h"
#include <stdio.h>
#endif

void pcb_tests_init(void)
{
#if QDD_COMPONENT_TEST || QDD_BLOCKING_TEST || COMPREHENSIVE_TEST
    qdd_test_init(QDD_BLOCKING_TEST != 0);
#endif
#if HALL_COMPONENT_TEST || COMPREHENSIVE_TEST
    hall_test_init();
#endif
#if AS5048A_COMPONENT_TEST || COMPREHENSIVE_TEST
    as5048a_test_init();
#endif
#if ROTARY_COMPONENT_TEST || COMPREHENSIVE_TEST
    rotary_test_init();
#endif
#if LED_COMPONENT_TEST || COMPREHENSIVE_TEST
    led_test_init();
#endif

#if OLED_COMPONENT_TEST || COMPREHENSIVE_TEST
    OledStatus status = oled_test_init();
    if (status != OLED_OK) {
        printf("OLED test failed (status %d). Reset to retry.\r\n", (int)status);
    } else {
        printf("OLED labels sent. Check Screen 1, Screen 2, and Screen 3.\r\n");
    }
#endif
}

void pcb_tests_run(void)
{
#if QDD_COMPONENT_TEST || QDD_BLOCKING_TEST || COMPREHENSIVE_TEST
    qdd_test_run();
#endif
#if HALL_COMPONENT_TEST || COMPREHENSIVE_TEST
    hall_test_run();
#endif
#if AS5048A_COMPONENT_TEST || COMPREHENSIVE_TEST
    as5048a_test_run();
#endif
#if ROTARY_COMPONENT_TEST || COMPREHENSIVE_TEST
    rotary_test_run();
#endif
#if LED_COMPONENT_TEST || COMPREHENSIVE_TEST
    led_test_run();
#endif

#if BUTTON_COMPONENT_TEST || COMPREHENSIVE_TEST
    button_test_run();
#endif
}

void pcb_tests_tick(void)
{
#if ROTARY_COMPONENT_TEST || COMPREHENSIVE_TEST
    rotary_test_tick();
#endif
}
