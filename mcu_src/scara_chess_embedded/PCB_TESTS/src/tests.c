#include "tests.h"

#if PCB_TEST_MODE
#include "qdd_test.h"
#include "stepper_test.h"
#include "magnet_test.h"

#if COMPREHENSIVE_TEST
static bool button_on[2];
static uint32_t maximum_us, overruns, reported_at;
#endif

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
#if COMPREHENSIVE_TEST
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif
#if MAGNET_COMPONENT_TEST
    magnet_test_init();
#endif
    /* SPI3 is shared: every device must be deselected before any transaction. */
    HAL_GPIO_WritePin(GPIOC, CS_J2_SETUP_Pin | CS_SCREEN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, STEP_EF_CS_Pin | CS_SCREEN2_Pin | CS_SCREEN3_Pin, GPIO_PIN_SET);
#if STEPPER_J2_COMPONENT_TEST || STEPPER_EF_COMPONENT_TEST || COMPREHENSIVE_TEST
    stepper_test_init(STEPPER_J2_COMPONENT_TEST || COMPREHENSIVE_TEST,
                      STEPPER_EF_COMPONENT_TEST);
#endif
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
#if COMPREHENSIVE_TEST
    uint32_t started = DWT->CYCCNT;
#endif
#if MAGNET_COMPONENT_TEST
    magnet_test_run();
#endif
#if STEPPER_J2_COMPONENT_TEST || STEPPER_EF_COMPONENT_TEST || COMPREHENSIVE_TEST
    stepper_test_run();
#endif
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
#if COMPREHENSIVE_TEST
    uint8_t presses = button_test_take_presses();
    if (presses & 1) button_on[0] = !button_on[0];
    if (presses & 2) button_on[1] = !button_on[1];
    oled_test_set_status(button_on[0], button_on[1], led_test_color());
    oled_test_run();
    if (HAL_GetTick() - reported_at >= 5000) {
        reported_at = HAL_GetTick();
        printf("PCB loop: max=%lu us, over-20ms=%lu (since reset)\r\n",
               (unsigned long)maximum_us, (unsigned long)overruns);
    }
    uint32_t elapsed_us = (DWT->CYCCNT - started) / (SystemCoreClock / 1000000U);
    if (elapsed_us > maximum_us) maximum_us = elapsed_us;
    if (elapsed_us > 20000) ++overruns;
#endif
}

void pcb_tests_tick(void)
{
#if MAGNET_COMPONENT_TEST
    magnet_test_tick();
#endif
#if ROTARY_COMPONENT_TEST || COMPREHENSIVE_TEST
    rotary_test_tick();
#endif
}

#endif /* PCB_TEST_MODE */
