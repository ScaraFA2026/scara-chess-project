#include "tests.h"

#if BUTTON_COMPONENT_TEST || COMPREHENSIVE_TEST
#include "button_test.h"
#endif

void pcb_tests_run(void)
{
#if BUTTON_COMPONENT_TEST || COMPREHENSIVE_TEST
    button_test_run();
#endif
}
