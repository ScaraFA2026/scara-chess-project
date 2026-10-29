#ifndef APP_BUILD_H
#define APP_BUILD_H
/* Branch default. Override for an explicitly selected diagnostic build. */
#ifndef APP_DIAGNOSTIC
#define APP_DIAGNOSTIC 1
#endif
#ifndef APP_DIAGNOSTIC_MASK
#define APP_DIAGNOSTIC_MASK 0U
#endif
#ifndef APP_ARM_TEST
#define APP_ARM_TEST 0
#endif
#ifndef APP_HOST_UART
#define APP_HOST_UART APP_ARM_TEST
#endif
#if APP_DIAGNOSTIC != 0 && APP_DIAGNOSTIC != 1
#error "APP_DIAGNOSTIC must be zero or one"
#endif
#if (APP_ARM_TEST != 0 && APP_ARM_TEST != 1) || (APP_HOST_UART != 0 && APP_HOST_UART != 1)
#error "APP_ARM_TEST and APP_HOST_UART must be zero or one"
#endif
#if APP_ARM_TEST && APP_DIAGNOSTIC
#error "ARM test uses the production application FSM"
#endif
#if APP_HOST_UART && !APP_ARM_TEST
#error "UART host transport is reserved for explicit ARM-test builds"
#endif
#endif
