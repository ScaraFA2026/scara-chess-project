#ifndef APP_BUILD_H
#define APP_BUILD_H
/* Branch default. Override for an explicitly selected diagnostic build. */
#ifndef APP_DIAGNOSTIC
#define APP_DIAGNOSTIC 0
#endif
#ifndef APP_DIAGNOSTIC_MASK
#define APP_DIAGNOSTIC_MASK 0U
#endif
#if APP_DIAGNOSTIC != 0 && APP_DIAGNOSTIC != 1
#error "APP_DIAGNOSTIC must be zero or one"
#endif
#endif
