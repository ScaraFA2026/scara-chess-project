#ifndef SCARA_BOARD_PROFILE_H
#define SCARA_BOARD_PROFILE_H

/* Compile with exactly one profile. Legacy IDE builds remain Nucleo builds. */
#if !defined(BOARD_PROFILE_NUCLEO_G474RE) && !defined(BOARD_PROFILE_PCB_G474RB)
#define BOARD_PROFILE_NUCLEO_G474RE 1
#endif
#if defined(BOARD_PROFILE_NUCLEO_G474RE) && defined(BOARD_PROFILE_PCB_G474RB)
#error "Select exactly one SCARA board profile"
#endif

#if defined(BOARD_PROFILE_PCB_G474RB)
#define BOARD_PROFILE_NAME "pcb-g474rb"
#define BOARD_FLASH_BYTES (128UL * 1024UL)
#define BOARD_HAS_NUCLEO_BSP 0
#define BOARD_USE_HSE_BYPASS 1
/* Rev C.1: powered 8 MHz oscillator on PF0; PF1 is not a crystal output. */
#if defined(HSE_VALUE) && HSE_VALUE != 8000000UL
#error "SCARA Rev C.1 requires HSE_VALUE=8000000"
#endif
#ifndef HSE_VALUE
#define HSE_VALUE 8000000UL
#endif
#else
#define BOARD_PROFILE_NAME "nucleo-g474re"
#define BOARD_FLASH_BYTES (512UL * 1024UL)
#define BOARD_HAS_NUCLEO_BSP 1
#define BOARD_USE_HSE_BYPASS 0
#endif

#endif
