#include "stm32g4xx_hal.h"
extern GPIO_TypeDef test_gpio;
#define STEP_EF_EN_GPIO_Port (&test_gpio)
#define STEP_EF_EN_Pin 1
#define STEP_EF_DIR_GPIO_Port (&test_gpio)
#define STEP_EF_DIR_Pin 2
#define EF_HALL_GPIO_Port (&test_gpio)
#define EF_HALL_Pin 4
#define STEP_EF_CS_GPIO_Port (&test_gpio)
#define STEP_EF_CS_Pin 8
#define CS_J2_SETUP_GPIO_Port (&test_gpio)
#define CS_J2_SETUP_Pin 16
#define TEST_MAGNET_Pin 32
