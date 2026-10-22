#include "stm32g4xx_hal.h"
extern GPIO_TypeDef test_gpio;
#define STEP_J2_EN_GPIO_Port (&test_gpio)
#define STEP_J2_EN_Pin 1
#define DIR_J2_GPIO_Port (&test_gpio)
#define DIR_J2_Pin 2
#define ELECTRO_MAGNET_TOGGLE_GPIO_Port (&test_gpio)
#define ELECTRO_MAGNET_TOGGLE_Pin 4
#define J2_HALL_GPIO_Port (&test_gpio)
#define J2_HALL_Pin 8
#define CS_J2_SETUP_GPIO_Port (&test_gpio)
#define CS_J2_SETUP_Pin 16
