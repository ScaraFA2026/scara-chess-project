#include "magnet_test.h"
#include "main.h"

static MagnetTest magnet;

void magnet_test_init(void)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                      GPIO_PIN_RESET);
    magnet = (MagnetTest){.phase = MAGNET_WAITING, .changed_at = HAL_GetTick()};
#if MAGNET_TEST_HOLD_ON
    printf("Magnet test armed: PB12 stays ON after 1 second. Remove load power to stop.\r\n");
#else
    printf("Magnet test armed: one %lu ms PB12 pulse after 1 second.\r\n",
           (unsigned long)MAGNET_TEST_PULSE_MS);
#endif
}

void magnet_test_run(void)
{
    if (magnet.phase == MAGNET_WAITING && HAL_GetTick() - magnet.changed_at >= 1000) {
        magnet.changed_at = HAL_GetTick();
        HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                          GPIO_PIN_SET);
        magnet.phase = MAGNET_ON;
#if MAGNET_TEST_HOLD_ON
        printf("Magnet: ON (continuous). Remove load power to stop.\r\n");
#else
        printf("Magnet: ON\r\n");
#endif
    }
    if (magnet.phase == MAGNET_DONE && !magnet.reported) {
        magnet.reported = true;
        printf("Magnet: OFF; pulse complete. Verify MOSFET output/load response.\r\n");
    }
}

void magnet_test_tick(void)
{
    if (!MAGNET_TEST_HOLD_ON && magnet.phase == MAGNET_ON &&
        HAL_GetTick() - magnet.changed_at >= MAGNET_TEST_PULSE_MS) {
        HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                          GPIO_PIN_RESET);
        magnet.phase = MAGNET_DONE;
    }
}

