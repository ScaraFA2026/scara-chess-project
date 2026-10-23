#include "magnet_test.h"
#include "main.h"

static MagnetTest magnet;

void magnet_test_init(void)
{
    HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                      GPIO_PIN_RESET);
    magnet = (MagnetTest){.phase = MAGNET_WAITING, .changed_at = HAL_GetTick()};
    printf("Magnet test armed: one 100 ms PB12 pulse after 1 second.\r\n");
}

void magnet_test_run(void)
{
    if (magnet.phase == MAGNET_WAITING && HAL_GetTick() - magnet.changed_at >= 1000) {
        magnet.changed_at = HAL_GetTick();
        HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                          GPIO_PIN_SET);
        magnet.phase = MAGNET_ON;
        printf("Magnet: ON\r\n");
    }
    if (magnet.phase == MAGNET_DONE && !magnet.reported) {
        magnet.reported = true;
        printf("Magnet: OFF; pulse complete. Verify MOSFET output/load response.\r\n");
    }
}

void magnet_test_tick(void)
{
    if (magnet.phase == MAGNET_ON && HAL_GetTick() - magnet.changed_at >= MAGNET_TEST_PULSE_MS) {
        HAL_GPIO_WritePin(ELECTRO_MAGNET_TOGGLE_GPIO_Port, ELECTRO_MAGNET_TOGGLE_Pin,
                          GPIO_PIN_RESET);
        magnet.phase = MAGNET_DONE;
    }
}

