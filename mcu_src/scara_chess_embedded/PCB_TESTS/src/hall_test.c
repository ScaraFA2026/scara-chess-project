#include "hall_test.h"
#include "main.h"
#include <stdio.h>

static HallTest sensors[] = {
    {.port=J0_HALL_GPIO_Port, .pin=J0_HALL_Pin, .name="J0"},
    {.port=J1_HALL_GPIO_Port, .pin=J1_HALL_Pin, .name="J1"},
    {.port=J2_HALL_GPIO_Port, .pin=J2_HALL_Pin, .name="J2"},
};

static void print_state(const HallTest *sensor)
{
    printf("Hall %s: %s\r\n", sensor->name,
           sensor->stable == GPIO_PIN_RESET ? "MAGNET DETECTED" : "RELEASED");
}

void hall_test_init(void)
{
    for (unsigned i=0; i<3U; ++i) {
        HallTest *sensor = &sensors[i];
        sensor->sample = HAL_GPIO_ReadPin(sensor->port, sensor->pin);
        sensor->stable = sensor->sample;
        sensor->changed_ms = HAL_GetTick();
        print_state(sensor);
    }
}

void hall_test_run(void)
{
    uint32_t now = HAL_GetTick();
    for (unsigned i=0; i<3U; ++i) {
        HallTest *sensor = &sensors[i];
        GPIO_PinState sample = HAL_GPIO_ReadPin(sensor->port, sensor->pin);
        if (sample != sensor->sample) {
            sensor->sample = sample;
            sensor->changed_ms = now;
        }
        if (sample != sensor->stable &&
            (uint32_t)(now - sensor->changed_ms) >= 20U) {
            sensor->stable = sample;
            print_state(sensor);
        }
    }
}
