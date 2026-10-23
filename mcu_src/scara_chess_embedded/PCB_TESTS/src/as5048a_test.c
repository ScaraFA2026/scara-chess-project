#include "as5048a_test.h"
#include "main.h"
#include <stdio.h>

extern SPI_HandleTypeDef hspi2;

static As5048aTest encoders[] = {
    {{&hspi2, CS_J0_ENCODER_GPIO_Port, CS_J0_ENCODER_Pin}, "AS5048A J0"},
    {{&hspi2, CS_J1_ENCODER_GPIO_Port, CS_J1_ENCODER_Pin}, "AS5048A J1"},
};
static uint32_t checked_at_ms;
static unsigned next_encoder;

static bool check_encoder(As5048aTest *test)
{
    uint16_t errors, high, low, ignored;
    As5048a *sensor = &test->sensor;

    if (as5048a_read(sensor, AS5048A_ERROR_REGISTER, &errors) != HAL_OK ||
        as5048a_read(sensor, AS5048A_ZERO_HIGH_REGISTER, &high) != HAL_OK ||
        as5048a_read(sensor, AS5048A_ZERO_LOW_REGISTER, &low) != HAL_OK) {
        printf("%s: register read/parity failure\r\n", test->name);
        return false;
    }

    /* 0x4001 is a valid read of ERRFL. Flip only its parity bit. */
    if (as5048a_transfer(sensor, 0xC001U, &ignored) != HAL_OK ||
        as5048a_read(sensor, AS5048A_ERROR_REGISTER, &errors) != HAL_OK ||
        (errors & 7U) != 4U) {
        printf("%s: parity challenge failed; check MOSI/MISO/CS\r\n", test->name);
        return false;
    }
    if (as5048a_read(sensor, AS5048A_ERROR_REGISTER, &errors) != HAL_OK ||
        (errors & 0x4007U) != 0U) {
        printf("%s: communication error did not clear\r\n", test->name);
        return false;
    }

    printf("%s: SPI PASS, zero storage HI=0x%02X LO=0x%02X\r\n",
           test->name, (unsigned)(high & 0xFFU), (unsigned)(low & 0x3FU));
    return true;
}

void as5048a_test_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    HAL_GPIO_WritePin(CS_J0_ENCODER_GPIO_Port, CS_J0_ENCODER_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(CS_J1_ENCODER_GPIO_Port, CS_J1_ENCODER_Pin, GPIO_PIN_SET);
    for (unsigned i = 0; i < 2U; ++i) {
        (void)check_encoder(&encoders[i]);
    }
    checked_at_ms = HAL_GetTick();
    next_encoder = 0;
}

void as5048a_test_run(void)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - checked_at_ms) >= 1000U) {
        (void)check_encoder(&encoders[next_encoder]);
        next_encoder ^= 1U;
        checked_at_ms = now;
    }
}
