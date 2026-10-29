#include "host_uart.h"
#include "app_build.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USART_TypeDef fake_lpuart;
uint32_t fake_primask;

#if APP_ARM_TEST && APP_HOST_UART
static UART_HandleTypeDef uart = { .Instance = LPUART1 };
static uint8_t *rx_destination;
static const uint8_t *tx_source;
static uint16_t tx_size;
static bool rx_pending, tx_pending;
static HAL_StatusTypeDef receive_result = HAL_OK;
static HAL_StatusTypeDef transmit_result = HAL_OK;
static HAL_StatusTypeDef abort_result = HAL_OK;
static unsigned receive_calls, transmit_calls, abort_calls;
static unsigned interrupt_after_unlock;

/* Inject a UART loss immediately after a foreground critical section. */
void test_restore_primask(uint32_t mask)
{
    fake_primask = mask;
    if (mask == 0U && interrupt_after_unlock != 0U && --interrupt_after_unlock == 0U) {
        uart.ErrorCode = HAL_UART_ERROR_ORE;
        HAL_UART_ErrorCallback(&uart);
    }
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *handle, uint8_t *data, uint16_t size)
{
    assert(handle == &uart && size == 1U);
    ++receive_calls;
    HAL_StatusTypeDef result = receive_result;
    receive_result = HAL_OK;
    if (result == HAL_OK) {
        rx_destination = data;
        rx_pending = true;
        handle->ErrorCode = HAL_UART_ERROR_NONE;
    }
    return result;
}

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *handle, const uint8_t *data, uint16_t size)
{
    assert(handle == &uart && size == HOST_UART_WIRE_SIZE);
    ++transmit_calls;
    HAL_StatusTypeDef result = transmit_result;
    transmit_result = HAL_OK;
    if (result == HAL_OK) {
        assert(!tx_pending);
        /* Deliberately retain the pointer, as HAL does, instead of copying. */
        tx_source = data;
        tx_size = size;
        tx_pending = true;
    }
    return result;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *handle)
{
    assert(handle == &uart);
    ++abort_calls;
    rx_pending = false;
    HAL_StatusTypeDef result = abort_result;
    abort_result = HAL_OK;
    return result;
}

static void reset(void)
{
    assert(!tx_pending);
    interrupt_after_unlock = 0U;
    fake_primask = 0U;
    receive_result = HAL_OK;
    transmit_result = HAL_OK;
    abort_result = HAL_OK;
    assert(host_uart_init(&uart));
    assert(host_uart_healthy() && rx_pending);
    assert(host_uart_take_errors() == 0U);
}

static void inject(uint8_t byte)
{
    assert(rx_pending && fake_primask == 0U);
    rx_pending = false;
    *rx_destination = byte;
    HAL_UART_RxCpltCallback(&uart);
}

static void inject_bytes(const uint8_t *data, unsigned length)
{
    for (unsigned i = 0U; i < length; ++i) {
        inject(data[i]);
    }
}

static void complete_tx(void)
{
    assert(tx_pending);
    tx_pending = false;
    HAL_UART_TxCpltCallback(&uart);
}

static void make_wire(const uint8_t frame[64], uint8_t wire[66])
{
    assert(host_uart_try_send(frame) == HAL_OK);
    assert(tx_size == 66U && tx_source[65] == 0U);
    for (unsigned i = 0U; i < 65U; ++i) {
        assert(tx_source[i] != 0U);
    }
    memcpy(wire, tx_source, 66U);
    complete_tx();
}

static void framing_and_streams(void)
{
    uint8_t frame[64] = {0}, wire[66], output[64];
    reset();
    /* Golden COBS vectors: 64 zero bytes and 64 nonzero bytes. */
    make_wire(frame, wire);
    for (unsigned i = 0U; i < 65U; ++i) {
        assert(wire[i] == 1U);
    }
    inject_bytes(wire, 66U);
    assert(host_uart_receive(output) && memcmp(frame, output, 64U) == 0);
    memset(frame, 0xA5, 64U);
    make_wire(frame, wire);
    assert(wire[0] == 65U);
    assert(memcmp(&wire[1], frame, 64U) == 0);
    inject_bytes(wire, 20U);
    assert(!host_uart_receive(output));
    inject_bytes(&wire[20], 46U);
    assert(host_uart_receive(output) && memcmp(frame, output, 64U) == 0);

    /* Exercise every possible payload byte and zero at every payload offset. */
    for (unsigned seed = 0U; seed < 256U; ++seed) {
        for (unsigned i = 0U; i < 64U; ++i) {
            frame[i] = (uint8_t)(seed + i);
        }
        frame[seed % 64U] = 0U;
        make_wire(frame, wire);
        inject_bytes(wire, 66U);
        assert(host_uart_receive(output) && memcmp(frame, output, 64U) == 0);
    }
    inject_bytes(wire, 66U);
    inject_bytes(wire, 66U);
    assert(host_uart_receive(output));
    assert(host_uart_receive(output));
    assert(!host_uart_receive(output));

    /* A poll cannot consume an unlimited stream of empty packets. */
    for (unsigned i = 0U; i < HOST_UART_RX_BUDGET; ++i) {
        inject(0U);
    }
    inject_bytes(wire, 66U);
    assert(!host_uart_receive(output));
    assert(host_uart_receive(output));
    assert(!host_uart_receive(NULL));
}

static void malformed_recovery(void)
{
    uint8_t frame[64] = {3U, 0U, 7U}, wire[66], output[64];
    reset();
    make_wire(frame, wire);
    const uint8_t bad[] = {0U, 0U, 2U, 0U, 255U, 17U, 0U, 1U, 0U};
    inject_bytes(bad, sizeof(bad));
    assert(!host_uart_receive(output));
    /* An overlong packet is dropped through its delimiter, even across polls. */
    for (unsigned i = 0U; i < 180U; ++i) {
        inject(1U);
    }
    inject(0U);
    inject_bytes(wire, 66U);
    assert(!host_uart_receive(output));
    assert(host_uart_receive(output) && memcmp(output, frame, 64U) == 0);
    assert(host_uart_take_errors() == 0U);
}

static void overflow_and_faults(void)
{
    uint8_t frame[64] = {4U, 0U, 9U}, wire[66], output[64];
    reset();
    make_wire(frame, wire);
    inject_bytes(wire, 21U);
    assert(!host_uart_receive(output));
    for (unsigned i = 0U; i < 300U; ++i) {
        inject(7U);
    }
    assert(!host_uart_receive(output));
    assert(host_uart_take_errors() == HOST_UART_RX_OVERFLOW);
    assert(host_uart_take_errors() == 0U && host_uart_healthy());
    inject(0U);
    inject_bytes(wire, 66U);
    assert(host_uart_receive(output) && memcmp(output, frame, 64U) == 0);

    /* HAL may deliver RxCplt for the corrupt byte before its ErrorCallback. */
    inject_bytes(wire, 12U);
    assert(!host_uart_receive(output));
    unsigned before = receive_calls;
    rx_pending = false;
    *rx_destination = 0U;
    uart.ErrorCode = HAL_UART_ERROR_ORE;
    HAL_UART_RxCpltCallback(&uart);
    assert(receive_calls == before && uart.ErrorCode == HAL_UART_ERROR_ORE);
    HAL_UART_ErrorCallback(&uart);
    assert(host_uart_healthy());
    inject(0U);
    inject_bytes(wire, 66U);
    /* Pending error cannot be hidden by a later correctly framed command. */
    assert(!host_uart_receive(output));
    assert(host_uart_take_errors() == HOST_UART_ERROR);
    inject_bytes(wire, 66U);
    assert(host_uart_receive(output));

    /* ISR loss between popping the delimiter and publishing the decoded frame. */
    inject_bytes(wire, 66U);
    interrupt_after_unlock = 66U;
    assert(!host_uart_receive(output));
    assert(interrupt_after_unlock == 0U);
    assert(host_uart_take_errors() == HOST_UART_ERROR);
    inject(0U);
    inject_bytes(wire, 66U);
    assert(host_uart_receive(output));

    receive_result = HAL_BUSY;
    inject(3U);
    assert(!host_uart_healthy() && !host_uart_receive(output));
    assert(host_uart_take_errors() == HOST_UART_REARM_FAILURE);
    assert(host_uart_try_send(frame) == HAL_ERROR);
    reset();
    abort_result = HAL_ERROR;
    uart.ErrorCode = HAL_UART_ERROR_ORE;
    HAL_UART_ErrorCallback(&uart);
    assert(!host_uart_healthy());
    assert(host_uart_take_errors() == (HOST_UART_ERROR | HOST_UART_REARM_FAILURE));
    reset();
}

static void tx_ownership_and_foreign_callbacks(void)
{
    uint8_t frame[64] = {2U, 4U}, different[64] = {8U}, saved[66];
    reset();
    assert(host_uart_try_send(NULL) == HAL_ERROR);
    assert(host_uart_try_send(frame) == HAL_OK);
    memcpy(saved, tx_source, 66U);
    memset(frame, 0xFF, 64U);
    unsigned before = transmit_calls;
    assert(host_uart_try_send(different) == HAL_BUSY);
    assert(transmit_calls == before && memcmp(saved, tx_source, 66U) == 0);
    assert(!host_uart_init(&uart));
    assert(memcmp(saved, tx_source, 66U) == 0);

    UART_HandleTypeDef foreign = { .Instance = LPUART1 };
    before = receive_calls;
    HAL_UART_RxCpltCallback(&foreign);
    HAL_UART_TxCpltCallback(&foreign);
    HAL_UART_ErrorCallback(&foreign);
    HAL_UART_ErrorCallback(NULL);
    assert(receive_calls == before && host_uart_take_errors() == 0U);
    assert(host_uart_try_send(different) == HAL_BUSY);
    /* The exact handle with the wrong peripheral is also rejected. */
    uart.Instance = NULL;
    HAL_UART_TxCpltCallback(&uart);
    HAL_UART_RxCpltCallback(&uart);
    HAL_UART_ErrorCallback(&uart);
    uart.Instance = LPUART1;
    assert(host_uart_try_send(different) == HAL_BUSY);

    /* RX recovery must not release the independently transmitting buffer. */
    uart.ErrorCode = HAL_UART_ERROR_ORE;
    HAL_UART_ErrorCallback(&uart);
    assert(host_uart_take_errors() == HOST_UART_ERROR);
    assert(host_uart_try_send(different) == HAL_BUSY);
    assert(memcmp(saved, tx_source, 66U) == 0);
    complete_tx();
    assert(host_uart_try_send(different) == HAL_OK);
    complete_tx();

    transmit_result = HAL_BUSY;
    assert(host_uart_try_send(frame) == HAL_BUSY);
    assert(host_uart_take_errors() == 0U);
    assert(host_uart_try_send(frame) == HAL_OK);
    complete_tx();
    transmit_result = HAL_ERROR;
    assert(host_uart_try_send(frame) == HAL_ERROR);
    assert(host_uart_take_errors() == HOST_UART_TX_ERROR);
    assert(host_uart_try_send(frame) == HAL_OK);
    complete_tx();
}

static void init_and_irq_masks(void)
{
    reset();
    assert(!host_uart_init(NULL));
    UART_HandleTypeDef invalid = {0};
    assert(!host_uart_init(&invalid));
    invalid.Instance = LPUART1;
    invalid.hdmarx = &invalid;
    assert(!host_uart_init(&invalid));
    invalid.hdmarx = NULL;
    invalid.hdmatx = &invalid;
    assert(!host_uart_init(&invalid));
    assert(host_uart_healthy());
    receive_result = HAL_ERROR;
    assert(!host_uart_init(&uart));
    assert(!host_uart_healthy());
    assert(host_uart_take_errors() == HOST_UART_REARM_FAILURE);
    reset();
    abort_result = HAL_ERROR;
    assert(!host_uart_init(&uart));
    assert(!host_uart_healthy());
    assert(host_uart_take_errors() == HOST_UART_ERROR);
    reset();

    uint8_t frame[64] = {0}, output[64];
    fake_primask = 1U;
    assert(host_uart_init(&uart) && fake_primask == 1U);
    assert(!host_uart_receive(output) && fake_primask == 1U);
    assert(host_uart_take_errors() == 0U && fake_primask == 1U);
    assert(host_uart_try_send(frame) == HAL_OK && fake_primask == 1U);
    fake_primask = 0U;
    complete_tx();
    assert(abort_calls > 0U);
}

int main(void)
{
    framing_and_streams();
    malformed_recovery();
    overflow_and_faults();
    tx_ownership_and_foreign_callbacks();
    init_and_irq_masks();
    puts("UART host: framing, bounds, overflow, error recovery, IRQ races and TX ownership passed");
    return 0;
}

#else
/* Link without any HAL definitions: production/diagnostic builds cannot touch
 * this optional UART path or override the HAL's callbacks. */
int main(void)
{
    uint8_t frame[64] = {0};
    assert(!host_uart_init(NULL));
    assert(!host_uart_healthy());
    assert(!host_uart_receive(frame));
    assert(host_uart_try_send(frame) == HAL_ERROR);
    assert(host_uart_take_errors() == 0U);
    puts("UART host: disabled build has no HAL dependency");
    return 0;
}
#endif
