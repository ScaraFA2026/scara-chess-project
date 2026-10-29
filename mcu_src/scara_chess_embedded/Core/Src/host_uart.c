#include "host_uart.h"
#include "app_build.h"
#include <stddef.h>

#if APP_ARM_TEST && APP_HOST_UART

#define RX_CAPACITY 256U
#define ENCODED_CAPACITY (HOST_UART_WIRE_SIZE - 1U)

static UART_HandleTypeDef *port;
static uint8_t rx_byte;
static uint8_t rx_ring[RX_CAPACITY];
static volatile uint16_t rx_head, rx_tail;
static volatile uint32_t rx_epoch, errors;
static volatile bool rx_running, rx_discard, tx_busy;
static uint8_t tx_wire[HOST_UART_WIRE_SIZE];
/* Parser state is foreground-owned; epoch invalidates it after ISR loss. */
static uint32_t parser_epoch;
static uint8_t encoded[ENCODED_CAPACITY];
static uint16_t encoded_size;
static bool parser_discard;

static bool owns(const UART_HandleTypeDef *uart)
{
    return uart != NULL && uart == port && uart->Instance == LPUART1;
}

static void invalidate_rx(uint32_t reason)
{
    errors |= reason;
    rx_head = 0U;
    rx_tail = 0U;
    ++rx_epoch;
    rx_discard = true;
}

static void start_rx(void)
{
    rx_running = HAL_UART_Receive_IT(port, &rx_byte, 1U) == HAL_OK;
    if (!rx_running) {
        invalidate_rx(HOST_UART_REARM_FAILURE);
    }
}

bool host_uart_init(UART_HandleTypeDef *uart)
{
    if (uart == NULL || uart->Instance != LPUART1 ||
        uart->hdmarx != NULL || uart->hdmatx != NULL) {
        return false;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (tx_busy) {
        __set_PRIMASK(mask);
        return false;
    }
    if (port != NULL && HAL_UART_AbortReceive(port) != HAL_OK) {
        invalidate_rx(HOST_UART_ERROR);
        rx_running = false;
        __set_PRIMASK(mask);
        return false;
    }
    port = uart;
    rx_head = 0U;
    rx_tail = 0U;
    rx_epoch = 0U;
    errors = 0U;
    rx_discard = false;
    parser_epoch = 0U;
    encoded_size = 0U;
    parser_discard = false;
    start_rx();
    bool ready = rx_running;
    __set_PRIMASK(mask);
    return ready;
}

static bool decode(uint8_t frame[HOST_UART_FRAME_SIZE])
{
    uint16_t read = 0U, write = 0U;
    while (read < encoded_size) {
        uint8_t code = encoded[read++];
        if (code == 0U || (uint16_t)(read + code - 1U) > encoded_size) {
            return false;
        }
        for (uint16_t i = 1U; i < code; ++i) {
            if (write >= HOST_UART_FRAME_SIZE) {
                return false;
            }
            frame[write++] = encoded[read++];
        }
        if (code != 255U && read < encoded_size) {
            if (write >= HOST_UART_FRAME_SIZE) {
                return false;
            }
            frame[write++] = 0U;
        }
    }
    return write == HOST_UART_FRAME_SIZE;
}

bool host_uart_receive(uint8_t frame[HOST_UART_FRAME_SIZE])
{
    if (frame == NULL) {
        return false;
    }
    for (uint16_t count = 0U; count < HOST_UART_RX_BUDGET; ++count) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        uint32_t epoch = rx_epoch;
        if (rx_tail == rx_head) {
            __set_PRIMASK(mask);
            return false;
        }
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % RX_CAPACITY);
        __set_PRIMASK(mask);
        if (parser_epoch != epoch) {
            encoded_size = 0U;
            parser_discard = false;
            parser_epoch = epoch;
        }
        if (byte == 0U) {
            bool valid = !parser_discard && encoded_size != 0U && decode(frame);
            encoded_size = 0U;
            parser_discard = false;
            /* Loss may interrupt decoding: never publish a pre-loss packet.
             * Pending fault events are handled by the runtime before dispatch. */
            mask = __get_PRIMASK();
            __disable_irq();
            valid = valid && epoch == rx_epoch && errors == 0U && rx_running;
            __set_PRIMASK(mask);
            if (valid) {
                return true;
            }
        } else if (!parser_discard) {
            if (encoded_size == ENCODED_CAPACITY) {
                encoded_size = 0U;
                parser_discard = true;
            } else {
                encoded[encoded_size++] = byte;
            }
        }
    }
    return false;
}

HAL_StatusTypeDef host_uart_try_send(const uint8_t frame[HOST_UART_FRAME_SIZE])
{
    if (frame == NULL) {
        return HAL_ERROR;
    }
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (port == NULL || !rx_running) {
        __set_PRIMASK(mask);
        return HAL_ERROR;
    }
    if (tx_busy) {
        __set_PRIMASK(mask);
        return HAL_BUSY;
    }
    /* Claim the buffer before interrupts resume; only foreground writes it. */
    tx_busy = true;
    __set_PRIMASK(mask);

    uint16_t code_index = 0U, write = 1U;
    uint8_t code = 1U;
    for (uint16_t read = 0U; read < HOST_UART_FRAME_SIZE; ++read) {
        if (frame[read] == 0U) {
            tx_wire[code_index] = code;
            code_index = write++;
            code = 1U;
        } else {
            tx_wire[write++] = frame[read];
            ++code;
        }
    }
    tx_wire[code_index] = code;
    tx_wire[write++] = 0U;

    mask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef result = HAL_UART_Transmit_IT(port, tx_wire, write);
    if (result != HAL_OK) {
        tx_busy = false;
        if (result != HAL_BUSY) {
            errors |= HOST_UART_TX_ERROR;
        }
    }
    __set_PRIMASK(mask);
    return result;
}

uint32_t host_uart_take_errors(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t result = errors;
    errors = 0U;
    __set_PRIMASK(mask);
    return result;
}

bool host_uart_healthy(void)
{
    return port != NULL && rx_running;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (!owns(uart)) {
        return;
    }
    rx_running = false;
    /* HAL may call RxCplt before ErrorCallback for the same corrupt byte.
     * Rearming here would clear ErrorCode and hide an overrun from HAL. */
    if (uart->ErrorCode != HAL_UART_ERROR_NONE) {
        return;
    }
    if (rx_discard) {
        if (rx_byte == 0U) {
            rx_discard = false;
        }
    } else {
        uint16_t next = (uint16_t)((rx_head + 1U) % RX_CAPACITY);
        if (next == rx_tail) {
            invalidate_rx(HOST_UART_RX_OVERFLOW);
            rx_discard = rx_byte != 0U;
        } else {
            rx_ring[rx_head] = rx_byte;
            rx_head = next;
        }
    }
    start_rx();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (owns(uart)) {
        tx_busy = false;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (!owns(uart)) {
        return;
    }
    invalidate_rx(HOST_UART_ERROR);
    rx_running = false;
    /* For this interrupt-only port AbortReceive is a bounded register reset,
     * clears error flags and flushes the bad byte; it never enters DMA waits.
     * RX errors do not release an independently active TX buffer. */
    if (HAL_UART_AbortReceive(uart) == HAL_OK) {
        start_rx();
    } else {
        errors |= HOST_UART_REARM_FAILURE;
    }
}

#else

bool host_uart_init(UART_HandleTypeDef *uart) { (void)uart; return false; }
bool host_uart_receive(uint8_t frame[HOST_UART_FRAME_SIZE]) { (void)frame; return false; }
HAL_StatusTypeDef host_uart_try_send(const uint8_t frame[HOST_UART_FRAME_SIZE])
{ (void)frame; return HAL_ERROR; }
uint32_t host_uart_take_errors(void) { return 0U; }
bool host_uart_healthy(void) { return false; }

#endif
