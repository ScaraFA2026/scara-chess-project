#ifndef HOST_UART_H
#define HOST_UART_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32g4xx_hal.h"

/* ARM-test transport only. A COBS packet contains exactly one existing host
 * protocol frame, including its CRC; the wire terminator is zero. */
#define HOST_UART_FRAME_SIZE 64U
#define HOST_UART_WIRE_SIZE 66U
#define HOST_UART_RX_BUDGET 128U

#define HOST_UART_RX_OVERFLOW (1UL << 0)
#define HOST_UART_ERROR (1UL << 1)
#define HOST_UART_REARM_FAILURE (1UL << 2)
#define HOST_UART_TX_ERROR (1UL << 3)

/* Foreground only. Use the initialized board_uart_handle() (115200, 8N1).
 * DMA handles are rejected: recovery must never wait inside an interrupt.
 * Reinitialization while a transmission is pending is rejected. */
bool host_uart_init(UART_HandleTypeDef *uart);
/* At most RX_BUDGET bytes and one decoded frame per call. CRC/authentication
 * remain the host protocol's responsibility. Errors discard partial packets. */
bool host_uart_receive(uint8_t frame[HOST_UART_FRAME_SIZE]);
/* HAL_OK transfers ownership of an internal copy until TxCpltCallback.
 * HAL_BUSY preserves both the pending copy and the caller's frame. */
HAL_StatusTypeDef host_uart_try_send(const uint8_t frame[HOST_UART_FRAME_SIZE]);
/* Events remain latched until taken, even when UART reception has recovered.
 * The caller must fail armed motion on any event before accepting commands. */
uint32_t host_uart_take_errors(void);
/* Reports receiver availability, not cable presence or a live host lease. */
bool host_uart_healthy(void);

#endif
