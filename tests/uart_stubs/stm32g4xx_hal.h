#ifndef UART_TEST_HAL_H
#define UART_TEST_HAL_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { uint32_t unused; } USART_TypeDef;
typedef struct {
    USART_TypeDef *Instance;
    void *hdmarx;
    void *hdmatx;
    uint32_t ErrorCode;
} UART_HandleTypeDef;
extern USART_TypeDef fake_lpuart;
extern uint32_t fake_primask;
#define LPUART1 (&fake_lpuart)
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_ORE 8U
#define __get_PRIMASK() (fake_primask)
#define __disable_irq() ((void)(fake_primask = 1U))
#define __set_PRIMASK(p) test_restore_primask(p)
void test_restore_primask(uint32_t mask);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *, uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *, const uint8_t *, uint16_t);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *);
#endif
