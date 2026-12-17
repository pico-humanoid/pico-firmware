#ifndef TEST_HOST_USART_H
#define TEST_HOST_USART_H

#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { unsigned remaining, interrupts; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx; unsigned gState; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart1;
enum { DMA_IT_TC = 2, DMA_IT_HT = 4, DMA_IT_TE = 8 };
enum { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX, UART_RXDATA_FLUSH_REQUEST };
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
#define __HAL_DMA_DISABLE_IT(dma, mask) ((dma)->interrupts &= ~(mask))
#define __DMB() ((void)0)
void __HAL_UART_SEND_REQ(UART_HandleTypeDef *uart, unsigned request);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buffer, uint16_t size);
HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *uart);
#endif
