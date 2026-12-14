#ifndef ROBOT_HOST_UART_H
#define ROBOT_HOST_UART_H
#include <stdbool.h>
#include <stdint.h>
#define HOST_RX_SIZE 1024U
bool HostUart_Start(void);
/* Single HostComm consumer. On false discard parser state and queued commands. */
bool HostUart_Read(uint8_t output[HOST_RX_SIZE], unsigned *count, uint32_t *arrival_ms);
bool HostUart_Write(const uint8_t *frame, uint16_t size);
/* HAL UART/DMA error callback, ISR context. */
void HostUart_OnError(void);
#endif
