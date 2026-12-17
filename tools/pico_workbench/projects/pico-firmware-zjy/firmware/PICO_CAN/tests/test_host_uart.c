#include "Communicate/host_uart.h"
#include "Communicate/pico_mcu.h"
#include "usart.h"
#include <assert.h>
#include <string.h>

static DMA_HandleTypeDef rx;
UART_HandleTypeDef huart1 = {.hdmarx = &rx};
static uint8_t *rx_buffer;
static const uint8_t *tx_buffer;
static uint16_t tx_size;
static uint32_t tick, delay_during_copy;
static unsigned aborts, flushes;
static bool fail_start;

uint32_t HAL_GetTick(void) {
  uint32_t result = tick;
  tick += delay_during_copy;
  delay_during_copy = 0;
  return result;
}

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *buffer, uint16_t size) {
  assert(uart == &huart1 && size == HOST_RX_SIZE);
  if (fail_start) return HAL_ERROR;
  rx_buffer = buffer;
  rx.remaining = size;
  rx.interrupts = DMA_IT_TC | DMA_IT_HT | DMA_IT_TE;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *uart) {
  assert(uart == &huart1);
  ++aborts;
  uart->gState = HAL_UART_STATE_READY;
  return HAL_OK;
}

void __HAL_UART_SEND_REQ(UART_HandleTypeDef *uart, unsigned request) {
  assert(uart == &huart1 && request == UART_RXDATA_FLUSH_REQUEST);
  ++flushes;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart, const uint8_t *buffer, uint16_t size) {
  assert(uart == &huart1 && uart->gState == HAL_UART_STATE_READY);
  uart->gState = HAL_UART_STATE_BUSY_TX;
  tx_buffer = buffer;
  tx_size = size;
  return HAL_OK;
}

static void receive(unsigned count, unsigned first) {
  for (unsigned i = 0; i < count; ++i) {
    rx_buffer[HOST_RX_SIZE - rx.remaining] = (uint8_t)(first + i);
    if (--rx.remaining == 0) rx.remaining = HOST_RX_SIZE;
  }
}

int main(void) {
  uint8_t data[HOST_RX_SIZE];
  unsigned count;
  uint32_t arrival;
  tick = UINT32_MAX - 3;
  assert(HostUart_Start() && rx.interrupts == DMA_IT_TE);
  for (unsigned offset = 0; offset < 2 * HOST_RX_SIZE; offset += 77) {
    receive(77, offset);
    ++tick;
    assert(HostUart_Read(data, &count, &arrival) && count == 77 && arrival == tick - 1);
    for (unsigned i = 0; i < count; ++i) assert(data[i] == (uint8_t)(offset + i));
    assert(HostUart_Read(data, &count, &arrival) && count == 0);
  }

  /* A full unobserved wrap has exactly the same NDTR as no traffic. */
  receive(HOST_RX_SIZE, 64);
  tick += 12;
  assert(!HostUart_Read(data, &count, &arrival) && count == 0);
  receive(1, 30);
  assert(HostUart_Read(data, &count, &arrival) && count == 1 && data[0] == 30);
  receive(3, 40);
  delay_during_copy = 10;
  assert(!HostUart_Read(data, &count, &arrival) && count == 0);

  uint8_t frame[] = {1, 3, 5};
  assert(HostUart_Write(frame, sizeof(frame)) && tx_size == sizeof(frame));
  assert(tx_buffer != frame && !memcmp(tx_buffer, frame, sizeof(frame)));
  frame[0] = 9;
  assert(!HostUart_Write(frame, sizeof(frame)) && tx_buffer[0] == 1);
  huart1.gState = HAL_UART_STATE_READY;
  assert(!HostUart_Write(frame, PICO_MCU_TX_MAX + 1));

  receive(4, 56);
  HostUart_OnError();
  assert(!HostUart_Write(frame, sizeof(frame)));
  fail_start = true;
  assert(!HostUart_Read(data, &count, &arrival) && count == 0);
  fail_start = false;
  assert(!HostUart_Read(data, &count, &arrival) && count == 0);
  assert(aborts == 2 && flushes == 2 && rx.interrupts == DMA_IT_TE);
  assert(HostUart_Read(data, &count, &arrival) && count == 0);
  receive(1, 91);
  assert(HostUart_Read(data, &count, &arrival) && count == 1 && data[0] == 91);
  assert(HostUart_Write(frame, sizeof(frame)) && tx_buffer[0] == 9);
  return 0;
}
