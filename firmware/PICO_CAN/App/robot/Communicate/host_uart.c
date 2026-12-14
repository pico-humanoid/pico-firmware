#include "Communicate/host_uart.h"
#include "Communicate/pico_mcu.h"
#include "usart.h"
#include <string.h>

/* At 921600 8N1 the RX ring holds 11.1 ms at line rate. */
#define HOST_RX_GAP_MS 10U
static uint8_t dma_rx[HOST_RX_SIZE], dma_tx[PICO_MCU_TX_MAX];
static unsigned tail;
static uint32_t last_poll_ms;
static volatile bool broken;

void HostUart_OnError(void) { broken = true; }

bool HostUart_Start(void) {
  broken = false;
  tail = 0;
  last_poll_ms = HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart1, dma_rx, sizeof(dma_rx)) != HAL_OK) {
    broken = true;
    return false;
  }
  /* Poll NDTR once per tick. Keep transfer-error and USART interrupts enabled. */
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT | DMA_IT_TC);
  return true;
}

static unsigned rx_head(void) {
  return (HOST_RX_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx)) % HOST_RX_SIZE;
}

bool HostUart_Read(uint8_t output[HOST_RX_SIZE], unsigned *count, uint32_t *arrival_ms) {
  *count = 0;
  if (broken) {
    (void)HAL_UART_Abort(&huart1);
    __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
    (void)HostUart_Start();
    return false;
  }
  uint32_t now = HAL_GetTick();
  unsigned head = rx_head();
  __DMB();
  *arrival_ms = last_poll_ms; /* Oldest possible arrival, including partial frames. */
  last_poll_ms = now;
  if (now - *arrival_ms >= HOST_RX_GAP_MS) {
    tail = head;
    return false; /* NDTR alone cannot distinguish full wraps. */
  }
  unsigned size = (head + HOST_RX_SIZE - tail) % HOST_RX_SIZE;
  unsigned first = size < HOST_RX_SIZE - tail ? size : HOST_RX_SIZE - tail;
  memcpy(output, dma_rx + tail, first);
  memcpy(output + first, dma_rx, size - first);
  __DMB();
  tail = head;
  if (broken || HAL_GetTick() - *arrival_ms >= HOST_RX_GAP_MS) {
    tail = rx_head();
    return false;
  }
  *count = size;
  return true;
}

bool HostUart_Write(const uint8_t *frame, uint16_t size) {
  if (broken || size > sizeof(dma_tx) || huart1.gState != HAL_UART_STATE_READY) return false;
  memcpy(dma_tx, frame, size);
  return HAL_UART_Transmit_DMA(&huart1, dma_tx, size) == HAL_OK;
}
