#include "Communicate/robot_uart.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
UART_HandleTypeDef hlpuart1;
static uint8_t *receive;
static uint32_t now;
static unsigned sent, aborts;
static bool fail, threshold_set, fifo_enabled;
HAL_StatusTypeDef HAL_UARTEx_SetRxFifoThreshold(UART_HandleTypeDef *h, uint32_t threshold) {
  assert(h == &hlpuart1 && threshold == UART_RXFIFO_THRESHOLD_1_2);
  threshold_set = true;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UARTEx_EnableFifoMode(UART_HandleTypeDef *h) {
  assert(h == &hlpuart1 && threshold_set);
  fifo_enabled = !fail;
  return fail ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_GetTick(void) { return now; }
void HAL_NVIC_SetPriority(int i, int p, int s) {
  (void)i;
  assert(p == 5 && s == 0);
}
void HAL_NVIC_EnableIRQ(int i) { (void)i; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p,
                                      uint16_t n) {
  assert(h == &hlpuart1 && n == 1);
  assert(fifo_enabled);
  h->ErrorCode = HAL_UART_ERROR_NONE;
  receive = p;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) {
  (void)h;
  aborts++;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *p,
                                    uint16_t n, uint32_t t) {
  assert(h == &hlpuart1 && n == 16 && p[0] == 'R' && t == 25);
  sent++;
  return fail ? HAL_ERROR : HAL_OK;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);
int main(void) {
  fail = true;
  assert(!RobotUart_Start() && !receive);
  fail = false;
  assert(RobotUart_Start() && fifo_enabled);
  uint8_t byte;
  uint32_t age;
  *receive = 42;
  const uint32_t loop_start = 98;
  now = loop_start + 1;
  assert(loop_start - now > 50U); /* Previous false timeout. */
  HAL_UART_RxCpltCallback(&hlpuart1);
  assert(RobotUart_ReadWithAge(&byte, &age) && byte == 42 && age == 0);
  now = UINT32_MAX - 10;
  HAL_UART_RxCpltCallback(&hlpuart1);
  HAL_UART_RxCpltCallback(&hlpuart1);
  now += 50;
  assert(RobotUart_ReadWithAge(&byte, &age) && age == 50);
  now++;
  assert(RobotUart_ReadWithAge(&byte, &age) && age == 51);
  assert(!RobotUart_ReadWithAge(&byte, &age));
  for (unsigned i = 0; i < 520; i++) {
    *receive = (uint8_t)i;
    HAL_UART_RxCpltCallback(&hlpuart1);
  }
  assert(RobotUart_TakeFault() == R14_RX_OVERFLOW && !RobotUart_ReadWithAge(&byte, &age));
  assert(!RobotUart_TakeFault());
  HAL_UART_ErrorCallback(&hlpuart1);
  assert(RobotUart_TakeFault() == R14_RX_ERROR && aborts == 2);
  /* RXNE and an error may be reported in the same IRQ. */
  hlpuart1.ErrorCode = HAL_UART_ERROR_ORE | HAL_UART_ERROR_FE;
  HAL_UART_RxCpltCallback(&hlpuart1);
  assert(!RobotUart_ReadWithAge(&byte, &age));
  HAL_UART_ErrorCallback(&hlpuart1);
  assert(RobotUart_TakeFault() == (R14_RX_ERROR | R14_RX_OVERRUN | R14_RX_FRAME));
  assert(!RobotUart_ReadWithAge(&byte, &age));
  hlpuart1.ErrorCode = HAL_UART_ERROR_NE;
  HAL_UART_ErrorCallback(&hlpuart1);
  assert(RobotUart_TakeFault() == (R14_RX_ERROR | R14_RX_NOISE));
  for (unsigned i = 0; i < 17; i++) {
    *receive = (uint8_t)i;
    HAL_UART_RxCpltCallback(&hlpuart1);
  }
  for (unsigned i = 0; i < 17; i++)
    assert(RobotUart_ReadWithAge(&byte, &age) && byte == i);
  assert(!RobotUart_TakeFault());
  uint8_t p[16] = {'R', '4', 1, R14_NODE};
  for (unsigned i = 0; i < 10; i++)
    assert(RobotUart_Write(NULL, p, 16));
  assert(!RobotUart_Write(NULL, p, 16));
  p[3] = R14_ACK;
  for (unsigned i = 0; i < 5; i++)
    assert(RobotUart_Write(NULL, p, 16));
  assert(!RobotUart_Write(NULL, p, 16));
  for (unsigned i = 0; i < 16; i++)
    RobotUart_Transmit();
  assert(sent == 15);
  assert(RobotUart_Write(NULL, p, 16));
  fail = true;
  RobotUart_Transmit();
  assert(RobotUart_TakeFault() == R14_TX_ERROR);
  puts("Robot14 UART ring timestamps/overflow/RX repair/TX reserve/error "
       "passed");
  return 0;
}
