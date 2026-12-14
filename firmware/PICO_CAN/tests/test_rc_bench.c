#include "rc_bench.h"
#include "Peripheral/rc_capture.h"
#include "usart.h"
#include <assert.h>
#include <string.h>

UART_HandleTypeDef hlpuart1;
static uint32_t now;
static RcPulse p;
static unsigned led;
static char line[160];
uint32_t HAL_GetTick(void) { return now; }
void RcCapture_Start(void) { p = (RcPulse){0}; }
RcPulse RcCapture_Read(void) { return p; }
void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned value) {
  assert(port == GPIOA && pin == GPIO_PIN_5);
  led = value;
}
int HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t len, uint32_t timeout) {
  assert(uart == &hlpuart1 && timeout && len < sizeof line);
  memcpy(line, data, len);
  line[len] = 0;
  return 0;
}
static void feed(unsigned width, unsigned frames) {
  while (frames--) {
    now += 20;
    p = (RcPulse){p.sequence + 1, now, width, 20000};
    RcBench_Step();
  }
}
int main(void) {
  RcBench_Init();
  RcBench_Step();
  assert(!led && strstr(line,"NO_SIGNAL"));
  feed(1250, 3);
  assert(!led && strstr(line,"INVALID_PWM"));
  feed(1000, 4);
  assert(!led && strstr(line,"WAIT_LOW"));
  feed(2030, 2);
  assert(!led);
  feed(2030, 1);
  assert(led && strstr(line,"ZERO_TORQUE"));
  feed(1500, 3);
  assert(led && strstr(line,"DAMPING"));
  feed(1000, 3);
  assert(led && strstr(line,"DEBUG_RESERVED"));
  feed(1500, 3);
  assert(strstr(line,"DAMPING"));
  feed(2030, 3);
  assert(strstr(line,"ZERO_TORQUE"));
  now += 100;
  RcBench_Step();
  assert(!led && strstr(line,"FAULT_LOCKED"));
  feed(2030, 15);
  assert(!led && strstr(line,"FAULT_LOCKED"));
  RcBench_Init();
  feed(2030, 3);
  assert(led && strstr(line,"ZERO_TORQUE"));
}
