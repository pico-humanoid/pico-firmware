#include "rc_bench.h"
#include "Peripheral/rc_capture.h"
#include "usart.h"
#include <assert.h>
#include <string.h>

UART_HandleTypeDef hlpuart1;
static uint32_t now;
static RcPulse p;
static unsigned led, green, red, buzzer, chirps;
static char line[160];
uint32_t HAL_GetTick(void) { return now; }
void RcCapture_Start(void) { p = (RcPulse){0}; }
RcPulse RcCapture_Read(void) { return p; }
void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned value) {
  if (port == GPIOA && pin == GPIO_PIN_5) led = value;
  else if (port == GPIOB && pin == GPIO_PIN_0) {
    if (value && !buzzer) ++chirps;
    buzzer = value;
  } else if (port == GPIOB && pin == GPIO_PIN_1) green = value;
  else if (port == GPIOB && pin == GPIO_PIN_2) red = value;
  else assert(0);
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
static void check_mode(unsigned width, const char *name, unsigned expected) {
  chirps = 0;
  feed(width, 2);
  assert(!buzzer);
  feed(width, 1);
  assert(led && green && !red && buzzer && strstr(line, name));
  feed(width, 110); /* More than a full LED group in all three modes. */
  assert(!buzzer && chirps == expected);
}
int main(void) {
  RcBench_Init();
  RcBench_Step();
  assert(!led && !green && red && strstr(line,"NO_SIGNAL"));
  feed(1250, 3);
  assert(!led && !green && red && strstr(line,"INVALID_PWM"));
  feed(1000, 4);
  assert(!led && !green && red && strstr(line,"WAIT_LOW"));
  assert(!buzzer && !chirps);
  check_mode(2030, "ZERO_TORQUE", 1);
  check_mode(1500, "DAMPING", 2);
  check_mode(1000, "DEBUG_RESERVED", 3);
  check_mode(1500, "DAMPING", 2);
  check_mode(2030, "ZERO_TORQUE", 1);
  now += 100;
  RcBench_Step();
  assert(!led && !green && red && buzzer && strstr(line,"FAULT_LOCKED"));
  feed(2030, 15);
  assert(!led && strstr(line,"FAULT_LOCKED"));
  RcBench_Init();
  feed(2030, 3);
  assert(led && buzzer && strstr(line,"ZERO_TORQUE"));
}
