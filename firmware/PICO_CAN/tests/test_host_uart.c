#include "Application/feedback_clock.h"
#include "Application/robot_app.h"
#include "Communicate/host_uart.h"
#include "Communicate/pico_mcu.h"
#include "usart.h"
#include "cmsis_os2.h"
#include <setjmp.h>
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

/* Run the real HostComm task, encoder and DMA transport with simulated
   1 ms wakes. The publication clock also crosses uint32_t wrap. */
static jmp_buf done;
static FeedbackClock publish;
static uint32_t start, frames, polls, last_tx;
static unsigned axes;
void Robot_HostTransportFault(void) { assert(false); }
void Robot_SubmitHostBatch(const RobotHostBatch *batch) {
  (void)batch;
  assert(false);
}
bool Robot_ReadSnapshot(RobotSnapshot *s, uint32_t *sequence) {
  assert(sequence && tick - start == ++polls);
  if (!FeedbackClock_Due(&publish, tick)) return false;
  assert(!FeedbackClock_Due(&publish, tick));
  assert(*sequence == (polls * 300U / 1000U) - 1U);
  ++*sequence;
  s->network.fsm.required = (1U << axes) - 1U;
  for (unsigned i = 0; i < axes; ++i) {
    s->network.motors[i].feedback_seen = true;
    s->network.motors[i].feedback_ms = tick;
  }
  return true;
}

void osDelay(uint32_t ticks) {
  assert(ticks == 1);
  if (tx_size) {
    assert(tx_size == 37U + axes * 8U);
    assert((((unsigned)tx_buffer[1] << 8) | tx_buffer[2]) == (0x8000U | frames));
    uint32_t gap = tick - last_tx;
    if (polls == 1007) assert(gap == 7); /* DMA busy at tick 1004. */
    else assert(gap == 3 || gap == 4);
    last_tx = tick;
    ++frames;
    tx_size = 0;
  }
  assert(frames == polls * 300U / 1000U - (polls >= 1004));
  if (polls == 1010) longjmp(done, 1);
  ++tick;
  huart1.gState = polls == 1003 ? HAL_UART_STATE_BUSY_TX : HAL_UART_STATE_READY;
}
static void host_feedback(unsigned motors) {
  axes = motors;
  start = last_tx = UINT32_MAX - 500U;
  tick = start + 1U;
  frames = polls = tx_size = 0;
  huart1.gState = HAL_UART_STATE_READY;
  publish = (FeedbackClock){.last_ms = start};
  if (setjmp(done) == 0) RobotHost_Task(NULL);
  assert(frames == 302);
  /* When several publications are missed, publish only one fresh sample. */
  tick += 1010;
  assert(FeedbackClock_Due(&publish, tick) && !FeedbackClock_Due(&publish, tick));
  assert(!FeedbackClock_Due(&publish, tick + 3) && FeedbackClock_Due(&publish, tick + 4));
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
  host_feedback(7);
  host_feedback(14);
  return 0;
}
