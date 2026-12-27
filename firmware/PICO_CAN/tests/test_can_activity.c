#include <assert.h>
/* Drive the real DMA ring in memory, with no test entry points in firmware. */
#include "Communicate/can_activity.c"

static CanActivityReport result;
static void feed(unsigned n, uint32_t word) {
  while (n) {
    unsigned batch = n > 40 ? 40 : n;
    for (unsigned i = 0; i < batch; ++i) {
      samples[RING - channel.CNDTR] = word;
      if (!--channel.CNDTR) channel.CNDTR = RING;
    }
    tim2.CNT += batch * 25;
    CanActivity_Service(&result);
    can.ECR = 0;
    n -= batch;
  }
}

int main(void) {
  tim2.CNT = UINT32_MAX - 100;
  CanActivity_Start();
  assert(tim7.ARR == 3988 && tim7.DIER == TIM_DIER_UDE && mux.CCR == 9);
  assert(channel.CNDTR == 256);
  assert(channel.CCR == (DMA_CCR_PSIZE_1 | DMA_CCR_MSIZE_1 | DMA_CCR_MINC |
                         DMA_CCR_CIRC | DMA_CCR_EN));
  assert(channel.CPAR == (uint32_t)(uintptr_t)&can.PSR);
  feed(201, 1 << 3);
  feed(99, 2 << 3);
  feed(100, 3 << 3);
  assert(result.peak_permille == UINT16_MAX && result.gaps == 0);
  can.ECR = 0x03ff05;
  feed(1, (2 << 3) | 4);
  assert(result.idle == 201 && result.rx == 100 && result.tx == 100);
  assert(result.peak_permille == 499 && result.tec == 5 && result.rec == 127);
  assert(result.errors == 3 && result.last_lec == 4 && !result.flags);
  feed(401, 3 << 3);
  feed(401 * 99, (1 << 3) | 7);
  assert(result.peak_permille == 1000 && result.last_lec == 4 && !result.gaps);
  feed(401, 1 << 3);
  assert(result.peak_permille == 0);
  feed(1, 0);
  feed(1, FDCAN_PSR_BO | (1 << 3));
  assert(result.invalid == 2 && result.peak_permille == UINT16_MAX);
  uint32_t before = result.idle;
  tim2.CNT += 6500;
  feed(4, 1 << 3);
  assert(result.gaps == 1 && result.idle == before);
  can.ECR = 0xff0000;
  feed(401, 1 << 3);
  assert(result.flags == ACTIVITY_CEL_SATURATED && result.errors == 258);
  assert(result.peak_permille == 0 && result.idle == before + 401);
  tim2.CNT += 1000; /* No progress despite a full service interval. */
  CanActivity_Service(&result);
  assert(result.gaps == 2 && result.peak_permille == UINT16_MAX);
  dma.ISR = DMA_ISR_TEIF3;
  feed(1, 2 << 3);
  assert((result.flags & ACTIVITY_DMA_FAULT) && result.peak_permille == UINT16_MAX);
  return 0;
}
