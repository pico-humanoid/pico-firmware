#include "Communicate/can_activity.h"
#include "main.h"

/* TIM7_UP triggers a word read of FDCAN2_PSR, not a transfer to TIM7.
 * 160 MHz / 3989 = 40110.3 samples/s, drifting across bit and task phases.
 * DMA1 channels 1/2 remain reserved for USART1. No sampling interrupts. */
enum {
  TIMER_DIVISOR = 3989,
  RING = 256,
  MAX_SERVICE_US = 5000,
  BLOCK = 401,   /* Samples per ~10 ms block. */
  HISTORY = 100  /* Complete blocks in the rolling peak. */
};
_Static_assert((RING & (RING - 1U)) == 0, "DMA ring must be a power of two");
_Static_assert(MAX_SERVICE_US * 160U < RING * TIMER_DIVISOR,
               "Service deadline must precede DMA wrap at 160 MHz");
static volatile uint32_t samples[RING];
static uint32_t read_idx, last_us;
static CanActivityReport report;
static uint16_t history[HISTORY], blocks, cursor, count, busy;

static void clear_peak(void) {
  blocks = cursor = count = busy = 0;
  report.peak_permille = UINT16_MAX;
}

void CanActivity_Start(void) {
  __HAL_RCC_TIM7_CLK_ENABLE();
  __HAL_RCC_TIM7_FORCE_RESET();
  __HAL_RCC_TIM7_RELEASE_RESET();
  TIM7->PSC = 0;
  TIM7->ARR = TIMER_DIVISOR - 1U;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  DMA1_Channel3->CCR = 0;
  DMA1->IFCR = DMA_IFCR_CGIF3;
  DMAMUX1_Channel2->CCR = DMA_REQUEST_TIM7_UP;
  DMA1_Channel3->CPAR = (uint32_t)(uintptr_t)&FDCAN2->PSR;
  DMA1_Channel3->CMAR = (uint32_t)(uintptr_t)samples;
  DMA1_Channel3->CNDTR = RING;
  read_idx = 0;
  report = (CanActivityReport){0};
  clear_peak();
  last_us = TIM2->CNT;
  __DMB();
  DMA1_Channel3->CCR = DMA_CCR_PSIZE_1 | DMA_CCR_MSIZE_1 | DMA_CCR_MINC |
                       DMA_CCR_CIRC | DMA_CCR_EN;
  TIM7->DIER = TIM_DIER_UDE;
  TIM7->CR1 = TIM_CR1_URS | TIM_CR1_CEN;
}

static void consume(uint32_t psr) {
  /* PSR reads acknowledge LEC. Preserve the last observed classical error. */
  uint32_t lec = psr & FDCAN_PSR_LEC;
  if (lec && lec < 7) report.last_lec = (uint8_t)lec;
  uint32_t act = (psr & FDCAN_PSR_ACT) >> FDCAN_PSR_ACT_Pos;
  if (!act || (psr & FDCAN_PSR_BO)) {
    ++report.invalid;
    clear_peak();
    return;
  }
  if (act == 1) ++report.idle;
  else if (act == 2) ++report.rx;
  else ++report.tx;
  busy += act != 1;
  if (++count != BLOCK) return;
  /* Max over the last 100 non-overlapping ~10 ms blocks, including idle. */
  history[cursor] = busy;
  if (++cursor == HISTORY) cursor = 0;
  if (blocks < HISTORY) ++blocks;
  uint32_t peak = 0;
  for (unsigned i = 0; i < blocks; ++i)
    if (history[i] > peak) peak = history[i];
  report.peak_permille = (uint16_t)((1000U * peak + BLOCK / 2) / BLOCK);
  count = busy = 0;
}

void CanActivity_Service(CanActivityReport *out) {
  /* RobotComm is the sole reader of ECR. Reading it clears CEL. */
  uint32_t ecr = FDCAN2->ECR;
  report.tec = (uint8_t)(ecr & FDCAN_ECR_TEC);
  report.rec = (uint8_t)((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
  uint32_t errors = (ecr & FDCAN_ECR_CEL) >> FDCAN_ECR_CEL_Pos;
  report.errors += errors;
  if (errors == 255) report.flags |= ACTIVITY_CEL_SATURATED;

  uint32_t now = TIM2->CNT;
  uint32_t elapsed = now - last_us;
  last_us = now;
  uint32_t end = (RING - DMA1_Channel3->CNDTR) & (RING - 1U);
  __DMB();
  /* Leave margin before the 6.38 ms wrap. Never use stale data as idle. */
  if ((DMA1->ISR & DMA_ISR_TEIF3) || !(DMA1_Channel3->CCR & DMA_CCR_EN)) {
    report.flags |= ACTIVITY_DMA_FAULT;
    clear_peak();
  } else if (elapsed > MAX_SERVICE_US || (elapsed >= 100 && end == read_idx)) {
    ++report.gaps;
    read_idx = end;
    clear_peak();
  } else {
    while (read_idx != end) {
      consume(samples[read_idx]);
      read_idx = (read_idx + 1U) & (RING - 1U);
    }
  }
  *out = report;
}
