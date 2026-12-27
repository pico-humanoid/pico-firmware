/* TIM2 CH1/2 capture the receiver. RobotComm uses CH3 as an internal
 * compare on this same free-running 1 MHz counter, with no GPIO output. */
#include "Peripheral/rc_capture.h"
#include "main.h"
#if defined(RC_CH5_PA0) && !defined(RC_CH5_PA1)
#define PIN GPIO_PIN_0
#define CCR CCR1
#define CAP TIM_SR_CC1IF
#define LOST TIM_SR_CC1OF
#define IRQ_ENABLE TIM_DIER_CC1IE
#define EDGES (TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP)
#elif defined(RC_CH5_PA1) && !defined(RC_CH5_PA0)
#define PIN GPIO_PIN_1
#define CCR CCR2
#define CAP TIM_SR_CC2IF
#define LOST TIM_SR_CC2OF
#define IRQ_ENABLE TIM_DIER_CC2IE
#define EDGES (TIM_CCER_CC2E | TIM_CCER_CC2P | TIM_CCER_CC2NP)
#else
#error Select exactly one CH5 pin
#endif

static volatile RcPulse pulse;
static uint32_t rising, period;
static bool seen, high;
void RcCapture_Start(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {.Pin = GPIO_PIN_0 | GPIO_PIN_1, .Mode = GPIO_MODE_AF_PP,
      .Pull = GPIO_PULLDOWN, .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = GPIO_AF1_TIM2};
  HAL_GPIO_Init(GPIOA, &gpio);
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM2_FORCE_RESET();
  __HAL_RCC_TIM2_RELEASE_RESET();
  TIM2->PSC = 159; /* Robot14 APB1 timer clock 160 MHz -> 1 us */
  TIM2->ARR = UINT32_MAX;
  TIM2->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 |
                (3U << TIM_CCMR1_IC1F_Pos) | (3U << TIM_CCMR1_IC2F_Pos);
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  TIM2->CCER = EDGES; /* Do not accept transitions on the unused connector. */
  TIM2->DIER = IRQ_ENABLE;
  HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CR1 = TIM_CR1_CEN;
}

void RcCapture_IRQHandler(void) {
  uint32_t flags = TIM2->SR;
  if (!(flags & CAP)) return;
  uint32_t edge = TIM2->CCR; /* clears CCxIF */
  bool level = (GPIOA->IDR & PIN) != 0;
  /* If software cannot reliably tell which edge it was, lose this frame. */
  if (((flags | TIM2->SR) & LOST) || TIM2->CNT - edge > 250 || level == high) {
    TIM2->SR = ~LOST;
    seen = high = false;
    period = 0;
    pulse.width_us = pulse.period_us = 0;
  } else if (level) {
    period = seen ? edge - rising : 0;
    rising = edge;
    seen = high = true;
    return;
  } else {
    pulse.width_us = edge - rising;
    pulse.period_us = period;
    high = false;
  }
  pulse.at_ms = HAL_GetTick();
  ++pulse.sequence;
}

RcPulse RcCapture_Read(void) {
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  RcPulse p = pulse;
  __set_PRIMASK(mask);
  return p;
}
