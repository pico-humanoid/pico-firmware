#ifndef PICO_BOARD_SIGNALS_H
#define PICO_BOARD_SIGNALS_H

#include "board_fsm.h"
#include "main.h"

/* The three receiver warnings apply only to RcBench before CH5 takes over. */
typedef enum {
  SIGNAL_FSM, SIGNAL_NO_RC, SIGNAL_INVALID_PWM, SIGNAL_WAIT_LOW,
  SIGNAL_CHECKING, SIGNAL_SWITCHING, SIGNAL_LOCKED
} BoardSignal;

typedef struct {
  uint32_t since;
  BoardSignal previous;
  BoardFsmMode announced;
  bool from_check, chirp_done;
} BoardSignals;

static inline void BoardLeds_Write(bool green, bool red) {
#if PICO_LEDS_ACTIVE_LOW
  green = !green;
  red = !red;
#endif
  HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Called by the existing owner loop. Do not delay CAN, PWM or the RTOS. */
static inline void BoardSignals_Update(BoardSignals *s, const BoardFsm *fsm,
                                       BoardSignal signal, uint32_t now) {
  if (fsm->state == BOARD_FSM_FAULT) signal = SIGNAL_LOCKED;
  else if (fsm->state == BOARD_FSM_SELF_CHECK) signal = SIGNAL_CHECKING;
  else if (fsm->pending) signal = SIGNAL_SWITCHING;

  if (signal != s->previous) {
    s->from_check = s->previous == SIGNAL_CHECKING;
    s->previous = signal;
    s->since = now;
    s->chirp_done = true;
  }
  uint32_t elapsed = now - s->since;
  bool mode_led = signal == SIGNAL_FSM && BoardFsm_LedOn(fsm, now);
  bool green = mode_led, red = false, buzzer = false;
  switch (signal) {
  case SIGNAL_FSM:
    /* Allow up to three CH5 frames for a fresh stop request just after
       self-check. Only the initial standby sound waits for this. */
    if (s->announced != fsm->state) {
      if (s->from_check && fsm->state == BOARD_FSM_ZERO_TORQUE && elapsed < 100U) break;
      s->announced = fsm->state;
      s->from_check = false;
      s->since = now;
      elapsed = 0;
      s->chirp_done = false;
    }
    /* Stay silent after the first group, even when the tick wraps. */
    if (elapsed >= (uint32_t)fsm->state * 160U) s->chirp_done = true;
    buzzer = !s->chirp_done && elapsed % 160U < 65U;
    break;
  case SIGNAL_CHECKING:
    s->announced = BOARD_FSM_SELF_CHECK;
    green = elapsed < 100U;
    red = true;
    break;
  case SIGNAL_SWITCHING:
    red = elapsed % 500U < 250U;
    break;
  case SIGNAL_LOCKED: {
    uint32_t phase = elapsed % 2000U;
    red = elapsed % 250U < 125U;
    buzzer = phase < 100U || (phase >= 250U && phase < 350U);
    break;
  }
  case SIGNAL_NO_RC:
  case SIGNAL_INVALID_PWM:
  case SIGNAL_WAIT_LOW: {
    uint32_t phase = elapsed % 2000U;
    unsigned count = signal == SIGNAL_NO_RC ? 1U : signal == SIGNAL_INVALID_PWM ? 2U : 3U;
    red = phase < count * 300U && phase % 300U < 120U;
    break;
  }
  }
  /* Keep the Nucleo LED strictly for confirmed modes, including with active-low PB LEDs. */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, mode_led ? GPIO_PIN_SET : GPIO_PIN_RESET);
  BoardLeds_Write(green, red);
  /* PB0 drives the active-high buzzer transistor independently of LED polarity. */
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, buzzer ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif
