#include "board_signals.h"
#include "gpio.h"
#include <assert.h>

static BoardSignals signals;
static BoardFsm fsm;
static bool led, green, red, buzzer;
static unsigned clocks, written[3], outputs[3];

void test_gpio_clock(unsigned port) { clocks |= port; }

void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned level) {
  assert((clocks & port) && level <= 1);
  if (port == GPIOA && pin == GPIO_PIN_5) led = level;
  else if (port == GPIOB && pin == GPIO_PIN_0) buzzer = level;
  else if (port == GPIOB && pin == GPIO_PIN_1) green = level != PICO_LEDS_ACTIVE_LOW;
  else if (port == GPIOB && pin == GPIO_PIN_2) red = level != PICO_LEDS_ACTIVE_LOW;
  else assert(0);
  written[port] |= pin;
}

void HAL_GPIO_Init(unsigned port, const GPIO_InitTypeDef *config) {
  assert(port == GPIOA || port == GPIOB);
  assert((written[port] & config->Pin) == config->Pin && !led && !green && !red && !buzzer);
  assert(config->Mode == GPIO_MODE_OUTPUT_PP && config->Pull == GPIO_NOPULL);
  outputs[port] |= config->Pin;
}

static void check(uint32_t now, BoardSignal input, bool g, bool r, bool buzz) {
  BoardSignals_Update(&signals, &fsm, input, now);
  assert(green == g && red == r && buzzer == buzz);
  assert(led == (input == SIGNAL_FSM && BoardFsm_LedOn(&fsm, now)));
}

int main(void) {
  MX_GPIO_Init();
  assert(outputs[GPIOA] == GPIO_PIN_5 &&
         outputs[GPIOB] == (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2));
  BoardLeds_Write(false, true);
  assert(!led && !green && red && !buzzer);
  uint32_t t = UINT32_MAX - 280;
  BoardFsm_BeginGroup(&fsm, t, 0x007f, true);
  check(t, SIGNAL_FSM, true, true, false);
  check(t + 100, SIGNAL_FSM, false, true, false);
  for (unsigned count = 1; count <= 3; ++count) {
    if (count > 1) {
      assert(BoardFsm_Request(&fsm, (BoardFsmMode)count, t) == BOARD_FSM_ACCEPTED);
      check(t, SIGNAL_FSM, false, true, false);
      BoardFsm_Step(&fsm, t + 250, 0x000f);
      check(t + 250, SIGNAL_FSM, false, false, false);
      t += 300;
    }
    t += 150;
    BoardFsm_Step(&fsm, t, 0x007f);
    const unsigned group_ms = 400 * count + 800;
    for (unsigned ms = 0; ms < 2 * group_ms; ++ms) {
      unsigned phase = ms % group_ms;
      unsigned onset = count == 1 ? 100 : 0;
      bool beep = ms >= onset && ms - onset < 160 * count && (ms - onset) % 160 < 65;
      check(t + ms, SIGNAL_FSM, phase < 400 * count && phase % 400 < 200, false, beep);
    }
    /* The next full tick wrap must not replay an old announcement. */
    check(t, SIGNAL_FSM, true, false, false);
    t += 5000;
  }
  BoardFsm_RequestDisarm(&fsm, t);
  t += BOARD_FSM_TIMEOUT_MS;
  BoardFsm_Step(&fsm, t, 0);
  assert(fsm.fault == BOARD_FSM_MODE_TIMEOUT);
  for (unsigned ms = 0; ms < 4000; ++ms) {
    unsigned phase = ms % 2000;
    check(t + ms, SIGNAL_NO_RC, false, ms % 250 < 125,
          phase < 100 || (phase >= 250 && phase < 350));
  }
  t += 4000;
  BoardFsm_BeginGroup(&fsm, t, 1, true);
  BoardFsm_Step(&fsm, t, 1);
  for (unsigned count = 1; count <= 3; ++count) {
    BoardSignal input = count == 1 ? SIGNAL_NO_RC :
                        count == 2 ? SIGNAL_INVALID_PWM : SIGNAL_WAIT_LOW;
    for (unsigned ms = 0; ms < 2000; ++ms)
      check(t + ms, input, false, ms < count * 300 && ms % 300 < 120, false);
    t += 2000;
  }
  BoardFsm_BeginGroup(&fsm, t, 0x3fff, true);
  check(t, SIGNAL_FSM, true, true, false);
  BoardFsm_Step(&fsm, t + BOARD_FSM_TIMEOUT_MS, 0x007f);
  check(t + BOARD_FSM_TIMEOUT_MS, SIGNAL_FSM, false, true, true);
  assert(fsm.fault == BOARD_FSM_SELF_CHECK_TIMEOUT);
  MX_GPIO_Init();
  assert(!led && !green && !red && !buzzer);

  /* The boot standby and CH5 acquiring position 0 are a single announcement. */
  t += 1000;
  BoardFsm_BeginGroup(&fsm, t, 0x007f, true);
  check(t, SIGNAL_FSM, true, true, false);
  BoardFsm_Step(&fsm, t + 66, 0x007f);
  check(t + 66, SIGNAL_FSM, true, false, false);
  BoardFsm_RequestDisarm(&fsm, t + 80);
  check(t + 80, SIGNAL_FSM, false, true, false);
  BoardFsm_Step(&fsm, t + 136, 0x007f);
  check(t + 136, SIGNAL_FSM, true, false, true);
  check(t + 201, SIGNAL_FSM, true, false, false);
  BoardFsm_RequestDisarm(&fsm, t + 300);
  check(t + 300, SIGNAL_FSM, false, true, false);
  BoardFsm_Step(&fsm, t + 350, 0x007f);
  check(t + 350, SIGNAL_FSM, true, false, false);
}
