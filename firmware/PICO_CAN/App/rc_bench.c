/* Standalone receiver bench. No CAN initialization, driver or TX scheduler. */
#include "rc_bench.h"
#include "Peripheral/rc_capture.h"
#include "usart.h"
#include <stdio.h>

static MotorNetwork network;
static RcSwitch rc;
static uint32_t last_report;
static const char *last_state;

void RcBench_Init(void) {
  uint32_t now = HAL_GetTick();
  MotorNetwork_Init(&network, now, 1);
  BoardFsm_Step(&network.fsm, now, 1); /* One virtual, stationary member. */
  rc = (RcSwitch){.need_low = true};
  last_state = NULL;
  RcCapture_Start();
}

void RcBench_Step(void) {
  RcPulse p = RcCapture_Read();
  uint32_t now = HAL_GetTick();
  RobotMotor *m = &network.motors[0];
  m->position_seen = m->velocity_seen = true;
  m->position_ms = m->velocity_ms = now;
  RcSwitch_Step(&rc, &network, &p, now);
  if (network.fsm.pending) {
    /* Confirm locally instead of waiting for real motor handshakes. */
    BoardFsm_Step(&network.fsm, now, 1);
    m->phase = MOTOR_IDLE;
    network.disarm_confirmed = network.fsm.state == BOARD_FSM_ZERO_TORQUE;
  }
  bool fresh = p.sequence && now - p.at_ms <= 30;
  bool led = network.rc_owns_modes && BoardFsm_LedOn(&network.fsm, now);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, led ? GPIO_PIN_SET : GPIO_PIN_RESET);
  const char *state = network.fault_latched ? "FAULT_LOCKED" :
      network.rc_owns_modes ? BoardFsm_ModeName(network.fsm.state) :
      !fresh ? "NO_SIGNAL" : !rc.count ? "INVALID_PWM" : "WAIT_LOW";
  if (state == last_state && now - last_report < 250) return;
  last_state = state;
  last_report = now;
  char line[144];
  int len = snprintf(line, sizeof line,
      "RC_TEST CH5 width_us=%lu period_us=%lu stable=%u state=%s\r\n",
      fresh ? (unsigned long)p.width_us : 0UL,
      fresh ? (unsigned long)p.period_us : 0UL, fresh && !network.fault_latched ? rc.count : 0U, state);
  if (len > 0 && len < (int)sizeof line)
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)line, (uint16_t)len, 15);
}
