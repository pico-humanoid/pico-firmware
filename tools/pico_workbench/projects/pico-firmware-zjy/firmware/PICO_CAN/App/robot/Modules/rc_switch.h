#ifndef ROBOT_RC_SWITCH_H
#define ROBOT_RC_SWITCH_H
#include "Modules/motor_network.h"

/* Mailbox of complete pulses, not a level that the task can replay. */
typedef struct {
  uint32_t sequence, at_ms, width_us, period_us;
} RcPulse;
typedef struct {
  uint32_t sequence, last_frame_ms, last_stable_ms;
  BoardFsmMode candidate, applied;
  unsigned count;
  bool need_low;
} RcSwitch;
void RcSwitch_Step(RcSwitch *r, MotorNetwork *n, const RcPulse *p, uint32_t now);
#endif
