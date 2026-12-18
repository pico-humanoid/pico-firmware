#include "Modules/rc_switch.h"

/* CH5 switch positions 0/1/2 produce long/medium/short pulses. */
static BoardFsmMode decode(const RcPulse *p) {
  if (p->period_us >= 8000 && p->period_us <= 30000) {
    if (p->width_us >= 900 && p->width_us <= 1200) return BOARD_FSM_DEBUG_RESERVED;
    if (p->width_us >= 1350 && p->width_us <= 1650) return BOARD_FSM_DAMPING;
    if (p->width_us >= 1800 && p->width_us <= 2100) return BOARD_FSM_ZERO_TORQUE;
  }
  return BOARD_FSM_FAULT; /* invalid input, never a mode request */
}

void RcSwitch_Step(RcSwitch *r, MotorNetwork *n, const RcPulse *p, uint32_t now) {
  if (n->fault_latched) return;
  if (n->rc_owns_modes && now - r->last_stable_ms >= ROBOT_COMMAND_LEASE_MS) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_RC_SIGNAL, 0);
    return;
  }
  if (p->sequence == r->sequence) return;
  BoardFsmMode m = decode(p);
  if (p->sequence - r->sequence != 1 || p->at_ms - r->last_frame_ms > 32 ||
      m != r->candidate) r->count = 0;
  r->sequence = p->sequence;
  r->last_frame_ms = p->at_ms;
  r->candidate = m;
  if (m == BOARD_FSM_FAULT || now - p->at_ms > 30) {
    r->count = 0;
    return;
  }
  if (r->count < 3) ++r->count;
  if (r->count < 3 || n->fsm.state == BOARD_FSM_SELF_CHECK) return;
  /* A refused mode still has valid PWM. Never replay it while waiting for
     the operator to return to position 0, but keep detecting real loss. */
  r->last_stable_ms = p->at_ms;
  if ((!n->rc_owns_modes || r->need_low) && m != BOARD_FSM_ZERO_TORQUE) return;
  if (!n->rc_owns_modes || r->applied != m || r->need_low) {
    if (!MotorNetwork_RequestMode(n, m, MODE_RC, now)) {
      /* Do not replay a refused active request once motors become ready. */
      r->need_low = true;
      (void)MotorNetwork_RequestMode(n, BOARD_FSM_ZERO_TORQUE, MODE_RC, now);
      return;
    }
    n->rc_owns_modes = true;
    r->need_low = false;
    r->applied = m;
  }
  if (m == BOARD_FSM_DAMPING && n->fsm.target == m &&
      MotorNetwork_KeepDamping(n, MODE_RC, now)) n->mode_lease_ms = p->at_ms;
}
