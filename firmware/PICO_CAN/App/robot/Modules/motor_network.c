#include "Modules/motor_network.h"
#include <math.h>
#include <string.h>
static bool due(uint32_t now, uint32_t deadline) {
  return (int32_t)(now - deadline) >= 0;
}
static void phase(RobotMotor *m, MotorPhase p, uint32_t now) {
  m->phase = p;
  m->phase_ms = now;
  m->next_tx_ms = now;
}
/* Mode changes retire outstanding requests and both TIM2 schedules. */
static void reset_schedules(MotorNetwork *n) {
  memset(n->rates, 0, sizeof(n->rates));
}
void MotorNetwork_Init(MotorNetwork *n, uint32_t now, uint16_t members) {
  memset(n, 0, sizeof(*n));
  n->damping_kd_milli = 600;
  BoardFsm_BeginGroup(&n->fsm, now, members, members && !(members & ~ROBOT_ALL_MASK));
  if (n->fsm.state == BOARD_FSM_FAULT)
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FSM_TIMEOUT, 0);
}
void MotorNetwork_StopAllCode(MotorNetwork *n, uint32_t now, uint8_t reason,
                              uint8_t motor) {
  if (n->fault_latched)
    return;
  n->fault_latched = true;
  reset_schedules(n);
  n->damping_takeover = false;
  n->host_controlled = 0;
  n->disarm_confirmed = false;
  n->fsm.state = n->fsm.target = BOARD_FSM_FAULT;
  n->fsm.pending = false;
  n->stop_reason = reason;
  n->stop_motor = motor;
  n->abort_pending = true;
  n->stop_pending = ROBOT_ALL_MASK;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
    RobotMotor *m = &n->motors[i];
    memset(&m->command, 0, sizeof(m->command));
    m->enable_after_stop = false;
    m->stop_submitted = false;
    phase(m, MOTOR_FAULT, now);
  }
}
void MotorNetwork_StopAll(MotorNetwork *n, uint32_t now) {
  MotorNetwork_StopAllCode(n, now, MOTOR_STOP_UNKNOWN, 0);
}
static bool readings_ready(const RobotMotor *m, uint32_t now) {
  return m->position_seen && m->velocity_seen && now - m->position_ms <= 500U &&
         now - m->velocity_ms <= 500U;
}
static uint16_t readable(const MotorNetwork *n, uint32_t now) {
  uint16_t mask = 0;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++)
    if (readings_ready(&n->motors[i], now))
      mask |= 1U << i;
  return mask & n->fsm.required;
}
static bool idle_ready(const RobotMotor *m, uint32_t now) {
  return m->phase == MOTOR_IDLE && readings_ready(m, now) &&
         isfinite(m->measured_velocity) && !m->fault_word && !(m->feedback_seen && m->feedback.faults);
}
static bool stationary_idle(const RobotMotor *m, uint32_t now) {
  return idle_ready(m, now) && fabsf(m->measured_velocity) <= 0.1f;
}
/* Configuration only. Never arm, change mode or renew a control lease. */
bool MotorNetwork_SetDampingKd(MotorNetwork *n, uint16_t milli, uint32_t now) {
  if (!n || milli > 800U || milli % 50U || n->fault_latched || n->host_controlled ||
      n->fsm.pending || n->fsm.state != BOARD_FSM_ZERO_TORQUE ||
      n->fsm.target != BOARD_FSM_ZERO_TORQUE)
    return false;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i)
    if ((n->fsm.required & (1U << i)) && !idle_ready(&n->motors[i], now))
      return false;
  n->damping_kd_milli = milli;
  return true;
}
/* ACTIVE drives report type 2 rather than the idle 0x7019/0x701B readbacks. */
static bool active_ready(const RobotMotor *m, uint32_t now) {
  return m->phase == MOTOR_ACTIVE && m->feedback_seen && m->feedback.mode == 2 &&
         !m->feedback.faults && !m->fault_word && isfinite(m->feedback.velocity) &&
         now - m->feedback_ms <= ROBOT_FEEDBACK_TIMEOUT_MS &&
         now - m->command_ms <= ROBOT_COMMAND_LEASE_MS;
}
/* Only a confirmed DEBUG -> DAMPING transfer can engage damping in motion. */
static bool can_take_damping(const RobotMotor *m, uint32_t now) {
  return m->phase == MOTOR_IDLE ? idle_ready(m, now) : active_ready(m, now);
}
static RsCommand damping_command(const MotorNetwork *n, unsigned i, uint32_t now) {
  const RobotMotor *m = &n->motors[i];
  float kd = n->damping_kd_milli / 1000.0f;
  if (n->damping_takeover) {
    /* Preserve the old 0.10 per 10 ms ramp at the faster control rate.
       The first frame is capped at 0.10. Reductions take effect immediately. */
    uint32_t elapsed = (n->damping_sent & (1U << i)) ? now - m->last_damping_ms : 10U;
    float limit = m->last_damping_kd + (elapsed >= 10U ? 0.10f : elapsed * 0.01f);
    if (limit < kd) kd = limit;
    float speed = fabsf(m->feedback.velocity);
    if (kd * speed > 1.80f)
      kd = 1.80f / speed;
  }
  return (RsCommand){.kd = kd};
}
static void start_enable(RobotMotor *m, uint32_t now) {
  m->enable_after_stop = true;
  m->stop_submitted = false;
  m->command = (RsCommand){0};
  phase(m, MOTOR_STOP_WAIT, now);
}
bool MotorNetwork_Enable(MotorNetwork *n, uint8_t id, uint32_t now) {
  if (!n || n->fault_latched || n->host_controlled || id < 1 || id > ROBOT_MOTOR_COUNT)
    return false;
  RobotMotor *m = &n->motors[id - 1];
  if (!(n->fsm.required & (1U << (id - 1))) || n->fsm.pending)
    return false;
  /* Check the mode before the implicit standby -> DEBUG transition. Only
     already-confirmed DEBUG permits arming a moving idle motor. */
  bool debug = n->fsm.state == BOARD_FSM_DEBUG_RESERVED;
  if (!(debug ? idle_ready(m, now) : stationary_idle(m, now)))
    return false;
  /* Existing explicit single-node tuning entry. Enter DEBUG only from a
     standby group whose expected nodes still have fresh readbacks. */
  if (!n->rc_owns_modes && n->fsm.state == BOARD_FSM_ZERO_TORQUE && readable(n, now) == n->fsm.required) {
    BoardFsm_Request(&n->fsm, BOARD_FSM_DEBUG_RESERVED, now);
    BoardFsm_Step(&n->fsm, now, n->fsm.required);
  }
  if (n->fsm.state != BOARD_FSM_DEBUG_RESERVED)
    return false;
  n->disarm_confirmed = false;
  start_enable(m, now);
  return true;
}
bool MotorNetwork_Disable(MotorNetwork *n, uint8_t id, uint32_t now) {
  if (!n || n->fault_latched || n->host_controlled || id < 1 || id > ROBOT_MOTOR_COUNT)
    return false;
  RobotMotor *m = &n->motors[id - 1];
  if (n->fsm.target == BOARD_FSM_DAMPING)
    return MotorNetwork_RequestMode(n, BOARD_FSM_ZERO_TORQUE, n->mode_source, now);
  if (m->phase == MOTOR_IDLE)
    return true;
  reset_schedules(n);
  n->abort_pending = true;
  m->enable_after_stop = false;
  m->stop_submitted = false;
  m->command = (RsCommand){0};
  phase(m, MOTOR_STOP_WAIT, now);
  return true;
}
static bool command_allowed(const MotorNetwork *n, uint8_t id, const RsCommand *c) {
  if (!n || n->fault_latched || id < 1 || id > ROBOT_MOTOR_COUNT || !c)
    return false;
  const RobotMotor *m = &n->motors[id - 1];
  return m->phase == MOTOR_ACTIVE && RsMotor_CommandValid(c) &&
         RsMotor_EstimatedEffort(c, &m->feedback) <= ROBOT_MAX_ESTIMATED_EFFORT_NM;
}
static bool set_command(MotorNetwork *n, uint8_t id, const RsCommand *c, uint32_t now) {
  if (!command_allowed(n, id, c)) return false;
  RobotMotor *m = &n->motors[id - 1];
  m->command = *c;
  m->command_ms = now;
  return true;
}
bool MotorNetwork_SetCommand(MotorNetwork *n, uint8_t id, const RsCommand *c,
                             uint32_t now) {
  return n && !n->host_controlled && !n->fsm.pending && n->fsm.state == BOARD_FSM_DEBUG_RESERVED &&
         set_command(n, id, c, now);
}

/* Bipolar uint16 has two adjacent codes around zero. Allow only those
   codes during the existing stop/mode/watchdog/enable handshake. */
static bool host_neutral(const RsCommand *c) {
  return c->kp == 0 && c->kd == 0 && fabsf(c->position) < 0.00020f &&
         fabsf(c->velocity) < 0.00021f && fabsf(c->torque) < 0.00022f;
}

bool MotorNetwork_HostBatch(MotorNetwork *n, const RobotHostBatch *b, uint32_t now) {
  if (!n || !b || !b->mask || (b->mask & ~n->fsm.required) || n->fault_latched ||
      n->fsm.pending || n->fsm.state != BOARD_FSM_DEBUG_RESERVED ||
      now - b->received_ms > ROBOT_COMMAND_LEASE_MS ||
      now - b->received_ms > now - n->fsm.entered_ms)
    return false;
  bool arming = n->host_controlled == 0;
  if (!arming && (b->mask & ~n->host_controlled)) return false;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    const RobotMotor *m = &n->motors[i];
    if ((n->host_controlled & (1U << i)) && now - m->command_ms > ROBOT_COMMAND_LEASE_MS) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_HOST_LEASE, i + 1);
      return false;
    }
    /* No implicit takeover of R14/local motors, including in-flight enables. */
    if (arming && m->phase != MOTOR_IDLE) return false;
    if (!(b->mask & (1U << i))) continue;
    if (arming) {
      /* The mode guard above restricts host arming to confirmed DEBUG. */
      if (!idle_ready(m, now) || !host_neutral(&b->motor[i])) return false;
    } else if (m->phase == MOTOR_ACTIVE) {
      if (!m->feedback_seen || now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS ||
          !command_allowed(n, i + 1, &b->motor[i])) return false;
    } else if (!m->enable_after_stop || !host_neutral(&b->motor[i])) {
      return false;
    }
  }
  /* All targets passed, and RobotComm is the sole writer. */
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    if (!(b->mask & (1U << i))) continue;
    RobotMotor *m = &n->motors[i];
    if (arming) start_enable(m, now);
    else if (m->phase == MOTOR_ACTIVE) m->command = b->motor[i];
    m->command_ms = b->received_ms;
  }
  if (arming) {
    reset_schedules(n);
    n->disarm_confirmed = false;
    n->host_controlled = b->mask;
  }
  return true;
}

bool MotorNetwork_KeepDamping(MotorNetwork *n, RobotModeSource source, uint32_t now) {
  if (!n || n->fault_latched || n->fsm.target != BOARD_FSM_DAMPING ||
      n->mode_source != source)
    return false;
  if (now - n->mode_lease_ms > ROBOT_COMMAND_LEASE_MS) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_COMMAND_AGE, 0);
    return false;
  }
  n->mode_lease_ms = now;
  return true;
}

bool MotorNetwork_RequestMode(MotorNetwork *n, BoardFsmMode mode, RobotModeSource source,
                              uint32_t now) {
  if (!n || n->fault_latched || n->fsm.state == BOARD_FSM_SELF_CHECK ||
      (n->rc_owns_modes && source != MODE_RC && mode != BOARD_FSM_ZERO_TORQUE) ||
      (mode != BOARD_FSM_ZERO_TORQUE && mode != BOARD_FSM_DAMPING &&
       mode != BOARD_FSM_DEBUG_RESERVED))
    return false;
  BoardFsm *fsm = &n->fsm;
  if (fsm->target == BOARD_FSM_DAMPING && now - n->mode_lease_ms > ROBOT_COMMAND_LEASE_MS) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_COMMAND_AGE, 0);
    return false;
  }
  if (fsm->target == mode &&
      (mode != BOARD_FSM_ZERO_TORQUE || fsm->pending || n->disarm_confirmed))
    return mode != BOARD_FSM_DAMPING || n->mode_source == source;
  if (fsm->pending && mode != BOARD_FSM_ZERO_TORQUE)
    return false;
  bool takeover = mode == BOARD_FSM_DAMPING && fsm->state == BOARD_FSM_DEBUG_RESERVED;
  if (mode == BOARD_FSM_DAMPING) {
    for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
      if (!(fsm->required & (1U << i))) continue;
      const RobotMotor *m = &n->motors[i];
      if (!(takeover ? can_take_damping(m, now) : stationary_idle(m, now)))
        return false;
    }
  }
  /* ZERO may interrupt arming. The previous confirmed state can already be
     ZERO in this case, but each member must now confirm a fresh stop. */
  if (mode == BOARD_FSM_ZERO_TORQUE)
    BoardFsm_RequestDisarm(fsm, now);
  else if (BoardFsm_Request(fsm, mode, now) != BOARD_FSM_ACCEPTED)
    return false;
  reset_schedules(n);
  n->abort_pending = true;
  n->disarm_confirmed = false;
  n->host_controlled = 0;
  n->damping_sent = 0;
  n->damping_takeover = takeover;
  n->mode_source = source;
  n->mode_lease_ms = now;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
    if (!(fsm->required & (1U << i)))
      continue;
    RobotMotor *m = &n->motors[i];
    m->last_damping_kd = 0;
    if (takeover && m->phase == MOTOR_ACTIVE) {
      /* Already in MIT mode with watchdog configured. Retire the debug
         target immediately, without a stop/re-enable gap. */
      m->command = damping_command(n, i, now);
      m->command_ms = m->next_tx_ms = now;
      m->enable_after_stop = false;
    } else if (mode == BOARD_FSM_DAMPING)
      start_enable(m, now);
    else {
      m->enable_after_stop = m->stop_submitted = false;
      m->command = (RsCommand){0};
      phase(m, MOTOR_STOP_WAIT, now);
    }
  }
  return true;
}

void MotorNetwork_OnFrame(MotorNetwork *n, uint8_t bus, const CanFrame *f) {
  if (!n || !f || !f->extended || f->remote || !CanFrame_IsValid(f))
    return;
  uint8_t id = (uint8_t)(f->id >> 8);
  const RsMotorConfig *cfg = RsMotor_Find(bus, id);
  if (!cfg)
    return;
  RobotMotor *m = &n->motors[id - 1];
  uint32_t now = f->timestamp_ms;
  RsFeedback fb;
  if (RsMotor_Feedback(cfg, f, &fb)) {
    m->feedback = fb;
    m->feedback_ms = now;
    m->feedback_seen = true;
    m->rx_count++;
    MotorRate *r = &n->rates[bus - 2];
    if (r->active && fb.mode == 2) {
      unsigned i = (id - 1U) % ROBOT_MOTORS_PER_BUS, bit = 1U << i;
      uint32_t gap = f->timestamp_us - r->last_rx_us[i];
      if ((r->seen & bit) && gap > r->max_gap_us) r->max_gap_us = gap;
      r->last_rx_us[i] = f->timestamp_us;
      r->seen |= bit;
      r->pending &= ~bit;
    }
    if (fb.faults) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_MOTOR_FAULT, id);
      return;
    }
    if (n->fault_latched) {
      if (fb.mode == 0 && m->stop_submitted && due(now, m->stop_sent_ms))
        n->stop_pending &= (uint16_t) ~(1U << (id - 1));
      return;
    }
    bool group_disarm = n->fsm.pending && (n->fsm.target == BOARD_FSM_ZERO_TORQUE ||
                                           n->fsm.target == BOARD_FSM_DEBUG_RESERVED);
    /* At millisecond resolution an older frame may share the submit timestamp.
       Keep retrying the stop until a later frame confirms this group request. */
    bool stopped = m->stop_submitted && fb.mode == 0 && due(now, m->stop_sent_ms) &&
                   (!group_disarm || now != m->stop_sent_ms);
    if (m->phase == MOTOR_STOP_WAIT && stopped)
      phase(m, m->enable_after_stop ? MOTOR_MODE_WRITE : MOTOR_IDLE, now);
    else if (m->phase == MOTOR_ENABLE_WAIT && fb.mode == 2 &&
             due(now, m->phase_ms)) {
      phase(m, MOTOR_ACTIVE, now);
      if (!(n->host_controlled & (1U << (id - 1)))) m->command_ms = now;
    } else if (m->phase == MOTOR_ACTIVE && fb.mode != 2)
      MotorNetwork_StopAll(n, now);
    uint16_t bit = 1U << (id - 1);
    if (n->fsm.pending && n->fsm.state != BOARD_FSM_SELF_CHECK && !n->fault_latched) {
      bool confirmed = n->fsm.target == BOARD_FSM_DAMPING
          ? (n->damping_sent & bit) && fb.mode == 2 &&
            (int32_t)(now - n->damping_sent_ms[id - 1]) > 0
          : stopped && m->phase == MOTOR_IDLE;
      if (confirmed) {
        BoardFsm_Step(&n->fsm, now, bit);
        if (!n->fsm.pending && n->fsm.state == BOARD_FSM_ZERO_TORQUE)
          n->disarm_confirmed = true;
      }
    }
    return;
  }
  if ((f->id >> 24) == 21U && (uint8_t)f->id == ROBOT_HOST_ID && f->dlc == 8) {
    m->fault_word = 0;
    m->warning_word = 0;
    for (unsigned i = 0; i < 4; i++) {
      m->fault_word |= (uint32_t)f->data[i] << (8 * i);
      m->warning_word |= (uint32_t)f->data[4 + i] << (8 * i);
    }
    if (m->fault_word)
      MotorNetwork_StopAll(n, now);
    return;
  }
  uint32_t raw;
  if (RsMotor_ReadReply(cfg, f, 0x7019, &raw) ||
      RsMotor_ReadReply(cfg, f, 0x701B, &raw)) {
    float value;
    memcpy(&value, &raw, 4);
    if (!isfinite(value)) {
      m->invalid++;
      return;
    }
    if (f->data[0] == 0x19) {
      m->measured_position = value;
      m->position_ms = now;
      m->position_seen = true;
    } else {
      m->measured_velocity = value;
      m->velocity_ms = now;
      m->velocity_seen = true;
    }
    m->rx_count++;
    return;
  }
  if (m->phase == MOTOR_MODE_WAIT && due(now, m->phase_ms) &&
      RsMotor_ReadReply(cfg, f, 0x7005, &raw)) {
    if (raw != 0)
      MotorNetwork_StopAll(n, now);
    else
      phase(m, MOTOR_WD_WRITE, now);
  } else if (m->phase == MOTOR_WD_WAIT && due(now, m->phase_ms) &&
             RsMotor_ReadReply(cfg, f, 0x7028, &raw)) {
    if (raw != ROBOT_DEVICE_WATCHDOG)
      MotorNetwork_StopAll(n, now);
    else
      phase(m, MOTOR_ZERO, now);
  }
}
static bool send_motor(MotorNetwork *n, unsigned i, uint32_t now,
                       RobotMotorSend send, void *ctx) {
  RobotMotor *m = &n->motors[i];
  const RsMotorConfig *c = &robot_motor_config[i];
  CanFrame f;
  MotorPhase next = m->phase;
  switch (m->phase) {
  case MOTOR_STOP_WAIT:
    f = RsMotor_Simple(c->id, 4);
    break;
  case MOTOR_MODE_WRITE:
    f = RsMotor_WriteU32(c->id, 0x7005, 0);
    next = MOTOR_MODE_QUERY;
    break;
  case MOTOR_MODE_QUERY:
    f = RsMotor_Read(c->id, 0x7005);
    next = MOTOR_MODE_WAIT;
    break;
  case MOTOR_WD_WRITE:
    f = RsMotor_WriteU32(c->id, 0x7028, ROBOT_DEVICE_WATCHDOG);
    next = MOTOR_WD_QUERY;
    break;
  case MOTOR_WD_QUERY:
    f = RsMotor_Read(c->id, 0x7028);
    next = MOTOR_WD_WAIT;
    break;
  case MOTOR_ZERO: {
    RsCommand zero = {0};
    if (!RsMotor_Command(c, &zero, &f))
      return false;
    next = MOTOR_ENABLE;
    break;
  }
  case MOTOR_ENABLE:
    f = RsMotor_Simple(c->id, 3);
    next = MOTOR_ENABLE_WAIT;
    break;
  case MOTOR_ACTIVE:
    if (!RsMotor_Command(c, &m->command, &f))
      return false;
    break;
  default:
    return false;
  }
  if (!send(ctx, c->bus, &f, now))
    return false;
  if (m->phase == MOTOR_STOP_WAIT && !m->stop_submitted) {
    m->stop_sent_ms = now;
    m->stop_submitted = true;
  }
  if (m->phase == MOTOR_ACTIVE && n->fsm.target == BOARD_FSM_DAMPING) {
    m->last_damping_ms = now;
    m->last_damping_kd = m->command.kd;
    if (!(n->damping_sent & (1U << i))) {
      n->damping_sent |= 1U << i;
      n->damping_sent_ms[i] = now;
    }
  }
  if (next != m->phase)
    phase(m, next, now);
  m->next_tx_ms =
      now + (m->phase == MOTOR_STOP_WAIT ? 50U : ROBOT_REPLY_WAIT_MS);
  return true;
}
void MotorNetwork_CheckSafety(MotorNetwork *n, uint32_t now) {
  if (!n || n->fault_latched)
    return;
  if (n->fsm.pending) {
    /* Startup checks a current sample set. Transition ACKs are separate events. */
    if (n->fsm.state == BOARD_FSM_SELF_CHECK)
      n->fsm.acks = readable(n, now);
    BoardFsm_Step(&n->fsm, now, 0);
  }
  if (n->fsm.state == BOARD_FSM_FAULT) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FSM_TIMEOUT, 0);
    return;
  }
  if (n->fsm.target == BOARD_FSM_DAMPING) {
    if (now - n->mode_lease_ms > ROBOT_COMMAND_LEASE_MS) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_COMMAND_AGE, 0);
      return;
    }
    for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
      const RobotMotor *m = &n->motors[i];
      if (!(n->fsm.required & (1U << i)) || m->phase != MOTOR_ACTIVE) continue;
      const RsCommand damping = damping_command(n, i, now);
      if ((m->command_ms != n->mode_lease_ms || m->command.kd != damping.kd) &&
          !set_command(n, i + 1, &damping, n->mode_lease_ms)) {
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_EFFORT, i + 1);
        return;
      }
    }
  }
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
    RobotMotor *m = &n->motors[i];
    bool stale_command = now - m->command_ms > ROBOT_COMMAND_LEASE_MS;
    if ((n->host_controlled & (1U << i)) && stale_command) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_HOST_LEASE, i + 1);
      return;
    }
    if (m->phase == MOTOR_ACTIVE) {
      bool stale_feedback = !m->feedback_seen ||
                            now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS;
      if (stale_feedback)
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FEEDBACK_AGE,
                                 (uint8_t)(i + 1));
      else if (stale_command)
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_COMMAND_AGE,
                                 (uint8_t)(i + 1));
      else if (!(RsMotor_EstimatedEffort(&m->command, &m->feedback) <= ROBOT_MAX_ESTIMATED_EFFORT_NM))
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_EFFORT, (uint8_t)(i + 1));
      else
        continue;
      break;
    } else if (m->phase != MOTOR_IDLE && m->phase != MOTOR_FAULT &&
               now - m->phase_ms > ROBOT_HANDSHAKE_MS) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_HANDSHAKE, (uint8_t)(i + 1));
      break;
    }
  }
}
/* Every confirmed ACTIVE drive gets its own 300 Hz stream, whether the
   target source is the workbench, USART1, damping or a local command.
   Keep idle reads and all handshakes on the millisecond path. */
static void schedule_active(MotorNetwork *n, unsigned b) {
  MotorRate *r = &n->rates[b];
  unsigned start = b * ROBOT_MOTORS_PER_BUS;
  uint8_t active = 0;
  if (!n->fault_latched && (n->fsm.target == BOARD_FSM_DEBUG_RESERVED ||
                            n->fsm.target == BOARD_FSM_DAMPING)) {
    for (unsigned i = 0; i < ROBOT_MOTORS_PER_BUS; ++i)
      if ((n->fsm.required & (1U << (start + i))) && n->motors[start + i].phase == MOTOR_ACTIVE)
        active |= 1U << i;
  }
  if (!active) {
    if (r->active) *r = (MotorRate){0};
    return;
  }
  if (active == r->active) return;
  r->active = active;
  r->pending &= active;
  r->seen &= active;
  r->fraction = 0;
}

bool MotorNetwork_NextSlot(const MotorNetwork *n, uint32_t us, uint32_t *deadline) {
  bool found = false;
  for (unsigned b = 0; b < ROBOT_MOTOR_BUSES; ++b) {
    const MotorRate *r = &n->rates[b];
    if (!r->active) continue;
    uint32_t next = r->started ? r->next_us : us;
    if (!found || (int32_t)(next - *deadline) < 0) *deadline = next;
    found = true;
  }
  return found;
}

/* Fractional microseconds accumulate independently on each bus. Never burst
   to catch up. Missing replies never change the configured cadence. */
static void pace_bus(MotorNetwork *n, unsigned b, uint32_t now, uint32_t us,
                     RobotMotorSend send, void *ctx) {
  MotorRate *r = &n->rates[b];
  if (!r->active) return;
  if (!r->started) {
    r->next_us = us;
    r->started = true;
  }
  if (!due(us, r->next_us)) return;
  uint32_t slots = (uint32_t)__builtin_popcount(r->active) * ROBOT_CONTROL_HZ;
  uint32_t late = us - r->next_us;
  if (late > r->max_late_us) r->max_late_us = late;
  uint32_t skipped = ((late + 1U) * slots - 1U - r->fraction) / 1000000U;
  if (skipped) {
    r->missed += skipped;
    r->next_us = us;
    r->fraction = 0;
  }
  r->fraction += 1000000U;
  r->next_us += r->fraction / slots;
  r->fraction %= slots;

  unsigned start = b * ROBOT_MOTORS_PER_BUS;
  /* Expire only unanswered requests. Each affected drive may retry at
     its next regular slot after 10 ms. Never refresh its feedback lease
     here: a persistently silent drive still causes a global stop. */
  for (unsigned k = 0; k < ROBOT_MOTORS_PER_BUS; ++k)
    if ((r->pending & (1U << k)) && due(now, n->motors[start + k].next_tx_ms))
      r->pending &= ~(1U << k);

  /* Replies have lower priority. Bound in-flight commands per bus and ID. */
  unsigned i = r->cursor;
  while (!(r->active & (1U << i))) i = (i + 1U) % ROBOT_MOTORS_PER_BUS;
  r->cursor = (i + 1U) % ROBOT_MOTORS_PER_BUS;
  if (n->motors[start + i].phase != MOTOR_ACTIVE || (r->pending & (1U << i)) ||
      __builtin_popcount(r->pending) >= ROBOT_BUS_MAX_IN_FLIGHT ||
      !send_motor(n, start + i, now, send, ctx)) {
    r->deferred++;
    return;
  }
  r->pending |= 1U << i;
  r->sent[i]++;
}

void MotorNetwork_RateStep(MotorNetwork *n, uint32_t now, uint32_t us,
                           RobotMotorSend send, void *ctx) {
  if (!n || !send) return;
  MotorNetwork_CheckSafety(n, now);
  if (n->fault_latched || n->abort_pending ||
      (n->fsm.target != BOARD_FSM_DEBUG_RESERVED && n->fsm.target != BOARD_FSM_DAMPING)) {
    reset_schedules(n);
    return;
  }
  for (unsigned b = 0; b < ROBOT_MOTOR_BUSES; ++b)
    pace_bus(n, b, now, us, send, ctx);
}

void MotorNetwork_Step(MotorNetwork *n, uint32_t now, RobotMotorSend send,
                       void *ctx) {
  if (!n || !send)
    return;
  MotorNetwork_CheckSafety(n, now);
  if (n->abort_pending) {
    if (n->abort_tx) n->abort_tx();
    n->abort_pending = false;
  }
  for (unsigned bus = 2; bus <= 3; bus++) {
    unsigned b = bus - 2, start = b * ROBOT_MOTORS_PER_BUS;
    schedule_active(n, b);
    if (n->rates[b].active == ROBOT_CAN2_MASK) continue;
    bool sent = false;
    for (unsigned k = 0; k < ROBOT_MOTORS_PER_BUS; k++) {
      unsigned slot = (n->cursor[b] + k) % ROBOT_MOTORS_PER_BUS, i = start + slot;
      RobotMotor *m = &n->motors[i];
      if (m->phase == MOTOR_ACTIVE || !due(now, m->next_tx_ms))
        continue;
      if (n->fault_latched) {
        if (!(n->stop_pending & (1U << i)))
          continue;
        CanFrame f = RsMotor_Simple((uint8_t)(i + 1), 4);
        sent = send(ctx, (uint8_t)bus, &f, now);
        if (sent) {
          if (!m->stop_submitted)
            m->stop_sent_ms = now;
          m->stop_submitted = true;
          m->next_tx_ms = now + 50;
        }
      } else
        sent = send_motor(n, i, now, send, ctx);
      if (sent) {
        n->cursor[b] = (uint8_t)((slot + 1) % ROBOT_MOTORS_PER_BUS);
        break;
      }
    }
    if (sent || n->fault_latched || !due(now, n->next_poll_ms[b]))
      continue;
    /* A periodic ACTIVE axis must not keep rewinding idle polling to the
       same neighbour: DEBUG -> DAMPING needs fresh readbacks for all idle IDs. */
    for (unsigned k = 0; k < ROBOT_MOTORS_PER_BUS; k++) {
      unsigned slot = (n->poll_cursor[b] + k) % ROBOT_MOTORS_PER_BUS, i = start + slot;
      RobotMotor *m = &n->motors[i];
      if (m->phase != MOTOR_IDLE)
        continue;
      uint16_t index =
          (!m->position_seen ||
           (m->velocity_seen && due(m->velocity_ms, m->position_ms)))
              ? 0x7019
              : 0x701B;
      CanFrame f = RsMotor_Read((uint8_t)(i + 1), index);
      if (send(ctx, (uint8_t)bus, &f, now)) {
        n->poll_cursor[b] = (uint8_t)((slot + 1) % ROBOT_MOTORS_PER_BUS);
        n->next_poll_ms[b] = now + ROBOT_IDLE_POLL_MS;
      }
      break;
    }
  }
}
