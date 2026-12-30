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
/* Use the same membership for polling, control, feedback and stop acknowledgements. */
static uint16_t addressed(const MotorNetwork *n) {
  return n->fsm.required & 0x3FFFU;
}
void MotorNetwork_Init(MotorNetwork *n, uint32_t now, uint16_t members) {
  memset(n, 0, sizeof(*n));
  n->damping_kd_milli = 600;
  BoardFsm_BeginGroup(&n->fsm, now, members, members && !(members & ~0x3fffU));
  if (n->fsm.state == BOARD_FSM_FAULT)
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FSM_TIMEOUT, 0);
}
void MotorNetwork_StopAllCode(MotorNetwork *n, uint32_t now, uint8_t reason,
                              uint8_t motor) {
  if (n->fault_latched)
    return;
  n->fault_latched = true;
  n->damping_takeover = false;
  n->host_controlled = 0;
  n->disarm_confirmed = false;
  n->fsm.state = n->fsm.target = BOARD_FSM_FAULT;
  n->fsm.pending = false;
  n->stop_reason = reason;
  n->stop_motor = motor;
  n->stop_generation++;
  n->stop_pending = addressed(n);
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
/* Only a confirmed DEBUG -> DAMPING transfer can engage damping in motion.
   ACTIVE drives report type 2, not the idle 0x7019/0x701B readbacks. */
static bool can_take_damping(const RobotMotor *m, uint32_t now) {
  /* In-place takeover requires MIT. Native drives must disarm first. */
  if (m->drive) return false;
  if (m->phase == MOTOR_IDLE)
    return idle_ready(m, now);
  return m->phase == MOTOR_ACTIVE && m->feedback_seen && m->feedback.mode == 2 &&
         !m->feedback.faults && !m->fault_word && isfinite(m->feedback.velocity) &&
         now - m->feedback_ms <= ROBOT_FEEDBACK_TIMEOUT_MS &&
         now - m->command_ms <= ROBOT_COMMAND_LEASE_MS;
}
static RsCommand damping_command(const RobotMotor *m, bool takeover, uint16_t milli) {
  float kd = milli / 1000.0f;
  if (takeover) {
    if (kd > 0.60f) kd = 0.60f;
    /* Rise by at most 0.10 per submitted control frame, reduce immediately.
       Leave headroom below the independent 2 Nm estimated-effort trip. */
    if (m->last_damping_kd + 0.10f < kd)
      kd = m->last_damping_kd + 0.10f;
    float speed = fabsf(m->feedback.velocity);
    if (kd * speed > 1.80f)
      kd = 1.80f / speed;
  }
  return (RsCommand){.kd = kd};
}
/* Session setting only. Do not change impedance during a transition or
   while any of the three drives is controlled. Applies to RC and link. */
bool MotorNetwork_SetDampingKd(MotorNetwork *n, uint16_t milli, uint32_t now) {
  if (!n || milli > 800U || milli % 50U ||
      n->fault_latched || n->host_controlled || n->fsm.pending ||
      n->fsm.state != BOARD_FSM_ZERO_TORQUE || n->fsm.target != BOARD_FSM_ZERO_TORQUE)
    return false;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i)
    if ((n->fsm.required & (1U << i)) && !stationary_idle(&n->motors[i], now))
      return false;
  n->damping_kd_milli = milli;
  return true;
}
static void start_enable(RobotMotor *m, uint32_t now) {
  m->speed = (RobotSpeed){1000,200,300,500,0,500};
  m->drive = m->param_io = m->param_step = 0;
  m->verify_enabled = false;
  m->enable_after_stop = true;
  m->stop_submitted = false;
  m->command = (RsCommand){0};
  phase(m, MOTOR_STOP_WAIT, now);
}
bool MotorNetwork_Enable(MotorNetwork *n, uint8_t id, uint32_t now) {
  return MotorNetwork_EnableDrive(n, id, 0, now);
}
bool MotorNetwork_EnableDrive(MotorNetwork *n, uint8_t id, uint8_t drive, uint32_t now) {
  if (!n || n->fault_latched || n->host_controlled || id < 1 || id > ROBOT_MOTOR_COUNT)
    return false;
  RobotMotor *m = &n->motors[id - 1];
  if (!(n->fsm.required & (1U << (id - 1))) || n->fsm.pending)
    return false;
  /* Check the mode before the implicit standby -> DEBUG transition. Only
     already-confirmed DEBUG permits arming a moving idle motor. */
  bool debug = !drive && n->fsm.state == BOARD_FSM_DEBUG_RESERVED;
  if (!(debug ? idle_ready(m, now) : stationary_idle(m, now)))
    return false;
  if (drive && ((drive != 2 && drive != 5) ||
                n->rc_owns_modes || fabsf(m->measured_position) > 12.0f))
    return false;
  for (unsigned j = 0; j < ROBOT_MOTOR_COUNT; ++j)
    if ((drive || n->motors[j].drive) && n->motors[j].phase != MOTOR_IDLE)
      return false;
  /* Existing explicit single-node tuning entry. Enter DEBUG only from a
     standby group whose expected nodes still have fresh readbacks. */
  if (!n->rc_owns_modes && n->fsm.state == BOARD_FSM_ZERO_TORQUE && readable(n, now) == n->fsm.required) {
    BoardFsm_Request(&n->fsm, BOARD_FSM_DEBUG_RESERVED, now);
    BoardFsm_Step(&n->fsm, now, readable(n, now));
  }
  if (n->fsm.state != BOARD_FSM_DEBUG_RESERVED)
    return false;
  n->disarm_confirmed = false;
  start_enable(m, now);
  m->drive = drive;
  m->current_limit = RsMotor_CurrentLimit(robot_motor_config[id - 1].model);
  m->iq_seen = false;
  m->origin = m->measured_position;
  m->confirmed_ref = drive == 5 ? m->origin : 0;
  return true;
}
bool MotorNetwork_Disable(MotorNetwork *n, uint8_t id, uint32_t now) {
  if (!n || n->fault_latched || n->host_controlled || id < 1 || id > ROBOT_MOTOR_COUNT)
    return false;
  RobotMotor *m = &n->motors[id - 1];
  if (!(addressed(n) & (1U << (id - 1)))) return false;
  if (n->fsm.target == BOARD_FSM_DAMPING)
    return MotorNetwork_RequestMode(n, BOARD_FSM_ZERO_TORQUE, n->mode_source, now);
  if (m->phase == MOTOR_IDLE)
    return true;
  n->stop_generation++; /* Cancel any in-flight control before normal disable.
                         */
  m->enable_after_stop = false;
  m->stop_submitted = false;
  m->command = (RsCommand){0};
  phase(m, MOTOR_STOP_WAIT, now);
  return true;
}
static bool command_allowed(const MotorNetwork *n, uint8_t id, const RsCommand *c) {
  if (!n || n->fault_latched || id < 1 || id > ROBOT_MOTOR_COUNT || !c ||
      !(addressed(n) & (1U << (id - 1))))
    return false;
  const RobotMotor *m = &n->motors[id - 1];
  CanFrame f;
  if (m->drive || m->phase != MOTOR_ACTIVE ||
      fabsf(c->velocity) > (m->speed.mit ? m->speed.mit / 1000.f : 1.f) ||
      !RsMotor_Command(&robot_motor_config[id - 1], c, &f))
    return false;
  /* Also bound initial/observed impedance error. These are commissioning
     guards, not a certified torque limit; the plant and quantization still
     matter. */
  float effort = fabsf(c->torque) +
                 c->kp * fabsf(c->position - m->feedback.position) +
                 c->kd * fabsf(c->velocity - m->feedback.velocity);
  return effort <= RsMotor_TorqueLimit(robot_motor_config[id - 1].model);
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
  n->stop_generation++;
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
      m->command = damping_command(m, true, n->damping_kd_milli);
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

/* Native references are signed milli-rad/s or milli-rad relative to the
   measured origin. Zero never means "go to mechanical zero". */
int32_t MotorNetwork_Milli(float f) {
  if (!isfinite(f))
    return 0;
  double d = (double)f * 1000.0;
  if (d > 2147483647.0)
    return INT32_MAX;
  if (d < -2147483648.0)
    return INT32_MIN;
  return (int32_t)d;
}

uint8_t MotorNetwork_TryDrive(MotorNetwork *n, uint8_t id, uint8_t drive, int16_t milli, uint32_t now) {
  if (!n || id < 1 || id > ROBOT_MOTOR_COUNT || !(addressed(n) & (1U << (id-1)))) return DRIVE_BAD_ID;
  if (n->fault_latched) return DRIVE_LOCKED;
  if (n->host_controlled) return DRIVE_WRONG_OWNER;
  if (n->fsm.pending || n->fsm.state != BOARD_FSM_DEBUG_RESERVED) return DRIVE_FSM;
  RobotMotor *m = &n->motors[id-1];
  if ((drive != 2 && drive != 5) || drive != m->drive) return DRIVE_MODE;
  if (!m->enable_after_stop) return DRIVE_NOT_ENABLED;
  if (m->phase == MOTOR_IDLE || m->phase == MOTOR_FAULT) return DRIVE_PHASE;
  if (m->phase != MOTOR_ACTIVE) return milli == 0 ? 0 : DRIVE_HANDSHAKE;
  if (!m->feedback_seen) return DRIVE_NO_FB;
  if (now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS) return DRIVE_STALE_FB;
  if (now - m->command_ms > ROBOT_COMMAND_LEASE_MS) return DRIVE_LEASE;
  float ref = milli / 1000.0f;
  if (drive == 2) {
    if (milli < -(int)m->speed.velocity || milli > m->speed.velocity) return DRIVE_SPEED;
    m->command.velocity = ref;
  } else {
    if (milli < -1000 || milli > 1000) return DRIVE_TRAVEL;
    if (!isfinite(m->origin) || !isfinite(m->feedback.position)) return DRIVE_INVALID_POSITION;
    /* Use the same quantization as NODE before adding the signed wire offset. */
    int64_t error = (int64_t)MotorNetwork_Milli(m->origin) + milli -
                    MotorNetwork_Milli(m->feedback.position);
    if (error < -1000 || error > 1000) return DRIVE_TRACKING;
    m->command.position = m->origin + ref;
  }
  m->command_ms = now;
  return 0;
}
bool MotorNetwork_SetDrive(MotorNetwork *n, uint8_t id, uint8_t drive, int16_t milli, uint32_t now) {
  return MotorNetwork_TryDrive(n,id,drive,milli,now) == 0;
}

static uint32_t float_bits(float v) {
  uint32_t raw;
  memcpy(&raw, &v, sizeof(raw));
  return raw;
}
static uint16_t drive_ref(const RobotMotor *m) {
  return m->drive == 5 ? 0x7016 : 0x700A;
}
/* Write and verify four volatile parameters before enable. After enable
   re-read those parameters, the run mode and the watchdog. */
enum { DRIVE_SETUP_COUNT = 4, DRIVE_VERIFY_COUNT = DRIVE_SETUP_COUNT + 2,
       CSP_GAIN_COUNT = 3 };
static uint16_t drive_param(const RobotMotor *m, RsModel model, uint32_t *raw) {
  switch (m->param_step) {
  case 0: *raw = float_bits(RsMotor_TorqueLimit(model)); return 0x700B;
  case 1: *raw = float_bits(m->current_limit); return 0x7018;
  case 2: *raw = float_bits((m->drive == 5 ? m->speed.csp : m->speed.accel) / 1000.f);
          return m->drive == 5 ? 0x7017 : 0x7022;
  case 3: *raw = float_bits(m->drive == 5 ? m->origin : 0); return drive_ref(m);
  case DRIVE_SETUP_COUNT: *raw = m->drive; return 0x7005;
  default: *raw = ROBOT_DEVICE_WATCHDOG; return 0x7028;
  }
}
static bool matching(uint16_t index, uint32_t raw, uint32_t expected) {
  if (index == 0x7005 || index == 0x7028) return raw == expected;
  float actual, desired;
  memcpy(&actual, &raw, 4);
  memcpy(&desired, &expected, 4);
  return isfinite(actual) && fabsf(actual-desired) <= (index == 0x7016 ? .0005f : .00001f);
}

void MotorNetwork_OnFrame(MotorNetwork *n, uint8_t bus, const CanFrame *f) {
  if (!n || !f || !f->extended || f->remote || !CanFrame_IsValid(f))
    return;
  uint8_t id = (uint8_t)(f->id >> 8);
  const RsMotorConfig *cfg = RsMotor_Find(bus, id);
  if (!cfg || !(addressed(n) & (1U << (id - 1))))
    return;
  RobotMotor *m = &n->motors[id - 1];
  uint32_t now = f->timestamp_ms;
  RsFeedback fb;
  if (RsMotor_Feedback(cfg, f, &fb)) {
    m->feedback = fb;
    m->feedback_ms = now;
    m->feedback_seen = true;
    m->rx_count++;
    if (fb.faults) {
      if (!n->fault_latched) n->stop_bits = fb.faults;
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_MOTOR_FAULT, id);
      return;
    }
    if (n->fault_latched) {
      if (fb.mode == 0 && m->stop_submitted && due(now, m->stop_sent_ms))
        n->stop_pending &= (uint16_t) ~(1U << (id - 1));
      return;
    }
    // Independent measured-torque trip. Keep fault priority and stop ACKs above.
    const float feedback_limit = RsMotor_TorqueLimit(cfg->model);
    if ((fb.mode == 2 || m->phase == MOTOR_ACTIVE) &&
        (!isfinite(fb.torque) || feedback_limit <= 0 ||
         fabsf(fb.torque) > feedback_limit)) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FEEDBACK_TORQUE, id);
      return;
    }
    bool group_disarm = n->fsm.pending && (n->fsm.target == BOARD_FSM_ZERO_TORQUE ||
                                           n->fsm.target == BOARD_FSM_DEBUG_RESERVED);
    /* At millisecond resolution an older frame may share the submit timestamp.
       Keep retrying the stop until a later frame confirms this group request. */
    bool stopped = m->stop_submitted && fb.mode == 0 && due(now, m->stop_sent_ms) &&
                   (!group_disarm || now != m->stop_sent_ms);
    if (m->phase == MOTOR_STOP_WAIT && stopped) {
      if (!m->enable_after_stop && m->drive && m->verify_enabled) {
        m->pending_ref = m->drive == 5 ? fb.position : 0;
        m->param_io = 0;
        m->verify_enabled = false;
        phase(m, MOTOR_ZERO, now);
        return;
      }
      if (!m->enable_after_stop) m->drive = 0;
      phase(m, m->enable_after_stop ? MOTOR_MODE_WRITE : MOTOR_IDLE, now);
    }
    else if (m->phase == MOTOR_ENABLE_WAIT && fb.mode == 2 &&
             due(now, m->phase_ms)) {
      if (m->drive) {
        m->verify_enabled = true;
        m->param_step = 0;
        m->param_io = 1;
        phase(m, MOTOR_ZERO, now);
        return;
      }
      phase(m, MOTOR_ACTIVE, now);
      if (!(n->host_controlled & (1U << (id - 1)))) m->command_ms = now;
    } else if (m->phase == MOTOR_ACTIVE && fb.mode != 2)
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_MODE_LOST, id);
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
    /* Retain type-21 fault bits until reset, even if the drive clears them
       before the next round-robin NODE report. Warnings remain live. */
    if (!n->fault_latched) m->fault_word = 0;
    m->warning_word = 0;
    for (unsigned i = 0; i < 4; i++) {
      m->fault_word |= (uint32_t)f->data[i] << (8 * i);
      m->warning_word |= (uint32_t)f->data[4 + i] << (8 * i);
    }
    if (m->fault_word)
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_MOTOR_FAULT, id);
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
  /* RS10P end axes CSP: read gains while disabled, interleave Iq reads
     with verified target writes. Never write a gain or Iq register. */
  if ((id == 7 || id == 14) && m->drive == 5 && m->enable_after_stop &&
      due(now, m->query_ms) &&
      ((m->phase == MOTOR_ZERO && !m->verify_enabled && m->param_step >= DRIVE_SETUP_COUNT &&
        m->param_step < DRIVE_SETUP_COUNT + CSP_GAIN_COUNT && m->param_io == 2) ||
       (m->phase == MOTOR_ACTIVE && m->param_io == 4))) {
    bool iq = m->phase == MOTOR_ACTIVE;
    uint16_t reg = iq ? 0x701A : 0x701E + (m->param_step - DRIVE_SETUP_COUNT);
    if (!RsMotor_ReadReply(cfg, f, reg, &raw)) return;
    float val;
    memcpy(&val, &raw, 4);
    if (((f->id >> 16) & 255U) || !isfinite(val) ||
        (iq ? fabsf(val) > m->current_limit : val < 0 || val > 200)) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_PARAM, id);
      return;
    }
    if (iq) {
      m->iq = val;
      m->iq_ms = now;
      m->iq_seen = true;
      m->param_io = 0;
    } else {
      m->gains[m->param_step - DRIVE_SETUP_COUNT] = val;
      if (++m->param_step == DRIVE_SETUP_COUNT + CSP_GAIN_COUNT) {
        m->param_io = 0;
        phase(m, MOTOR_ENABLE, now);
      } else m->param_io = 1;
    }
    return;
  }
  if (m->drive && m->param_io == 2 && due(now, m->query_ms) &&
      (m->phase == MOTOR_ZERO || m->phase == MOTOR_ACTIVE)) {
    uint32_t expected = float_bits(m->pending_ref);
    uint16_t index = m->phase == MOTOR_ZERO && m->enable_after_stop ? drive_param(m, cfg->model, &expected) : drive_ref(m);
    if (!RsMotor_ReadReply(cfg, f, index, &raw)) return;
    if (((f->id >> 16) & 255U) || !matching(index, raw, expected)) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_PARAM, id);
      return;
    }
    m->param_io = 0;
    if (!m->enable_after_stop) {
      m->drive = 0;
      phase(m, MOTOR_IDLE, now);
      if (n->fsm.pending && (n->fsm.target == BOARD_FSM_ZERO_TORQUE ||
                             n->fsm.target == BOARD_FSM_DEBUG_RESERVED)) {
        BoardFsm_Step(&n->fsm, now, 1U << (id-1));
        if (!n->fsm.pending && n->fsm.state == BOARD_FSM_ZERO_TORQUE)
          n->disarm_confirmed = true;
      }
    } else if (m->phase == MOTOR_ACTIVE) {
      m->confirmed_ref = m->pending_ref;
      if ((id == 7 || id == 14) && m->drive == 5) m->param_io = 3;
    } else if (++m->param_step == (m->verify_enabled ? DRIVE_VERIFY_COUNT : DRIVE_SETUP_COUNT)) {
      if (m->verify_enabled) {
        m->command = (RsCommand){.position = m->drive == 5 ? m->origin : 0};
        m->command_ms = now;
        phase(m, MOTOR_ACTIVE, now);
      } else if ((id == 7 || id == 14) && m->drive == 5) m->param_io = 1;
      else phase(m, MOTOR_ENABLE, now);
    } else if (m->verify_enabled) m->param_io = 1;
    return;
  }
  if (m->phase == MOTOR_MODE_WAIT && due(now, m->phase_ms) &&
      RsMotor_ReadReply(cfg, f, 0x7005, &raw)) {
    if (((f->id >> 16) & 255U) || raw != m->drive)
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_MODE_READBACK, id);
    else
      phase(m, MOTOR_WD_WRITE, now);
  } else if (m->phase == MOTOR_WD_WAIT && due(now, m->phase_ms) &&
             RsMotor_ReadReply(cfg, f, 0x7028, &raw)) {
    if (((f->id >> 16) & 255U) || raw != ROBOT_DEVICE_WATCHDOG)
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_WATCHDOG_READBACK, id);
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
  if (m->drive && (m->phase == MOTOR_ZERO || m->phase == MOTOR_ACTIVE)) {
    if (m->param_io == 2 || m->param_io == 4) return false;
    if (m->enable_after_stop && (c->id == 7 || c->id == 14) && m->drive == 5 &&
        ((m->phase == MOTOR_ZERO && !m->verify_enabled && m->param_step >= DRIVE_SETUP_COUNT) ||
         (m->phase == MOTOR_ACTIVE && m->param_io == 3))) {
      bool iq = m->phase == MOTOR_ACTIVE;
      f = RsMotor_Read(c->id, iq ? 0x701A : 0x701E + (m->param_step - DRIVE_SETUP_COUNT));
      if (!send(ctx, c->bus, &f, now)) return false;
      m->param_io = iq ? 4 : 2;
      m->query_ms = now;
      m->next_tx_ms = now + 5;
      return true;
    }
    uint32_t raw = 0;
    uint16_t index = drive_ref(m);
    if (!m->enable_after_stop) raw = float_bits(m->pending_ref);
    else if (m->phase == MOTOR_ZERO) index = drive_param(m, c->model, &raw);
    else if (!m->param_io) {
      m->pending_ref = m->drive == 5 ? m->command.position : m->command.velocity;
      raw = float_bits(m->pending_ref);
    }
    f = m->param_io ? RsMotor_Read(c->id, index) : RsMotor_WriteU32(c->id, index, raw);
    if (!send(ctx, c->bus, &f, now)) return false;
    if (++m->param_io == 2) m->query_ms = now;
    m->next_tx_ms = now + 5;
    return true;
  }
  switch (m->phase) {
  case MOTOR_STOP_WAIT:
    f = RsMotor_Simple(c->id, 4);
    break;
  case MOTOR_MODE_WRITE:
    f = RsMotor_WriteU32(c->id, 0x7005, m->drive);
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
    m->last_damping_kd = m->command.kd;
    if (!(n->damping_sent & (1U << i))) {
      n->damping_sent |= 1U << i;
      n->damping_sent_ms[i] = now;
    }
  }
  if (next != m->phase)
    phase(m, next, now);
  m->next_tx_ms =
      now + (m->phase == MOTOR_STOP_WAIT ? 50U : ROBOT_CONTROL_PERIOD_MS);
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
      const RsCommand damping = damping_command(m, n->damping_takeover, n->damping_kd_milli);
      if ((m->command_ms != n->mode_lease_ms || m->command.kd != damping.kd) &&
          !set_command(n, i + 1, &damping, n->mode_lease_ms)) {
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_EFFORT, i + 1);
        return;
      }
    }
  }
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
    RobotMotor *m = &n->motors[i];
    if ((n->host_controlled & (1U << i)) && now - m->command_ms > ROBOT_COMMAND_LEASE_MS) {
      MotorNetwork_StopAllCode(n, now, MOTOR_STOP_HOST_LEASE, i + 1);
      return;
    }
    if (m->phase == MOTOR_ACTIVE) {
      bool stale_feedback = !m->feedback_seen ||
                            now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS;
      bool stale_command = now - m->command_ms > ROBOT_COMMAND_LEASE_MS;
      float effort = fabsf(m->command.torque) +
                     m->command.kp *
                         fabsf(m->command.position - m->feedback.position) +
                     m->command.kd *
                         fabsf(m->command.velocity - m->feedback.velocity);
      if (m->drive && (m->param_io == 2 || m->param_io == 4) && now - m->query_ms > 60U)
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_PARAM, i+1);
      else if ((m->drive && (fabsf(m->feedback.position-m->origin) > (m->drive == 5 ? 1.01f : .51f) ||
                             fabsf(m->feedback.velocity) > m->speed.native_feedback / 1000.f)) ||
               (!m->drive && m->speed.feedback &&
                fabsf(m->feedback.velocity) > m->speed.feedback / 1000.f))
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_TRAVEL, i+1);
      else if (stale_feedback)
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_FEEDBACK_AGE,
                                 (uint8_t)(i + 1));
      else if (stale_command)
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_COMMAND_AGE,
                                 (uint8_t)(i + 1));
      else if (!(effort <= RsMotor_TorqueLimit(robot_motor_config[i].model)))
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
void MotorNetwork_Step(MotorNetwork *n, uint32_t now, RobotMotorSend send,
                       void *ctx) {
  if (!n || !send)
    return;
  MotorNetwork_CheckSafety(n, now);
  for (unsigned bus = 2; bus <= 3; bus++) {
    unsigned b = bus - 2, start = b * 7;
    bool sent = false;
    for (unsigned k = 0; k < 7; k++) {
      unsigned slot = (n->cursor[b] + k) % 7, i = start + slot;
      if (!(addressed(n) & (1U << i))) continue;
      RobotMotor *m = &n->motors[i];
      if (!due(now, m->next_tx_ms))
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
        n->cursor[b] = (uint8_t)((slot + 1) % 7);
        break;
      }
    }
    if (sent || n->fault_latched || !due(now, n->next_poll_ms[b]))
      continue;
    /* Independent round-robin: active TX must not rewind idle reads. */
    for (unsigned k = 0; k < 7; k++) {
      unsigned slot = (n->poll_cursor[b] + k) % 7, i = start + slot;
      if (!(addressed(n) & (1U << i))) continue;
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
        n->poll_cursor[b] = (uint8_t)((slot + 1) % 7);
        n->next_poll_ms[b] = now + 5;
      }
      break;
    }
  }
}
