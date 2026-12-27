#include "Communicate/robot_link.h"
#include <math.h>
#include <string.h>
static uint16_t u16(const uint8_t *p) {
  return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static uint32_t u32(const uint8_t *p) {
  return (uint32_t)u16(p) | ((uint32_t)u16(p + 2) << 16);
}
static void w16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void w32(uint8_t *p, uint32_t v) {
  w16(p, (uint16_t)v);
  w16(p + 2, (uint16_t)(v >> 16));
}
static bool due(uint32_t n, uint32_t t) { return (int32_t)(n - t) >= 0; }
uint16_t RobotLink_Crc(const uint8_t *p, uint16_t size) {
  uint16_t c = 0xffff;
  for (unsigned i = 0; i < size; i++) {
    c ^= (uint16_t)p[i] << 8;
    for (unsigned k = 0; k < 8; k++)
      c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1);
  }
  return c;
}
static bool emit(RobotLink *l, unsigned type, uint32_t seq, const uint8_t *p,
                 uint16_t len, RobotLinkWrite write, void *ctx) {
  uint8_t b[ROBOT_LINK_MAX_PACKET] = {'R', '4', 1, (uint8_t)type};
  w16(b + 4, len);
  w32(b + 6, seq);
  w32(b + 10, l->token);
  if (len)
    memcpy(b + 14, p, len);
  w16(b + 14 + len, RobotLink_Crc(b, (uint16_t)(14 + len)));
  return write(ctx, b, (uint16_t)(16 + len));
}
static uint16_t active_controls(const RobotLink *l, const MotorNetwork *n) {
  uint16_t mask = l->controlled;
  for (unsigned i = 0; mask && i < ROBOT_MOTOR_COUNT; i++)
    if (n->motors[i].phase == MOTOR_IDLE)
      mask &= (uint16_t)~(1U << i);
  return mask;
}
/* A monitor has no output to lose on a reconnect or transport error. */
static bool link_driving(const RobotLink *l, const MotorNetwork *n) {
  return active_controls(l, n) ||
         (n->fsm.target == BOARD_FSM_DAMPING && n->mode_source == MODE_LINK);
}
static bool explicit_disarm(const MotorNetwork *n) {
  return n->fsm.target == BOARD_FSM_ZERO_TORQUE && n->fsm.state != BOARD_FSM_SELF_CHECK &&
         (n->fsm.pending || n->disarm_confirmed);
}
void RobotLink_Init(RobotLink *l, const uint8_t uid[12], uint32_t seed) {
  memset(l, 0, sizeof(*l));
  memcpy(l->uid, uid, 12);
  l->seed = seed;
  l->selected = 1;
}
/* Release old targets before processing in-flight UART traffic. A pending
   group disarm still needs real stop feedback and keeps its own deadlines. */
static void retire_debug(RobotLink *l, const MotorNetwork *n, uint32_t now) {
  if (l->controlled && (n->damping_takeover || explicit_disarm(n))) {
    l->controlled = 0;
    l->next_state = now;
  }
}
void RobotLink_TransportFault(RobotLink *l, MotorNetwork *n, uint32_t now) {
  retire_debug(l, n, now);
  l->bad_frames++;
  l->used = 0;
  if (link_driving(l, n))
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_TRANSPORT, 0);
}
enum {
  SET_REASON_OK = 0,
  SET_REASON_SIZE,
  SET_REASON_MASK,
  SET_REASON_LATCHED,
  SET_REASON_COMMAND,
  SET_REASON_PHASE,
  SET_REASON_HANDSHAKE,
  SET_REASON_NOT_SEEN,
  SET_REASON_AGE,
  SET_REASON_EFFORT,
  SET_REASON_APPLY
};
/* Last rejected batch, reported once in an R14_DEBUG frame before StopAll. */
static uint8_t set_reason, set_motor;
static int32_t set_effort_milli;
static bool set_fail(uint8_t reason, unsigned index, float effort) {
  set_reason = reason;
  set_motor = (uint8_t)(index + 1U);
  float scaled = isfinite(effort) ? effort * 1000.0f : 0;
  set_effort_milli = scaled > 32767.0f ? 32767 :
                     scaled < -32768.0f ? -32768 : (int32_t)scaled;
  return false;
}
static bool batch(MotorNetwork *n, uint16_t controlled, const uint8_t *p, uint16_t size,
                  uint32_t now) {
  if (size < 2)
    return set_fail(SET_REASON_SIZE, 0, 0);
  uint16_t mask = u16(p);
  if (!mask || (mask & ~(controlled & n->fsm.required)))
    return set_fail(SET_REASON_MASK, 0, 0);
  if (n->fault_latched)
    return set_fail(SET_REASON_LATCHED, 0, 0);
  if (size != 2 + 10 * __builtin_popcount(mask))
    return set_fail(SET_REASON_SIZE, 0, 0);
  RsCommand commands[ROBOT_MOTOR_COUNT];
  unsigned offset = 2;
  /* Validate the WHOLE batch before committing any target. */
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++)
    if (mask & (1U << i)) {
      float v[5];
      for (unsigned k = 0; k < 5; k++)
        v[k] = (float)(int16_t)u16(p + offset + 2 * k) / 1000.0f;
      offset += 10;
      commands[i] = (RsCommand){v[0], v[1], v[2], v[3], v[4]};
      RobotMotor *m = &n->motors[i];
      if (!RsMotor_CommandValid(&commands[i]))
        return set_fail(SET_REASON_COMMAND, i, 0);
      if (m->phase == MOTOR_ACTIVE) {
        float effort = RsMotor_EstimatedEffort(&commands[i], &m->feedback);
        if (!m->feedback_seen)
          return set_fail(SET_REASON_NOT_SEEN, i, effort);
        if (now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS)
          return set_fail(SET_REASON_AGE, i, effort);
        if (!(effort <= ROBOT_MAX_ESTIMATED_EFFORT_NM))
          return set_fail(SET_REASON_EFFORT, i, effort);
      } else {
        if (m->phase == MOTOR_IDLE || m->phase == MOTOR_FAULT ||
            !m->enable_after_stop)
          return set_fail(SET_REASON_PHASE, i, 0);
        for (unsigned k = 0; k < 5; k++)
          if (v[k] != 0.0f)
            return set_fail(SET_REASON_HANDSHAKE, i, 0);
      }
    }
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++)
    if ((mask & (1U << i)) && n->motors[i].phase == MOTOR_ACTIVE)
      if (!MotorNetwork_SetCommand(n, (uint8_t)(i + 1), &commands[i], now))
        return set_fail(SET_REASON_APPLY, i, 0);
  return true;
}
static void debug_frame(RobotLink *l, MotorNetwork *n, uint32_t now,
                        uint8_t kind, RobotLinkWrite write, void *ctx) {
  uint8_t d[10] = {0};
  uint8_t reason = kind == 1U ? n->stop_reason : set_reason;
  uint8_t motor = kind == 1U ? n->stop_motor : set_motor;
  RobotMotor *m = motor >= 1 && motor <= ROBOT_MOTOR_COUNT ? &n->motors[motor - 1] : NULL;
  d[0] = kind;
  d[1] = reason;
  d[2] = motor;
  d[3] = m ? (uint8_t)m->phase : 0xffU;
  w16(d + 4, m ? (uint16_t)(now - m->feedback_ms) : 0);
  w16(d + 6, m ? (uint16_t)(now - m->command_ms) : 0);
  w16(d + 8, kind == 2U ? (uint16_t)(int16_t)set_effort_milli : 0);
  (void)emit(l, R14_DEBUG, now, d, sizeof(d), write, ctx);
}
static void process(RobotLink *l, MotorNetwork *n, uint32_t now,
                    RobotLinkWrite write, void *ctx) {
  const uint8_t *b = l->bytes, *p = b + 14;
  uint16_t len = u16(b + 4);
  uint32_t seq = u32(b + 6), token = u32(b + 10);
  uint8_t type = b[3];
  bool ok = false;
  retire_debug(l, n, now);
  if (type == R14_STOP && !len) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_REQUEST, 0);
    l->controlled = 0;
    ok = true;
  } else if (type == R14_HELLO && !len && token) {
    if (!l->session || token != l->host_nonce) {
      /* A new client must never inherit a running controller. */
      if (link_driving(l, n))
        MotorNetwork_StopAllCode(n, now, MOTOR_STOP_NEW_SESSION, 0);
      l->seed = l->seed * 1664525U + 1013904223U + now + token;
      l->token = l->seed ? l->seed : 1;
      l->host_nonce = token;
      l->sequence = 0;
      l->controlled = 0;
      l->session = true;
    }
    l->host_ms = now;
    uint8_t info[28];
    w32(info, l->host_nonce);
    memcpy(info + 4, l->uid, 12);
    w32(info + 16, 160000000);
    w32(info + 20, ROBOT_LINK_SIGNATURE);
    w16(info + 24, ROBOT_COMMAND_LEASE_MS);
    w16(info + 26, 200);
    (void)emit(l, R14_INFO, seq, info, 28, write, ctx);
    return;
  } else if (l->session && token == l->token && seq != 0 &&
             (int32_t)(seq - l->sequence) > 0) {
    l->sequence = seq;
    bool disarming = explicit_disarm(n);
    bool old_debug = type == R14_SET || type == R14_DISABLE ||
                     (type == R14_ENABLE && (!disarming || n->fsm.pending || n->rc_owns_modes));
    if (((n->damping_takeover || disarming) && old_debug) ||
        (disarming && type == R14_KEEP_DAMPING)) {
      /* After a confirmed disarm without RC, an explicit ENABLE is new.
         Never replay a retired target or treat it as a failed active SET. */
      uint8_t ack[3] = {type, R14_ACK_RETIRED, len == 1 ? p[0] : 0};
      l->rejected++;
      (void)emit(l, R14_ACK, seq, ack, sizeof(ack), write, ctx);
      return;
    }
    if (type == R14_PING && !len)
      ok = true;
    else if (type == R14_ENABLE && len == 1 && p[0] >= 1 && p[0] <= ROBOT_MOTOR_COUNT) {
      ok = MotorNetwork_Enable(n, p[0], now);
      if (ok) {
        l->controlled |= (uint16_t)(1U << (p[0] - 1));
        l->selected = p[0];
      }
    } else if (type == R14_DISABLE && len == 1) {
      ok = p[0] >= 1 && p[0] <= ROBOT_MOTOR_COUNT && (l->controlled & (1U << (p[0] - 1))) &&
           MotorNetwork_Disable(n, p[0], now);
      /* Keep ownership until STOP_WAIT has actually confirmed idle. */
    } else if (type == R14_SELECT && len == 1 && p[0] >= 1 && p[0] <= ROBOT_MOTOR_COUNT) {
      l->selected = p[0];
      ok = true;
    } else if (type == R14_SET_KD && len == 2) {
      ok = !l->controlled && MotorNetwork_SetDampingKd(n, u16(p), now);
      if (ok) l->next_state = now; /* Send a fresh readback after the ACK. */
    } else if (type == R14_MODE && len == 1) {
      ok = MotorNetwork_RequestMode(n, (BoardFsmMode)p[0], MODE_LINK, now);
      retire_debug(l, n, now);
    } else if (type == R14_KEEP_DAMPING && !len) {
      ok = MotorNetwork_KeepDamping(n, MODE_LINK, now);
    } else if (type == R14_SET) {
      ok = batch(n, l->controlled, p, len, now);
      if (!ok) {
        debug_frame(l, n, now, 2, write, ctx);
        if (active_controls(l, n))
          MotorNetwork_StopAllCode(n, now, MOTOR_STOP_SET_REJECT, set_motor);
      }
    }
    if (ok)
      l->host_ms = now;
  }
  if (!ok)
    l->rejected++;
  if (type != R14_PING && type != R14_SELECT && (type != R14_KEEP_DAMPING || !ok) && (type != R14_SET || !ok)) {
    uint8_t ack[3] = {type, ok ? 0 : 1, len == 1 ? p[0] : 0};
    (void)emit(l, R14_ACK, seq, ack, 3, write, ctx);
  }
}
void RobotLink_Feed(RobotLink *l, MotorNetwork *n, uint8_t byte, uint32_t now,
                    RobotLinkWrite write, void *ctx) {
  if (l->used && now - l->partial_ms > 50) {
    l->bad_frames++;
    l->used = 0;
  }
  if (!l->used)
    l->partial_ms = now;
  l->bytes[l->used++] = byte;
  for (;;) {
    if (l->used < 2)
      return;
    if (l->bytes[0] != 'R' || l->bytes[1] != '4' ||
        (l->used >= 3 && l->bytes[2] != 1)) {
      memmove(l->bytes, l->bytes + 1, --l->used);
      continue;
    }
    if (l->used < 6)
      return;
    uint16_t len = u16(l->bytes + 4);
    if (len > ROBOT_LINK_MAX_PAYLOAD) {
      l->bad_frames++;
      memmove(l->bytes, l->bytes + 1, --l->used);
      continue;
    }
    uint16_t total = (uint16_t)(16 + len);
    if (l->used < total)
      return;
    if (RobotLink_Crc(l->bytes, (uint16_t)(total - 2)) !=
        u16(l->bytes + total - 2)) {
      l->bad_frames++;
      memmove(l->bytes, l->bytes + 1, --l->used);
      continue;
    }
    process(l, n, now, write, ctx);
    l->used -= total;
    memmove(l->bytes, l->bytes + total, l->used);
  }
}
static uint16_t age(uint32_t now, uint32_t then, bool seen) {
  uint32_t a = now - then;
  return !seen || a > 65534 ? 65535 : (uint16_t)a;
}
static int32_t milli(float f) {
  if (!isfinite(f))
    return 0;
  double d = (double)f * 1000.0;
  if (d > 2147483647.0)
    return INT32_MAX;
  if (d < -2147483648.0)
    return INT32_MIN;
  return (int32_t)d;
}
static void node(RobotLink *l, MotorNetwork *n, unsigned i, uint32_t now,
                 RobotLinkWrite write, void *ctx) {
  RobotMotor *m = &n->motors[i];
  const RsMotorConfig *c = &robot_motor_config[i];
  uint8_t b[46] = {
      c->id, c->bus,           (uint8_t)c->model,  (uint8_t)m->phase,
      0,     m->feedback.mode, m->feedback.faults, 0};
  bool active = m->phase == MOTOR_ACTIVE;
  b[4] = (m->position_seen ? 1 : 0) | (m->velocity_seen ? 2 : 0) |
         (m->feedback_seen ? 4 : 0) | (active ? 8 : 0);
  w32(b + 8,
      (uint32_t)milli(active ? m->feedback.position : m->measured_position));
  w32(b + 12,
      (uint32_t)milli(active ? m->feedback.velocity : m->measured_velocity));
  w32(b + 16, (uint32_t)milli(m->feedback.torque));
  w16(b + 20, (uint16_t)(milli(m->feedback.temperature) / 100));
  const float v[5] = {m->command.position, m->command.velocity,
                      m->command.torque, m->command.kp, m->command.kd};
  for (unsigned k = 0; k < 5; k++)
    w16(b + 22 + 2 * k, (uint16_t)(int16_t)milli(v[k]));
  w16(b + 32, age(now, m->feedback_ms, m->feedback_seen));
  w16(b + 34, age(now, m->position_ms, m->position_seen));
  w32(b + 36, m->fault_word);
  w32(b + 40, m->warning_word);
  w16(b + 44, age(now, m->velocity_ms, m->velocity_seen));
  (void)emit(l, R14_NODE, now, b, sizeof(b), write, ctx);
}
/* Pack both buses in one frame so their timestamps match. Preserve the
   original seven-axis wire layout, including the local pending bit mask. */
static void rate_frame(RobotLink *l, const MotorNetwork *n, uint32_t now,
                       RobotLinkWrite write, void *ctx) {
  enum { RATE_SIZE = 76 };
  _Static_assert(ROBOT_MOTORS_PER_BUS == 7 && ROBOT_MOTOR_BUSES == 2, "RATE topology");
  _Static_assert(2 * RATE_SIZE <= ROBOT_LINK_MAX_PAYLOAD, "Dual RATE too large");
  bool dual = n->fsm.required == ROBOT_ALL_MASK;
  uint8_t data[2 * RATE_SIZE];
  unsigned buses = dual ? 2U : 1U;
  for (unsigned b = 0; b < buses; ++b) {
    const MotorRate *r = &n->rates[b];
    uint8_t *rate = data + b * RATE_SIZE;
    w16(rate, ROBOT_CONTROL_HZ);
    w16(rate + 2, r->pending);
    w32(rate + 4, r->missed);
    w32(rate + 8, r->deferred);
    w32(rate + 12, r->max_gap_us);
    w32(rate + 16, r->max_late_us);
    for (unsigned i = 0; i < ROBOT_MOTORS_PER_BUS; ++i) {
      w32(rate + 20 + i * 4, r->sent[i]);
      w32(rate + 48 + i * 4, n->motors[b * ROBOT_MOTORS_PER_BUS + i].rx_count);
    }
  }
  (void)emit(l, dual ? R14_DUAL_RATE : R14_RATE, now, data, buses * RATE_SIZE, write, ctx);
}

void RobotLink_Step(RobotLink *l, MotorNetwork *n, const RobotLinkHealth *h,
                    uint32_t now, RobotLinkWrite write, void *ctx) {
  retire_debug(l, n, now);
  l->controlled = active_controls(l, n);
  if (l->session && l->controlled && now - l->host_ms > ROBOT_LINK_HOST_MS) {
    MotorNetwork_StopAllCode(n, now, MOTOR_STOP_HOST_LEASE, 0);
    l->controlled = 0; /* Keep telemetry alive to report the latched stop. */
  }
  if (!l->session)
    return;
  if (n->fault_latched && !l->latched_reported) {
    l->latched_reported = true;
    debug_frame(l, n, now, 1, write, ctx);
  }
  if (due(now, l->next_node)) {
    node(l, n, l->cursor, now, write, ctx);
    l->cursor = (l->cursor + 1) % ROBOT_MOTOR_COUNT;
    l->next_node = now + 10;
  }
  if (due(now, l->next_selected)) {
    node(l, n, l->selected - 1U, now, write, ctx);
    l->next_selected = now + 40;
  }
  if (due(now, l->next_state)) {
    uint8_t mode[9] = {(uint8_t)n->fsm.state, (uint8_t)n->fsm.target,
                       n->fsm.pending, (uint8_t)n->fsm.fault};
    w16(mode + 4, n->fsm.required);
    w16(mode + 6, n->fsm.acks);
    mode[8] = (n->disarm_confirmed ? 1U : 0U) | (n->rc_owns_modes ? 2U : 0U);
    (void)emit(l, R14_FSM, now, mode, sizeof(mode), write, ctx);
    uint8_t kd[2];
    w16(kd, n->damping_kd_milli);
    (void)emit(l, R14_KD, now, kd, sizeof(kd), write, ctx);
    rate_frame(l, n, now, write, ctx);
    /* CAN_ACTIVITY shares the following STATE timestamp, even on FSM14. */
    const CanActivityReport *a = &h->activity;
    uint8_t activity[30];
    w32(activity, a->idle);
    w32(activity + 4, a->rx);
    w32(activity + 8, a->tx);
    w32(activity + 12, a->invalid);
    w32(activity + 16, a->gaps);
    w32(activity + 20, a->errors);
    w16(activity + 24, a->peak_permille);
    activity[26] = a->tec;
    activity[27] = a->rec;
    activity[28] = a->last_lec;
    activity[29] = a->flags;
    (void)emit(l, R14_CAN_ACTIVITY, now, activity, sizeof(activity), write, ctx);

    uint8_t b[95];
    w32(b, now);
    b[4] = n->fault_latched;
    w16(b + 5, n->stop_pending);
    w32(b + 7, h->rejected + l->rejected);
    w32(b + 11, h->overruns);
    w32(b + 15, l->bad_frames);
    w32(b + 19, h->bms_valid);
    w32(b + 23, h->power_valid);
    w32(b + 27, h->bms_mv);
    w32(b + 31, h->power_mv);
    unsigned off = 35;
    for (unsigned bus = 0; bus < 3; bus++)
      for (unsigned k = 0; k < 5; k++, off += 4)
        w32(b + off, h->can[bus][k]);
    (void)emit(l, R14_STATE, now, b, sizeof(b), write, ctx);
    l->next_state = now + 200;
  }
}
