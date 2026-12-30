#include "Modules/motor_network.h"
#include "dual_device_reader.h"
#include "dual_test_frames.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static CanFrame response(uint8_t id, uint8_t type, uint32_t now) {
  return (CanFrame){.extended = true,
                    .dlc = 8,
                    .timestamp_ms = now,
                    .id = ((uint32_t)type << 24) | ((uint32_t)id << 8) |
                          ROBOT_HOST_ID};
}
static CanFrame parameter(uint8_t id, uint16_t index, uint32_t raw,
                          uint32_t now) {
  CanFrame f = response(id, 17, now);
  f.data[0] = (uint8_t)index;
  f.data[1] = (uint8_t)(index >> 8);
  for (unsigned j = 0; j < 4; j++) {
    f.data[4 + j] = (uint8_t)(raw >> (8 * j));
  }
  return f;
}
static CanFrame feedback(uint8_t id, unsigned mode, unsigned faults,
                         uint32_t now) {
  CanFrame f = response(id, 2, now);
  f.id |= (mode << 22) | (faults << 16);
  for (unsigned i = 0; i < 6; i += 2) {
    f.data[i] = 0x7F;
    f.data[i + 1] = 0xFF;
  }
  f.data[6] = 1;
  f.data[7] = 44;
  return f;
}
typedef struct {
  uint8_t bus;
  CanFrame frame;
} Sent;
static Sent sent[32];
static unsigned count, controls, stops, enables;
static bool busy;
static bool send(void *ctx, uint8_t bus, const CanFrame *f, uint32_t now) {
  (void)ctx;
  (void)now;
  if (busy)
    return false;
  assert(count < 32);
  assert(bus == 2 || bus == 3);
  assert(RsMotor_Find(bus, (uint8_t)f->id));
  sent[count++] = (Sent){bus, *f};
  if (f->id >> 24 == 1)
    controls++;
  if (f->id >> 24 == 3)
    enables++;
  if (f->id >> 24 == 4)
    stops++;
  return true;
}
static bool motor_running[15];
static bool corrupt_wd;
static void simulate_except(MotorNetwork *n, uint32_t now, uint8_t silent_id) {
  count = 0;
  MotorNetwork_Step(n, now, send, NULL);
  for (unsigned i = 0; i < count; i++) {
    CanFrame request = sent[i].frame, f;
    uint8_t id = (uint8_t)request.id;
    assert(id >= 1 && id <= 14 && sent[i].bus == (id <= 7 ? 2 : 3));
    assert(n->fsm.required & (1U << (id - 1)));
    uint8_t type = (uint8_t)(request.id >> 24);
    if (type == 17) {
      uint16_t index =
          (uint16_t)request.data[0] | ((uint16_t)request.data[1] << 8);
      f = parameter(
          id, index,
          index == 0x7028 ? (corrupt_wd ? 0 : ROBOT_DEVICE_WATCHDOG) : 0, now);
    } else {
      if (type == 3)
        motor_running[id] = true;
      if (type == 4)
        motor_running[id] = false;
      f = feedback(id, motor_running[id] ? 2 : 0, 0, now);
    }
    if (id != silent_id) MotorNetwork_OnFrame(n, sent[i].bus, &f);
  }
}
static void simulate(MotorNetwork *n, uint32_t now) {
  simulate_except(n, now, 0);
}
static void codec(void) {
  unsigned rs00 = 0, rs10 = 0;
  for (unsigned i = 0; i < 14; i++) {
    const RsMotorConfig *m = &robot_motor_config[i];
    assert(m->id == i + 1);
    assert(m->bus == (i < 7 ? 2 : 3));
    if (m->model == RS_MODEL_00)
      rs00++;
    else
      rs10++;
    assert(!RsMotor_Find(m->bus == 2 ? 3 : 2, m->id));
  }
  assert(rs00 == 6 && rs10 == 8);
  CanFrame a, b;
  RsCommand c = {.velocity = 1, .torque = 1, .kp = 5, .kd = 1};
  assert(RsMotor_Command(&robot_motor_config[0], &c, &a));
  assert(RsMotor_Command(&robot_motor_config[3], &c, &b));
  assert(a.id != b.id);
  assert(memcmp(a.data + 2, b.data + 2, 2) != 0);
  assert(a.data[4] == 2 && a.data[5] == 143); /* 5 / 500 * 65535 truncation */
  c.velocity = NAN;
  assert(!RsMotor_Command(&robot_motor_config[0], &c, &a));
  c.velocity = 33.f;
  assert(!RsMotor_Command(&robot_motor_config[0], &c, &a));
  CanFrame f = feedback(4, 2, 8, 1);
  RsFeedback fb;
  assert(RsMotor_Feedback(&robot_motor_config[3], &f, &fb));
  assert(fb.mode == 2 && fb.faults == 8 && fb.temperature == 30);
  f.id = (f.id & ~255U) | 0xFE;
  assert(!RsMotor_Feedback(&robot_motor_config[3], &f, &fb));
  f = parameter(4, 0x7028, 4000, 1);
  uint32_t raw;
  assert(RsMotor_ReadReply(&robot_motor_config[3], &f, 0x7028, &raw) &&
         raw == 4000);
  f.remote = true;
  assert(!RsMotor_ReadReply(&robot_motor_config[3], &f, 0x7028, &raw));
}
static void exercise(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, 0x3fff);
  memset(motor_running, 0, sizeof(motor_running));
  controls = stops = enables = 0;
  corrupt_wd = false;
  for (uint32_t t = 0; t < 500; t++)
    simulate(&n, t);
  assert(!controls && !stops &&
         !enables); /* cold boot is genuinely read-only */
  for (unsigned id = 1; id <= 14; id++)
    assert(MotorNetwork_Enable(&n, (uint8_t)id, 500));
  for (uint32_t t = 500; t < 1500; t++) {
    for (unsigned id = 1; id <= 14; id++)
      if (n.motors[id - 1].phase == MOTOR_ACTIVE) {
        RsCommand c = {0};
        assert(MotorNetwork_SetCommand(&n, (uint8_t)id, &c, t));
      }
    simulate(&n, t);
    assert(!n.fault_latched);
  }
  for (unsigned i = 0; i < 14; i++)
    assert(n.motors[i].phase == MOTOR_ACTIVE);
  assert(enables == 14 && controls > 1000);
  /* Expired command lease -> global fault; no more type 1, all 14 stop. */
  for (uint32_t t = 1500; t < 1700; t++)
    simulate(&n, t);
  assert(n.fault_latched && n.stop_pending == 0);
  unsigned before = controls;
  for (uint32_t t = 1700; t < 1800; t++)
    simulate(&n, t);
  assert(controls == before);
  assert(!MotorNetwork_Enable(&n, 1, 1800));
}
static void negative(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, 0x3fff);
  corrupt_wd = true;
  memset(motor_running, 0, sizeof(motor_running));
  enables = 0;
  for (uint32_t t = 0; t < 500; t++)
    simulate(&n, t);
  assert(!MotorNetwork_Enable(&n, 0, 500));
  assert(!MotorNetwork_Enable(&n, 15, 500));
  assert(MotorNetwork_Enable(&n, 1, 500));
  busy = true;
  count = 0;
  MotorNetwork_Step(&n, 500, send, NULL);
  assert(!n.motors[0].stop_submitted);
  CanFrame f = feedback(1, 0, 0, 500);
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(n.motors[0].phase == MOTOR_STOP_WAIT);
  busy = false;
  for (uint32_t t = 501; t < 750; t++)
    simulate(&n, t);
  assert(n.stop_reason == MOTOR_STOP_WATCHDOG_READBACK && n.stop_motor == 1);
  assert(n.fault_latched && !enables); /* watchdog mismatch never enables */
  MotorNetwork_Init(&n, 0, 0x3fff);
  f = feedback(1, 0, 8, 1);
  MotorNetwork_OnFrame(&n, 3, &f);
  assert(!n.fault_latched); /* wrong bus ignored */
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(n.stop_reason == MOTOR_STOP_MOTOR_FAULT && n.stop_bits == 8);
  assert(n.fault_latched); /* magnetic encoder fault stops peers */
  MotorNetwork_Init(&n, 0, ROBOT_LEG7_MASK);
  f = response(5, 21, 2);
  f.data[0] = 4;
  MotorNetwork_OnFrame(&n, 2, &f);
  f.data[0] = 0;
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(n.fault_latched && n.stop_reason == MOTOR_STOP_MOTOR_FAULT);
  assert(n.stop_motor == 5 && n.motors[4].fault_word == 4);
  MotorNetwork_Init(&n, 0, 0x3fff);
  n.motors[0].phase = MOTOR_ACTIVE;
  n.motors[0].feedback_seen = true;
  n.motors[0].feedback_ms = 10;
  n.motors[0].command_ms = 110;
  MotorNetwork_CheckSafety(&n, 111);
  assert(n.fault_latched); /* feedback loss */
  f = feedback(1, 0, 0, 112);
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(n.stop_pending ==
         0x3FFF); /* queued stop-mode feedback is not a stop acknowledgement */
  count = 0;
  MotorNetwork_Step(&n, 112, send, NULL);
  assert(n.motors[0].stop_submitted);
  f.timestamp_ms = 111;
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(n.stop_pending &
         1U); /* feedback predating the actual stop submission */
  f.timestamp_ms = 112;
  MotorNetwork_OnFrame(&n, 2, &f);
  assert(!(n.stop_pending & 1U));
  MotorNetwork_Init(&n, 0, 0x3fff);
  n.motors[0].phase = MOTOR_MODE_WAIT;
  n.motors[0].phase_ms = 0xFFFFFF00U;
  MotorNetwork_CheckSafety(&n, 50);
  assert(n.fault_latched); /* uint32 ms wrap */
}

static bool device_send(void *ctx, const CanFrame *f, uint32_t now) {
  (void)ctx;
  (void)now;
  assert(f->extended ? !f->remote : (f->remote && f->dlc == 0));
  return true;
}
static void integrated(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, 0x3fff);
  DualDeviceReader d;
  ReaderConfig b = {.kind = READER_BMS,
                    .power_id = 0xAA,
                    .bms_rtr_dlc = 0,
                    .max_attempts = 2,
                    .bms_crc_order = BYTE_ORDER_BIG,
                    .power_status_order = BYTE_ORDER_BIG,
                    .timeout_ms = 700,
                    .interval_ms = 200,
                    .stale_ms = 10000};
  ReaderConfig p = b;
  p.kind = READER_POWER;
  assert(DualDeviceReader_InitWithDelay(&d, &b, &p, 0, 3000));
  corrupt_wd = false;
  busy = false;
  memset(motor_running, 0, sizeof(motor_running));
  for (uint32_t t = 0; t < 15000; t++) {
    if (t == 500)
      for (unsigned id = 1; id <= 14; id++)
        assert(MotorNetwork_Enable(&n, (uint8_t)id, t));
    for (unsigned id = 1; id <= 14; id++)
      if (n.motors[id - 1].phase == MOTOR_ACTIVE) {
        RsCommand c = {0};
        assert(MotorNetwork_SetCommand(&n, (uint8_t)id, &c, t));
      }
    simulate(&n, t);
    assert(!n.fault_latched);
    DualDeviceReader_Step(&d, t, device_send, NULL);
    assert(!(d.bms.pending && d.power.pending));
    DeviceReader *r = d.bms.pending     ? &d.bms
                      : d.power.pending ? &d.power
                                        : NULL;
    if (r) {
      CanFrame f = dual_test_reply(r->config.kind, r->query_index, t);
      assert(DeviceReader_OnFrame(r, &f) >= 0);
    }
    if (t < 3000)
      assert(d.bms.stats.tx_submitted == 0 && d.power.stats.tx_submitted == 0);
  }
  assert(d.bms.valid_mask == 0x1F &&
         d.power.valid_mask == POWER_ALL_FRESH_MASK);
  assert(d.bms.stats.timeouts == 0 && d.power.stats.timeouts == 0);
  for (unsigned i = 0; i < 14; i++)
    assert(n.motors[i].phase == MOTOR_ACTIVE);
}

/* Real protocol encoder/decoder and scheduler, with simulated drives on both buses. */
static void group_modes(void) {
  MotorNetwork n;
  corrupt_wd = busy = false;
  memset(motor_running, 0, sizeof motor_running);
  MotorNetwork_Init(&n, 0, 0x3fff);
  assert(!MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_LOCAL, 0));
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_ZERO_TORQUE && !n.disarm_confirmed);
  assert(!MotorNetwork_KeepDamping(&n, MODE_LOCAL, 200));
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_LOCAL, 200));
  assert(!MotorNetwork_KeepDamping(&n, MODE_LINK, 200));
  assert(!MotorNetwork_Enable(&n, 2, 200));
  for (uint32_t t = 200; t < 500; t++) {
    if (t % 40 == 0) assert(MotorNetwork_KeepDamping(&n, MODE_LOCAL, t));
    simulate(&n, t);
    assert(!n.fault_latched);
  }
  assert(n.fsm.state == BOARD_FSM_DAMPING && n.fsm.acks == 0x3fff);
  for (unsigned i = 0; i < 14; i++) {
    const RobotMotor *m = &n.motors[i];
    assert(m->phase == MOTOR_ACTIVE && m->command.kd == 0.60f);
    assert(!m->command.kp && !m->command.velocity && !m->command.torque && !m->command.position);
  }
  assert(!MotorNetwork_SetCommand(&n, 1, &(RsCommand){.torque = 1}, 500));
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_ZERO_TORQUE, MODE_LOCAL, 500));
  assert(n.fsm.pending && !MotorNetwork_KeepDamping(&n, MODE_LOCAL, 501));
  for (uint32_t t = 500; t < 650; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_ZERO_TORQUE && n.disarm_confirmed);
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_LOCAL, 650));
  simulate(&n, 650);
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_ZERO_TORQUE, MODE_LINK, 651));
  for (uint32_t t = 651; t < 800; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_ZERO_TORQUE && n.disarm_confirmed);
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_LINK, 800));
  for (uint32_t t = 800; t <= 901; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_FAULT && n.stop_reason == MOTOR_STOP_COMMAND_AGE);
  assert(!MotorNetwork_KeepDamping(&n, MODE_LINK, 902));
  assert(!MotorNetwork_RequestMode(&n, BOARD_FSM_DEBUG_RESERVED, MODE_LOCAL, 902));

  /* A real ID14 is required: a second reply from ID1 cannot fill its bit. */
  MotorNetwork_Init(&n, UINT32_MAX - 399, 0x2001);
  CanFrame f = parameter(1, 0x7019, 0, UINT32_MAX - 390);
  MotorNetwork_OnFrame(&n, 2, &f);
  f.data[0] = 0x1b;
  MotorNetwork_OnFrame(&n, 2, &f);
  MotorNetwork_CheckSafety(&n, UINT32_MAX - 380);
  assert(n.fsm.pending && n.fsm.acks == 1);
  /* ID14 replies after ID1's 500 ms freshness window, before the deadline. */
  f = parameter(14, 0x7019, 0, 300);
  MotorNetwork_OnFrame(&n, 3, &f);
  f.data[0] = 0x1b;
  MotorNetwork_OnFrame(&n, 3, &f);
  MotorNetwork_CheckSafety(&n, 300);
  assert(n.fsm.pending && n.fsm.acks == 0x2000);
  MotorNetwork_CheckSafety(&n, 500);
  assert(n.fault_latched && n.fsm.fault == BOARD_FSM_SELF_CHECK_TIMEOUT);
}

static void bench_missing_stop(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, 0x007f);
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  assert(!MotorNetwork_Enable(&n, 8, 200));
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_ZERO_TORQUE, MODE_LOCAL, 200));
  for (uint32_t t = 200; t < 500; t++) simulate_except(&n, t, 7);
  assert(n.fsm.pending && n.fsm.acks == 0x003f && !n.disarm_confirmed);
  for (uint32_t t = 500; t < 550; t++) simulate_except(&n, t, 7);
  assert(n.fault_latched && n.stop_motor == 7 && n.stop_reason == MOTOR_STOP_HANDSHAKE);
  assert(n.stop_pending & (1U << 6));
}

/* Mixed running/coasting group, real handshake and CAN encoders. */
static void moving_takeover(uint16_t members) {
  MotorNetwork n;
  memset(motor_running, 0, sizeof motor_running);
  corrupt_wd = busy = false;
  MotorNetwork_Init(&n, 0, members);
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  n.motors[1].measured_velocity = -1.0f;
  assert(!MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_RC, 200));
  assert(!MotorNetwork_Enable(&n, 2, 200));
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DEBUG_RESERVED, MODE_RC, 200));
  assert(!MotorNetwork_Enable(&n, 2, 200)); /* Still waiting for confirmed DEBUG. */
  for (uint32_t t = 200; t < 300; t++) simulate(&n, t);
  assert(!n.fsm.pending && n.fsm.state == BOARD_FSM_DEBUG_RESERVED);
  n.motors[1].measured_velocity = -4.0f;
  RobotHostBatch batch = {.received_ms = 300, .mask = 2};
  MotorNetwork probe = n;
  RobotMotor *moving = &probe.motors[1];
  moving->velocity_seen = false;
  assert(!MotorNetwork_Enable(&probe, 2, 300) && !MotorNetwork_HostBatch(&probe, &batch, 300));
  moving->velocity_seen = true;
  moving->fault_word = 1;
  assert(!MotorNetwork_Enable(&probe, 2, 300) && !MotorNetwork_HostBatch(&probe, &batch, 300));
  moving->fault_word = 0;
  assert(!MotorNetwork_EnableDrive(&probe, 2, 2, 300));
  assert(!MotorNetwork_EnableDrive(&probe, 2, 5, 300));
  moving->command = (RsCommand){.torque=.25f, .kp=1, .kd=.5f};
  assert(MotorNetwork_Enable(&probe, 2, 300));
  assert(moving->phase == MOTOR_STOP_WAIT && moving->enable_after_stop);
  assert(!moving->command.torque && !moving->command.kp && !moving->command.kd);
  assert(!MotorNetwork_SetCommand(&probe, 2, &(RsCommand){.torque=.1f}, 300));
  batch.mask = members == 0x7f ? 1 : 0x2001;
  for (uint32_t t = 300; t < 1000; t++) {
    if (t % 20 == 0) {
      batch.received_ms = t;
      if (t >= 500) batch.motor[0] = (RsCommand){.position=.1f, .kp=1, .torque=.25f};
      assert(MotorNetwork_HostBatch(&n, &batch, t));
    }
    simulate(&n, t);
  }
  RobotMotor *a = &n.motors[0];
  assert(a->phase == MOTOR_ACTIVE && a->command.torque == .25f && a->velocity_ms < 500);
  a->feedback.velocity = 25.0f;
  n.motors[1].measured_velocity = -4.0f;
  if (members == 0x3fff) n.motors[13].feedback.velocity = -10;
  MotorNetwork bad = n;
  bad.motors[1].position_ms = 200;
  assert(!MotorNetwork_RequestMode(&bad, BOARD_FSM_DAMPING, MODE_RC, 1000));
  assert(bad.host_controlled == batch.mask && bad.motors[0].command.torque == .25f);
  bad = n;
  bad.motors[0].feedback_ms = 899;
  assert(!MotorNetwork_RequestMode(&bad, BOARD_FSM_DAMPING, MODE_RC, 1000));
  MotorNetwork_CheckSafety(&bad, 1000);
  assert(bad.stop_reason == MOTOR_STOP_FEEDBACK_AGE);
  bad = n;
  bad.motors[1].feedback.faults = 1;
  assert(!MotorNetwork_RequestMode(&bad, BOARD_FSM_DAMPING, MODE_RC, 1000));

  for (uint8_t drive = 2; drive <= 5; drive += 3) {
    bad = n;
    bad.motors[0].drive = drive;
    assert(!MotorNetwork_RequestMode(&bad, BOARD_FSM_DAMPING, MODE_RC, 1000));
    assert(!bad.damping_takeover && bad.motors[0].command.torque == .25f);
  }
  uint32_t generation = n.stop_generation;
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_RC, 1000));
  assert(n.stop_generation == generation + 1 && !n.host_controlled);
  assert(n.fsm.pending && !n.fsm.acks && !n.damping_sent);
  assert(!MotorNetwork_HostBatch(&n, &batch, 1000));
  assert(!MotorNetwork_SetCommand(&n, 1, &batch.motor[0], 1000));
  assert(a->phase == MOTOR_ACTIVE && a->command.kd > 0 && a->command.kd <= .1f);
  assert(!a->command.position && !a->command.velocity && !a->command.torque && !a->command.kp);
  assert(n.motors[1].phase == MOTOR_STOP_WAIT && n.motors[1].enable_after_stop);
  float previous = 0;
  unsigned frames = 0;
  for (uint32_t t = 1000; t < 1300; ++t) {
    if (t % 20 == 0) assert(MotorNetwork_KeepDamping(&n, MODE_RC, t));
    float speed = t < 1060 ? 25.0f : t < 1160 ? -7.0f : 0;
    a->feedback.velocity = speed;
    simulate(&n, t);
    assert(!n.fault_latched);
    for (unsigned j = 0; j < count; ++j) {
      uint8_t id = (uint8_t)sent[j].frame.id;
      if (!(batch.mask & (1U << (id - 1)))) continue;
      assert((sent[j].frame.id >> 24) == 1); /* No stop/re-enable for active axes. */
      if (id != 1) continue;
      float kd = a->command.kd;
      assert(kd > 0 && kd <= .60f && kd <= previous + .10001f && fabsf(kd*speed) <= 1.801f);
      assert(!a->command.position && !a->command.velocity && !a->command.torque && !a->command.kp);
      if (++frames == 1) assert(!(n.fsm.acks & 1)); /* Need a later M2. */
      previous = kd;
    }
  }
  assert(frames > 10 && previous == .60f);
  bad = n;
  bad.damping_kd_milli = 350;
  MotorNetwork_CheckSafety(&bad, 1300);
  assert(bad.motors[0].command.kd == .35f && !bad.fault_latched);
  bad = n;
  bad.damping_kd_milli = 800;
  MotorNetwork_CheckSafety(&bad, 1300);
  assert(bad.motors[0].command.kd == .60f && !bad.fault_latched);
  assert(!n.fsm.pending && n.fsm.state == BOARD_FSM_DAMPING && n.fsm.acks == members);
  assert(!MotorNetwork_HostBatch(&n, &batch, 1300));
  a->feedback.velocity = -25;
  MotorNetwork_CheckSafety(&n, 1300);
  assert(!n.fault_latched && a->command.kd < .1f);
  bad = n;
  bad.motors[0].feedback_ms = 1199;
  MotorNetwork_CheckSafety(&bad, 1300);
  assert(bad.stop_reason == MOTOR_STOP_FEEDBACK_AGE);
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_ZERO_TORQUE, MODE_RC, 1300));
  for (uint32_t t = 1300; t < 1500; t++) simulate(&n, t);
  assert(n.disarm_confirmed && !n.damping_takeover);
  n.motors[1].measured_velocity = -.2f;
  assert(!MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_RC, 1500));
}

static void all_active_takeover(uint16_t members) {
  MotorNetwork n;
  memset(motor_running, 0, sizeof motor_running);
  MotorNetwork_Init(&n, 0, members);
  for (uint32_t t = 0; t < 200; ++t) simulate(&n, t);
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DEBUG_RESERVED, MODE_RC, 200));
  for (uint32_t t = 200; t < 300; ++t) simulate(&n, t);
  RobotHostBatch b = {.mask = members};
  /* Moving members may arm in DEBUG, but the whole initial batch must be neutral. */
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i)
    n.motors[i].measured_velocity = i % 2 ? -8.0f : 8.0f;
  b.received_ms = 300;
  b.motor[6].torque = .25f;
  assert(!MotorNetwork_HostBatch(&n, &b, 300) && !n.host_controlled);
  b.motor[6].torque = 0;
  for (uint32_t t = 300; t < 600; ++t) {
    if (t == 500)
      for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i)
        b.motor[i] = (RsCommand){.velocity=.5f, .torque=.4f, .kp=1, .kd=.05f};
    if (t % 20 == 0) {
      b.received_ms = t;
      assert(MotorNetwork_HostBatch(&n, &b, t));
    }
    simulate(&n, t);
  }
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    if (!(members & (1U << i))) continue;
    assert(n.motors[i].phase == MOTOR_ACTIVE && n.motors[i].command.torque == .4f);
    n.motors[i].feedback.velocity = i % 2 ? -8.0f : 8.0f;
  }
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_RC, 600));
  uint16_t seen = 0;
  unsigned old_stops = stops, old_enables = enables;
  for (uint32_t t = 600; t < 650; ++t) {
    assert(!MotorNetwork_HostBatch(&n, &b, t));
    simulate(&n, t);
    for (unsigned j = 0; j < count; ++j) {
      uint8_t id = (uint8_t)sent[j].frame.id;
      uint16_t bit = 1U << (id - 1);
      if (!(members & bit)) continue; /* Optional CAN3 probe in FSM7. */
      CanFrame expected;
      RsCommand target = {.kd = (seen & bit) ? n.motors[id - 1].last_damping_kd : .10f};
      assert(target.kd > 0 && RsMotor_Command(&robot_motor_config[id - 1], &target, &expected));
      assert(sent[j].frame.id == expected.id && !memcmp(sent[j].frame.data, expected.data, 8));
      seen |= bit;
    }
  }
  assert(seen == members && n.fsm.acks == members && !n.fsm.pending);
  assert(n.fsm.state == BOARD_FSM_DAMPING && !n.fault_latched);
  assert(stops == old_stops && enables == old_enables);
}

static void host_batches(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, 0x7f);
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  RobotHostBatch b = {.mask = 0x7f, .received_ms = 200};
  assert(!MotorNetwork_HostBatch(&n, &b, 200)); /* No implicit switch to DEBUG. */
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DEBUG_RESERVED, MODE_LOCAL, 200));
  assert(!MotorNetwork_HostBatch(&n, &b, 200));
  for (uint32_t t = 200; t < 300; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_DEBUG_RESERVED && !n.fsm.pending);
  b.received_ms = n.fsm.entered_ms - 1;
  assert(!MotorNetwork_HostBatch(&n, &b, 300)); /* Queued before this mode. */
  b.received_ms = 300;
  b.mask |= 1U << 7;
  assert(!MotorNetwork_HostBatch(&n, &b, 300)); /* ID8 outside the bench. */
  b.mask = 0x7f;
  b.motor[6].torque = 0.1f;
  assert(!MotorNetwork_HostBatch(&n, &b, 300) && !n.host_controlled);
  b.motor[6].torque = 0;
  assert(MotorNetwork_HostBatch(&n, &b, 300));
  assert(n.host_controlled == 0x7f && !MotorNetwork_Enable(&n, 1, 300));
  MotorNetwork stalled = n;
  MotorNetwork_CheckSafety(&stalled, 401);
  assert(stalled.stop_reason == MOTOR_STOP_HOST_LEASE && !stalled.host_controlled);
  stalled = n;
  b.received_ms = 401;
  assert(!MotorNetwork_HostBatch(&stalled, &b, 401) && stalled.fault_latched);
  b.received_ms = 300;
  for (uint32_t t = 300; t < 520; t++) {
    if ((t - 300) % 20 == 0) {
      b.received_ms = t - 1; /* Dequeue time must not renew a buffered lease. */
      assert(MotorNetwork_HostBatch(&n, &b, t));
    }
    simulate(&n, t);
    assert(!n.fault_latched);
  }
  for (unsigned i = 0; i < 7; ++i) assert(n.motors[i].phase == MOTOR_ACTIVE);
  assert(!MotorNetwork_SetCommand(&n, 1, &b.motor[0], 520));
  assert(!MotorNetwork_Disable(&n, 1, 520));
  b.motor[0].torque = 0.25f;
  b.motor[6].kp = 6;
  b.received_ms = 519;
  assert(!MotorNetwork_HostBatch(&n, &b, 520));
  assert(n.motors[0].command.torque == 0 && n.motors[0].command_ms == 499);
  b.motor[6].kp = 0;
  assert(MotorNetwork_HostBatch(&n, &b, 520));
  assert(n.motors[0].command.torque == 0.25f && n.motors[0].command_ms == 519);
  MotorNetwork disarmed = n;
  assert(MotorNetwork_RequestMode(&disarmed, BOARD_FSM_ZERO_TORQUE, MODE_RC, 520));
  assert(!disarmed.host_controlled && !MotorNetwork_HostBatch(&disarmed, &b, 520));
  b.mask = 1; /* Continuing to address ID1 cannot keep omitted ID2 alive. */
  for (uint32_t t = 520; t < 620; t++) {
    b.received_ms = t;
    assert(MotorNetwork_HostBatch(&n, &b, t));
    simulate(&n, t);
  }
  simulate(&n, 620);
  assert(n.fault_latched && n.stop_reason == MOTOR_STOP_HOST_LEASE && n.stop_motor == 2);
}

static void leg_group(uint16_t members, uint8_t excluded, uint8_t missing) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, members);
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  assert(n.fsm.state == BOARD_FSM_ZERO_TORQUE);
  assert(n.damping_kd_milli == 600);
  assert(MotorNetwork_SetDampingKd(&n, 350, 200));
  CanFrame stray = feedback(excluded, 2, 1, 200);
  MotorNetwork_OnFrame(&n, excluded <= 7 ? 2 : 3, &stray);
  assert(!n.fault_latched && !n.motors[excluded - 1].feedback_seen);
  assert(!MotorNetwork_Enable(&n, excluded, 200));
  assert(MotorNetwork_RequestMode(&n, BOARD_FSM_DAMPING, MODE_LOCAL, 200));
  assert(!MotorNetwork_Disable(&n, excluded, 200));
  for (uint32_t t = 200; t < 500; t++) {
    if (t % 40 == 0) assert(MotorNetwork_KeepDamping(&n, MODE_LOCAL, t));
    simulate(&n, t);
  }
  assert(n.fsm.state == BOARD_FSM_DAMPING && n.fsm.acks == members);
  assert(!MotorNetwork_SetDampingKd(&n, 800, 500));
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i)
    if (members & (1U << i))
      assert(n.motors[i].command.kd == 0.35f);
  MotorNetwork_StopAll(&n, 500);
  assert(n.stop_pending == members);
  for (uint32_t t = 500; t < 600; t++) simulate(&n, t);
  assert(!n.stop_pending);
  MotorNetwork_Init(&n, 0, members);
  for (uint32_t t = 0; t < 1200; t++) simulate_except(&n, t, missing);
  assert(n.fault_latched && n.fsm.fault == BOARD_FSM_SELF_CHECK_TIMEOUT);
  assert(n.stop_pending == (1U << (missing - 1)));
}

static void poll_while_active(void) {
  MotorNetwork n;
  MotorNetwork_Init(&n, 0, ROBOT_LEG7_MASK);
  for (uint32_t t = 0; t < 200; t++) simulate(&n, t);
  assert(MotorNetwork_Enable(&n, 1, 200));
  for (uint32_t t = 200; t < 1500; t++) {
    if (n.motors[0].phase == MOTOR_ACTIVE && t % 20 == 0) {
      RsCommand neutral = {0};
      assert(MotorNetwork_SetCommand(&n, 1, &neutral, t));
    }
    simulate(&n, t);
    if (t < 400) continue;
    assert(!n.fault_latched && n.motors[0].phase == MOTOR_ACTIVE);
    for (unsigned j = 1; j < 7; ++j) {
      assert(t - n.motors[j].position_ms < 100);
      assert(t - n.motors[j].velocity_ms < 100);
    }
  }
  motor_running[1] = false;
}

static void feedback_limits(uint16_t mask) {
  for (unsigned id = 1; id <= 14; ++id) {
    if (!(mask & (1U << (id - 1)))) continue;
    bool small = id <= 3 || (id >= 8 && id <= 10);
    float limit = small ? 5.f : 14.f, range = small ? 14.f : 42.f;
    unsigned bus = id <= 7 ? 2 : 3;
    for (int sign = -1; sign <= 1; sign += 2) {
      MotorNetwork n;
      MotorNetwork_Init(&n, 0, mask);
      n.fsm.state = BOARD_FSM_DEBUG_RESERVED;
      n.fsm.pending = false;
      n.motors[id - 1].phase = MOTOR_ACTIVE;
      RsCommand cmd = {.torque = sign * limit};
      assert(MotorNetwork_SetCommand(&n, id, &cmd, 1));
      CanFrame wire;
      assert(RsMotor_Command(&robot_motor_config[id - 1], &cmd, &wire));
      double sent_nm = ((wire.id >> 8) & 0xffffU) * (2.0 * range) / 65535.0 - range;
      assert(sign * sent_nm <= limit && sign * sent_nm > limit - 2.0 * range / 65535.0);
      cmd.torque += sign * .001f;
      assert(!MotorNetwork_SetCommand(&n, id, &cmd, 1));
      cmd = (RsCommand){.torque = sign * (limit - .5f), .kp = 5.f, .position = .1f};
      assert(MotorNetwork_SetCommand(&n, id, &cmd, 1));
      cmd.kd = 1.f;
      cmd.velocity = .001f;
      assert(!MotorNetwork_SetCommand(&n, id, &cmd, 1));
      MotorNetwork_Init(&n, 0, mask);
      for (int step = -1; step <= 1; step += 2) {
        CanFrame f = feedback(id, 2, 0, step + 2);
        float torque = sign * (limit + step * .01f);
        unsigned raw = (unsigned)((torque + range) * 65535.f / (2 * range));
        f.data[4] = raw >> 8;
        f.data[5] = (uint8_t)raw;
        MotorNetwork_OnFrame(&n, bus, &f);
        assert(n.fault_latched == (step > 0));
      }
      assert(n.stop_pending == mask && n.stop_motor == id);
      CanFrame fault = feedback(id, 2, 8, 4);
      MotorNetwork_OnFrame(&n, bus, &fault);
      assert(n.stop_reason == MOTOR_STOP_FEEDBACK_TORQUE);
    }
  }
}
int main(void) {
  feedback_limits(ROBOT_LEG7_MASK);
  feedback_limits(0x3fff);
  poll_while_active();
  leg_group(0x0064, 1, 6);
  leg_group(0x2081, 9, 8);
  leg_group(0x2000, 1, 14);
  for (unsigned i=1; i<=7; ++i) leg_group(ROBOT_LEG7_MASK, 8, i);
  moving_takeover(0x007f);
  moving_takeover(0x3fff);
  all_active_takeover(0x007f);
  all_active_takeover(0x3fff);
  host_batches();
  group_modes();
  bench_missing_stop();
  codec();
  exercise();
  negative();
  integrated();
  puts("robot14 codec/topology/read-only/14-way handshake/deadman/faults PASS");
  return 0;
}
