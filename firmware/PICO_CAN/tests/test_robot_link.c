#include "Communicate/robot_link.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static RobotLink link;
static MotorNetwork network;
static uint32_t clock_ms = 100, sequence;
static uint8_t wire[ROBOT_LINK_MAX_PACKET], answer[ROBOT_LINK_MAX_PACKET];
static uint16_t answer_size;
static unsigned answers;
static uint16_t last_kd;
static unsigned rate_reports, dual_reports, activity_reports;
static void w16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void w32(uint8_t *p, uint32_t v) {
  w16(p, (uint16_t)v);
  w16(p + 2, (uint16_t)(v >> 16));
}
static uint32_t r32(const uint8_t *p) {
  return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}
static bool capture(void *ctx, const uint8_t *p, uint16_t size) {
  if (p[3] == R14_CAN_ACTIVITY) {
    assert(size == 46 && p[4] == 30 && !p[5] && r32(p + 6) == clock_ms);
    activity_reports++;
  }
  if (p[3] == R14_DUAL_RATE) {
    assert(size == 168 && p[4] == 152 && !p[5] && r32(p + 6) == clock_ms);
    for (unsigned b = 0; b < 2; ++b) {
      const uint8_t *data = p + 14 + b * 76;
      assert((data[0] | ((unsigned)data[1] << 8)) == 300);
      assert(r32(data + 44) == network.rates[b].sent[6]);
      assert(r32(data + 72) == network.motors[7 * b + 6].rx_count);
    }
    dual_reports++;
  }
  if (p[3] == R14_RATE) {
    assert(size == 92 && p[4] == 76 && !p[5]);
    assert((p[14] | ((unsigned)p[15] << 8)) == 300);
    assert(r32(p + 14 + 44) == network.rates[0].sent[6]);
    assert(r32(p + 14 + 72) == network.motors[6].rx_count);
    rate_reports++;
  }
  if (p[3] == R14_KD) {
    assert(size == 18 && p[4] == 2 && !p[5]);
    last_kd = p[14] | ((uint16_t)p[15] << 8);
  }
  if (ctx && (p[3] == R14_FSM || p[3] == R14_KD || p[3] == R14_CAN_ACTIVITY || p[3] == R14_DUAL_RATE)) {
    for (unsigned i = 0; i < size; i++) printf("%02x", p[i]);
    puts("");
  }
  assert(size <= sizeof(answer));
  memcpy(answer, p, size);
  answer_size = size;
  answers++;
  return true;
}
static void init(void) {
  const uint8_t uid[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
  MotorNetwork_Init(&network, 0, 0x3fff);
  for (unsigned i = 0; i < 14; i++) {
    network.motors[i].position_seen = network.motors[i].velocity_seen = true;
    network.motors[i].position_ms = network.motors[i].velocity_ms = 100;
  }
  MotorNetwork_CheckSafety(&network, 100);
  RobotLink_Init(&link, uid, 123);
  clock_ms = 100;
  sequence = 0;
  answers = 0;
}
static uint16_t make(unsigned type, const uint8_t *data, uint16_t size,
                     uint32_t token, uint32_t seq) {
  memset(wire, 0, sizeof(wire));
  wire[0] = 'R';
  wire[1] = '4';
  wire[2] = 1;
  wire[3] = (uint8_t)type;
  w16(wire + 4, size);
  w32(wire + 6, seq);
  w32(wire + 10, token);
  if (size)
    memcpy(wire + 14, data, size);
  w16(wire + 14 + size, RobotLink_Crc(wire, (uint16_t)(14 + size)));
  return (uint16_t)(16 + size);
}
static void feed(uint16_t size) {
  for (unsigned i = 0; i < size; i++)
    RobotLink_Feed(&link, &network, wire[i], clock_ms, capture, NULL);
}
static void command(unsigned type, const uint8_t *data, uint16_t size) {
  feed(make(type, data, size, link.token, ++sequence));
}
static void hello(uint32_t nonce) {
  feed(make(R14_HELLO, NULL, 0, nonce, 0));
  assert(link.session);
  assert(answer[3] == R14_INFO);
}
static void idle(unsigned id) {
  RobotMotor *m = &network.motors[id - 1];
  m->position_seen = m->velocity_seen = true;
  m->position_ms = m->velocity_ms = clock_ms;
}
static void active(unsigned id) {
  idle(id);
  if (network.fsm.state == BOARD_FSM_ZERO_TORQUE)
    assert(MotorNetwork_Enable(&network, id, clock_ms));
  RobotMotor *m = &network.motors[id - 1];
  m->phase = MOTOR_ACTIVE;
  m->feedback_seen = true;
  m->feedback_ms = m->command_ms = clock_ms;
  link.controlled |= (uint16_t)(1U << (id - 1));
}
static CanFrame feedback(unsigned id, unsigned mode, uint32_t ms) {
  CanFrame f = {.extended = true,
                .dlc = 8,
                .timestamp_ms = ms,
                .id = (2UL << 24) | (mode << 22) | (id << 8) | ROBOT_HOST_ID};
  for (unsigned i = 0; i < 6; i += 2) {
    f.data[i] = 0x7f;
    f.data[i + 1] = 0xff;
  }
  return f;
}
static bool sent(void *ctx, uint8_t bus, const CanFrame *f, uint32_t ms) {
  (void)ctx;
  (void)bus;
  (void)f;
  (void)ms;
  return true;
}
static void parser_tests(void) {
  init();
  assert(RobotLink_Crc((const uint8_t *)"123456789", 9) == 0x29b1);
  uint16_t size = make(R14_HELLO, NULL, 0, 7, 0);
  wire[size - 1] ^= 1;
  feed(size);
  assert(!link.session);
  size = make(R14_HELLO, NULL, 0, 7, 0);
  for (unsigned i = 0; i < size; i++) {
    feed(0);
    RobotLink_Feed(&link, &network, wire[i], clock_ms, capture, NULL);
  }
  assert(link.session);
  assert(answer_size == 44 && r32(answer + 14) == 7 &&
         r32(answer + 30) == 160000000 &&
         r32(answer + 34) == ROBOT_LINK_SIGNATURE);
  uint32_t token = link.token;
  hello(7);
  assert(link.token == token);
  assert(network.motors[0].phase == MOTOR_IDLE && !network.fault_latched);
  const uint8_t id = 1;
  idle(id);
  feed(make(R14_ENABLE, &id, 1, token + 1, 1));
  assert(network.motors[0].phase == MOTOR_IDLE);
  command(R14_ENABLE, &id, 1);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  unsigned rejected = link.rejected;
  feed(make(R14_ENABLE, &id, 1, token, sequence));
  assert(link.rejected == rejected + 1);
  /* Empty batches, mismatched count, unauthorized node, and nonzero during
   * handshake. */
  uint8_t batch[12] = {1, 0};
  command(R14_SET, batch, sizeof(batch));
  assert(!network.fault_latched);
  batch[2] = 1;
  command(R14_SET, batch, sizeof(batch));
  assert(network.fault_latched);
  init();
  hello(9);
  active(1);
  feed(make(R14_STOP, NULL, 0, 0, 0));
  assert(network.fault_latched && link.controlled == 0);
  init();
  hello(9);
  active(1);
  hello(10);
  assert(network.fault_latched);
  init();
  uint16_t n = make(R14_HELLO, NULL, 0, 22, 0);
  RobotLink_Feed(&link, &network, wire[0], 0, capture, NULL);
  clock_ms = 60;
  for (unsigned i = 1; i < n; i++)
    RobotLink_Feed(&link, &network, wire[i], clock_ms, capture, NULL);
  assert(!link.session);
  hello(22);
  assert(link.session);
}
static void lease_batch_tests(void) {
  init();
  hello(44);
  uint8_t b[142] = {0xff, 0x3f};
  for (unsigned id = 1; id <= 14; id++)
    active(id);
  for (unsigned step = 0; step < 100; step++) {
    clock_ms += 20;
    for (unsigned i = 0; i < 14; i++)
      network.motors[i].feedback_ms = clock_ms;
    command(R14_SET, b, sizeof(b));
    assert(!network.fault_latched);
    for (unsigned i = 0; i < 14; i++)
      assert(network.motors[i].command_ms == clock_ms);
    MotorNetwork_CheckSafety(&network, clock_ms);
  }
  /* Last entry invalid: even earlier axes must not get the new first target. */
  w16(b + 2, 100);
  w16(b + 132 + 8, 1001);
  uint32_t old = network.motors[0].command_ms;
  clock_ms++;
  command(R14_SET, b, sizeof(b));
  assert(network.fault_latched && network.motors[0].command_ms == old);
  init();
  hello(44);
  active(1);
  clock_ms += 101;
  command(R14_PING, NULL, 0);
  network.motors[0].feedback_ms = clock_ms;
  MotorNetwork_CheckSafety(&network, clock_ms);
  assert(network.fault_latched);
  init();
  hello(44);
  active(1);
  clock_ms += 151;
  RobotLinkHealth h = {0};
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(network.fault_latched &&
         link.session); /* Still reports STOP confirmation. */
  assert(answer[3] == R14_STATE && answer[18]);
  init();
  hello(44);
  active(1);
  RobotLink_TransportFault(&link, &network, clock_ms);
  assert(network.fault_latched);
}
static void disable_tests(void) {
  init();
  hello(55);
  active(1);
  uint8_t id = 1;
  command(R14_DISABLE, &id, 1);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  assert(network.abort_pending && !network.fault_latched);
  CanFrame f = feedback(1, 0, clock_ms);
  MotorNetwork_OnFrame(&network, 2, &f);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  MotorNetwork_Step(&network, ++clock_ms, sent, NULL);
  assert(network.motors[0].stop_submitted);
  f = feedback(1, 0, clock_ms - 1);
  MotorNetwork_OnFrame(&network, 2, &f);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  f = feedback(1, 0, clock_ms);
  MotorNetwork_OnFrame(&network, 2, &f);
  assert(network.motors[0].phase == MOTOR_IDLE);
  idle(1);
  network.motors[0].measured_velocity = 4.0f; /* Coasting in confirmed DEBUG. */
  command(R14_ENABLE, &id, 1);
  assert(answer[3] == R14_ACK && answer[15] == 0);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  command(R14_DISABLE, &id, 1);
  MotorNetwork_Step(&network, ++clock_ms, sent, NULL);
  f = feedback(1, 0, clock_ms);
  MotorNetwork_OnFrame(&network, 2, &f);
  assert(network.motors[0].phase == MOTOR_IDLE);
  active(1);
  command(R14_DISABLE, &id, 1);
  clock_ms += 301;
  MotorNetwork_CheckSafety(&network, clock_ms);
  assert(network.fault_latched);
}
static void damping_kd_protocol(void) {
  init();
  hello(777);
  uint8_t data[2];
  w16(data, 350);
  feed(make(R14_SET_KD, data, 2, link.token + 1, 1));
  assert(answer[15] && network.damping_kd_milli == 600);
  command(R14_SET_KD, data, 1);
  assert(answer[15] && network.damping_kd_milli == 600);
  link.controlled = 1;
  command(R14_SET_KD, data, 2);
  assert(answer[15] && network.damping_kd_milli == 600);
  link.controlled = 0;
  network.rc_owns_modes = true;
  link.next_state = clock_ms + 200;
  command(R14_SET_KD, data, 2);
  assert(answer[3] == R14_ACK && answer[14] == R14_SET_KD && !answer[15]);
  assert(r32(answer + 6) == sequence && network.damping_kd_milli == 350);
  assert(!network.mode_lease_ms && !link.controlled && network.rc_owns_modes);
  RobotLinkHealth h = {0};
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(last_kd == 350 && link.next_state == clock_ms + 200);
  w16(data, 351);
  command(R14_SET_KD, data, 2);
  assert(answer[15] && network.damping_kd_milli == 350 && !network.fault_latched);
}

static void telemetry_tests(bool dump) {
  init();
  hello(777);
  if (dump) {
    for (unsigned i = 0; i < answer_size; i++)
      printf("%02x", answer[i]);
    puts("");
  }
  idle(1);
  network.motors[0].measured_position = 1.25f;
  network.motors[0].measured_velocity = -0.1f;
  RobotLinkHealth h = {
      .bms_valid = 1, .bms_mv = 48000, .power_valid = 2, .power_mv = 47900};
  /* Capture selected NODE without STATE overwriting it. */
  link.next_state = 1000;
  link.next_node = 1000;
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(answer[3] == R14_NODE && answer_size == 62 &&
         r32(answer + 22) == 1250);
  if (dump) {
    for (unsigned i = 0; i < answer_size; i++)
      printf("%02x", answer[i]);
    puts("");
  }
  link.next_state = 0;
  link.next_node = 1000;
  link.next_selected = 1000;
  network.rc_owns_modes = true; /* Bit 1 alone must never imply a confirmed stop. */
  h.activity = (CanActivityReport){123456, 3456, 7890, 2, 3, 258, 382, 22, 11, 5, 2};
  activity_reports = 0;
  RobotLink_Step(&link, &network, &h, clock_ms, capture, dump ? &h : NULL);
  assert(activity_reports == 1);
  assert(answer[3] == R14_STATE && answer_size == 111);
  if (dump) {
    for (unsigned i = 0; i < answer_size; i++)
      printf("%02x", answer[i]);
    puts("");
  }
}
static void host_and_workbench(void) {
  init();
  hello(101);
  const uint8_t id = 1;
  command(R14_ENABLE, &id, 1);
  RobotHostBatch b = {.mask = 1, .received_ms = clock_ms};
  assert(!MotorNetwork_HostBatch(&network, &b, clock_ms));

  init();
  assert(MotorNetwork_RequestMode(&network, BOARD_FSM_DEBUG_RESERVED, MODE_RC, clock_ms));
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    MotorNetwork_Step(&network, ++clock_ms, sent, NULL);
    for (unsigned k = 0; k < ROBOT_MOTOR_COUNT; ++k) {
      CanFrame f = feedback(k + 1, 0, clock_ms);
      MotorNetwork_OnFrame(&network, robot_motor_config[k].bus, &f);
    }
  }
  b.received_ms = clock_ms;
  assert(MotorNetwork_HostBatch(&network, &b, clock_ms));
  hello(102); /* Attaching a read-only workbench while the host is driving. */
  command(R14_ENABLE, &id, 1);
  assert(!link.controlled && answer[15] == 1);
  uint8_t set[12] = {1, 0};
  command(R14_SET, set, sizeof(set));
  assert(answer[3] == R14_ACK && answer[15] == 1);
  assert(!network.fault_latched && network.host_controlled == 1);
  command(R14_STOP, NULL, 0);
  assert(network.fault_latched && !network.host_controlled);
}

static void damping_handover(void) {
  init();
  hello(103);
  active(1);
  network.motors[0].feedback.mode = 2;
  network.motors[0].feedback.velocity = 6;
  assert(MotorNetwork_RequestMode(&network, BOARD_FSM_DAMPING, MODE_RC, clock_ms));
  uint8_t old_set[12] = {1, 0};
  command(R14_SET, old_set, sizeof old_set);
  assert(!link.controlled && !network.fault_latched);
  assert(answer[3] == R14_ACK && answer[15] == R14_ACK_RETIRED);
  assert(network.motors[0].command.kd > 0);
  uint8_t id = 1;
  command(R14_DISABLE, &id, 1);
  assert(answer[15] == R14_ACK_RETIRED && network.fsm.target == BOARD_FSM_DAMPING);
  RobotLink_TransportFault(&link, &network, clock_ms);
  assert(!network.fault_latched);
  command(R14_STOP, NULL, 0);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_REQUEST);

  init();
  hello(104);
  active(1);
  network.motors[0].feedback.mode = 2;
  network.motors[0].feedback.velocity = -5;
  uint8_t mode = BOARD_FSM_DAMPING;
  command(R14_MODE, &mode, 1);
  assert(answer[15] == 0 && !link.controlled && network.damping_takeover);
  RobotLink_TransportFault(&link, &network, clock_ms);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_TRANSPORT);
}

static void observer_sessions(void) {
  for (RobotModeSource source = MODE_LOCAL; source <= MODE_RC; ++source) {
    init();
    hello(501);
    network.rc_owns_modes = source == MODE_RC;
    assert(MotorNetwork_RequestMode(&network, BOARD_FSM_DAMPING, source, clock_ms));
    uint32_t lease = network.mode_lease_ms;
    clock_ms += 20;
    hello(502);
    if (source == MODE_LINK) {
      assert(network.fault_latched && network.stop_reason == MOTOR_STOP_NEW_SESSION);
      continue;
    }
    assert(!network.fault_latched && network.fsm.target == BOARD_FSM_DAMPING);
    assert(!link.controlled && network.mode_lease_ms == lease);
    RobotLink_TransportFault(&link, &network, clock_ms);
    assert(!network.fault_latched);
    MotorNetwork_CheckSafety(&network, lease + ROBOT_COMMAND_LEASE_MS + 1);
    assert(network.stop_reason == MOTOR_STOP_COMMAND_AGE);
  }
}

static void rc_disarm_during_debug(void) {
  init();
  hello(503);
  active(1);
  network.rc_owns_modes = true;
  network.motors[0].command.torque = .25f;
  assert(MotorNetwork_RequestMode(&network, BOARD_FSM_ZERO_TORQUE, MODE_RC, clock_ms));
  uint8_t old_set[12] = {1, 0}, id = 1;
  w16(old_set + 6, 500);
  command(R14_SET, old_set, sizeof old_set);
  assert(!network.fault_latched && !link.controlled);
  assert(answer[3] == R14_ACK && answer[15] == R14_ACK_RETIRED);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT && !network.motors[0].command.torque);
  command(R14_DISABLE, &id, 1);
  assert(answer[15] == R14_ACK_RETIRED);
  command(R14_ENABLE, &id, 1);
  assert(answer[15] == R14_ACK_RETIRED && !network.motors[0].enable_after_stop);
  RobotLink_TransportFault(&link, &network, clock_ms);
  hello(504);
  assert(!network.fault_latched && network.fsm.pending && !network.disarm_confirmed);
  /* A silent motor must still trip the stop handshake timeout. */
  MotorNetwork_CheckSafety(&network, clock_ms + ROBOT_HANDSHAKE_MS + 1);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_HANDSHAKE);

  init();
  hello(505);
  active(1);
  assert(MotorNetwork_RequestMode(&network, BOARD_FSM_ZERO_TORQUE, MODE_RC, clock_ms));
  command(R14_STOP, NULL, 0);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_REQUEST);
}

static void superseded_keep_and_new_enable(void) {
  init();
  hello(506);
  uint8_t mode = BOARD_FSM_DAMPING;
  command(R14_MODE, &mode, 1);
  assert(!answer[15] && network.mode_source == MODE_LINK);
  assert(MotorNetwork_RequestMode(&network, BOARD_FSM_ZERO_TORQUE, MODE_LOCAL, ++clock_ms));
  uint32_t lease = network.mode_lease_ms;
  ++clock_ms;
  command(R14_KEEP_DAMPING, NULL, 0);
  assert(answer[15] == R14_ACK_RETIRED && network.mode_lease_ms == lease);
  for (unsigned tick = 0; tick < 12; ++tick) {
    MotorNetwork_Step(&network, ++clock_ms, sent, NULL);
    for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
      CanFrame f = feedback(i + 1, 0, clock_ms);
      MotorNetwork_OnFrame(&network, robot_motor_config[i].bus, &f);
    }
  }
  assert(network.disarm_confirmed && !network.fault_latched);
  uint8_t old_set[12] = {1, 0}, id = 1;
  command(R14_SET, old_set, sizeof old_set);
  assert(answer[15] == R14_ACK_RETIRED && !link.controlled);
  command(R14_ENABLE, &id, 1);
  assert(!answer[15] && link.controlled == 1 && network.motors[0].enable_after_stop);
}

static void mode_protocol(void) {
  init();
  hello(77);
  uint8_t mode = BOARD_FSM_DAMPING;
  feed(make(R14_MODE, &mode, 1, link.token + 1, 1));
  assert(network.fsm.target == BOARD_FSM_ZERO_TORQUE);
  command(R14_MODE, &mode, 1);
  assert(answer[3] == R14_ACK && answer[15] == 0 && network.fsm.pending);
  assert(network.fsm.target == BOARD_FSM_DAMPING);
  clock_ms += 50;
  command(R14_KEEP_DAMPING, NULL, 0);
  assert(network.mode_lease_ms == clock_ms);
  clock_ms += 101;
  command(R14_PING, NULL, 0);
  MotorNetwork_CheckSafety(&network, clock_ms);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_COMMAND_AGE);
  command(R14_KEEP_DAMPING, NULL, 0);
  assert(answer[3] == R14_ACK && answer[15] == 1);
}
static void rate_protocol(void) {
  for (unsigned axes = 7; axes <= 14; axes += 7) {
    init();
    hello(918);
    rate_reports = dual_reports = 0;
    network.fsm.acks = network.fsm.required = (1U << axes) - 1U;
    for (unsigned id = 1; id <= axes; ++id) {
      active(id);
      network.motors[id - 1].feedback.mode = 2;
    }
    /* Both legacy encodings of command 11 must be rejected, even when
       the workbench controls the whole group. Neither renews a lease. */
    ++clock_ms;
    uint8_t rate[3] = {2, 0xf4, 1};
    for (unsigned skip = 0; skip <= 1; ++skip) {
      command(11, rate + skip, 3 - skip);
      assert(answer[3] == R14_ACK && answer[14] == 11 && answer[15] == 1);
      assert(network.motors[axes - 1].command_ms == 100 && !network.fault_latched);
      assert(link.controlled == network.fsm.required && link.host_ms == 100);
    }
    network.rates[0].sent[6] = 3001;
    network.rates[1].sent[6] = 2999;
    network.motors[6].rx_count = 3010;
    network.motors[13].rx_count = 3003;
    RobotLink_Step(&link, &network, &(RobotLinkHealth){0}, clock_ms, capture, NULL);
    assert(rate_reports == (axes == 7) && dual_reports == (axes == 14));
  }
}
static void fuzz(void) {
  init();
  uint32_t random = 12;
  for (unsigned i = 0; i < 200000; i++) {
    random = random * 1664525U + 1013904223U;
    RobotLink_Feed(&link, &network, (uint8_t)(random >> 24), i / 100, capture,
                   NULL);
    assert(link.used < ROBOT_LINK_MAX_PACKET);
  }
  clock_ms = 3000;
  hello(22);
  assert(!network.fault_latched);
}
int main(int argc, char **argv) {
  if (argc == 2 && !strcmp(argv[1], "--wire")) {
    telemetry_tests(true);
    return 0;
  }
  host_and_workbench();
  rate_protocol();
  damping_kd_protocol();
  damping_handover();
  observer_sessions();
  rc_disarm_during_debug();
  superseded_keep_and_new_enable();
  mode_protocol();
  parser_tests();
  lease_batch_tests();
  disable_tests();
  telemetry_tests(false);
  fuzz();
  puts("Robot14 binary session/batch/leases/disable/telemetry/fuzz passed");
  return 0;
}
