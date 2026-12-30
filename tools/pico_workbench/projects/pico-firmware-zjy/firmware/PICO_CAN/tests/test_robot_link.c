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
  if (ctx && p[3] == R14_FSM) {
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
  RobotLink_TransportFault(&link, &network, clock_ms, R14_RX_ERROR);
  assert(network.fault_latched && link.transport_detail == R14_RX_ERROR);
  init();
  hello(45);
  network.fsm.target = BOARD_FSM_DAMPING;
  network.mode_source = MODE_LINK;
  RobotLink_TransportFault(&link, &network, clock_ms, R14_RX_STALE);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_TRANSPORT);
  link.next_node = link.next_selected = link.next_state = clock_ms + 100;
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(answer[3] == R14_DEBUG && answer[15] == MOTOR_STOP_TRANSPORT &&
         answer[22] == R14_RX_STALE);
  hello(46);
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(answer[3] == R14_DEBUG && answer[22] == R14_RX_STALE);
  unsigned prev = answers;
  RobotLink_Step(&link, &network, &h, clock_ms + 1, capture, NULL);
  assert(answers == prev);
  clock_ms += 1000;
  link.next_node = link.next_selected = link.next_state = clock_ms + 100;
  RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
  assert(answers == prev + 1 && answer[3] == R14_DEBUG && answer[22] == R14_RX_STALE);
}
static void disable_tests(void) {
  init();
  hello(55);
  active(1);
  uint8_t id = 1;
  command(R14_DISABLE, &id, 1);
  assert(network.motors[0].phase == MOTOR_STOP_WAIT);
  assert(network.stop_generation == 1 && !network.fault_latched);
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
  RobotLink_Step(&link, &network, &h, clock_ms, capture, dump ? &h : NULL);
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
  RobotLink_TransportFault(&link, &network, clock_ms, R14_RX_ERROR);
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
  RobotLink_TransportFault(&link, &network, clock_ms, R14_RX_ERROR);
  assert(network.fault_latched && network.stop_reason == MOTOR_STOP_TRANSPORT);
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
static void test_group_kd(uint16_t members) {
  init();
  MotorNetwork_Init(&network, 0, members);
  hello(66);
  uint8_t data[2] = {0};
  command(R14_SET_KD, data, 2);
  assert(answer[15] == 1 && network.damping_kd_milli == 600);
  for (unsigned id = 1; id <= 7; ++id) idle(id);
  MotorNetwork_CheckSafety(&network, clock_ms);
  for (unsigned kd = 0; kd <= 800; kd += 50) {
    w16(data, kd);
    command(R14_SET_KD, data, 2);
    assert(answer[3] == R14_ACK && !answer[15] && network.damping_kd_milli == kd);
  }
  w16(data, 601);
  command(R14_SET_KD, data, 2);
  assert(answer[15] == 1 && network.damping_kd_milli == 800);
  w16(data, 850);
  command(R14_SET_KD, data, 2);
  assert(answer[15] == 1 && network.damping_kd_milli == 800);
  network.motors[3].measured_velocity = 1;
  w16(data, 400);
  command(R14_SET_KD, data, 2);
  assert(answer[15] == 1 && network.damping_kd_milli == 800);
  assert(!network.fault_latched && !link.controlled);
}
static void leg_telemetry(uint16_t members, unsigned count) {
  init();
  MotorNetwork_Init(&network, 0, members);
  hello(7);
  link.next_state = link.next_selected = 1000;
  RobotLinkHealth h = {0};
  const uint8_t ids[] = {1, 2, 3, 4, 5, 6, 7};
  for (unsigned i = 0; i < 12; ++i) {
    answer_size = 0;
    RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
    assert(answer_size == 62 && answer[3] == R14_NODE && answer[14] == ids[i % count]);
    clock_ms += 10;
  }
}

static void group_telemetry(void) {
  init();
  feed(make(R14_HELLO, NULL, 0, 23, R14_HELLO_GROUPED));
  assert(link.grouped);
  link.next_state = 1000;
  RobotLinkHealth h = {0};
  for (unsigned i = 0; i < 10; ++i) {
    RobotLink_Step(&link, &network, &h, clock_ms, capture, NULL);
    assert(answer_size == 154 && answer[3] == R14_NODES);
    for (unsigned k=0; k<3; ++k)
      assert(answer[14+k*46] == 1+(3*i+k)%14);
    clock_ms += 16;
  }
  hello(24);
  assert(!link.grouped);
}
static uint32_t registers[0x30];
static bool powered, corrupt_after;
static unsigned corrupt, before_reads[0x30], after_reads[0x30];
static float native_float(unsigned index) {
  float value;
  memcpy(&value, &registers[index], sizeof(value));
  return value;
}
static unsigned mit_frames;
static CanFrame queued_reply;
static unsigned test_axis;
static bool native_peer(void *ctx, uint8_t bus, const CanFrame *f, uint32_t now) {
  (void)ctx;
  unsigned id = f->id & 255U, type = f->id >> 24;
  assert(bus == (id <= 7 ? 2 : 3) && id <= 14);
  if (id != test_axis) return true;
  CanFrame reply = feedback(id, powered ? 2 : 0, now);
  if (type == 17 || type == 18) {
    unsigned index = f->data[0];
    assert(index < 0x30 && f->data[1] == 0x70);
    if (type == 17) {
      reply.id = (17U << 24) | (id << 8) | ROBOT_HOST_ID;
      memcpy(reply.data, f->data, 4);
      (powered ? after_reads : before_reads)[index]++;
      w32(reply.data+4, index == corrupt && powered == corrupt_after ? 0 : registers[index]);
    } else registers[index] = r32(f->data+4);
  } else if (type == 3 || type == 4) {
    powered = type == 3;
    reply = feedback(id, powered ? 2 : 0, now);
  } else if (type == 1) mit_frames++;
  if (reply.id >> 24 == 2) {
    reply.data[0]=0x81; reply.data[1]=0x45; /* ~0.125 rad */
  }
  queued_reply = reply;
  return true;
}
static void native_tick(void) {
  queued_reply = (CanFrame){0};
  MotorNetwork_Step(&network,clock_ms,native_peer,NULL);
  if (queued_reply.id) MotorNetwork_OnFrame(&network,test_axis > 7 ? 3 : 2,&queued_reply);
}
static void native_case(uint8_t axis,uint8_t drive, unsigned fail, bool after) {
  memset(registers, 0, sizeof(registers));
  memset(before_reads, 0, sizeof(before_reads));
  memset(after_reads, 0, sizeof(after_reads));
  corrupt_after = after;
  test_axis = axis;
  registers[0x1e]=0x41f00000; /* 30 */
  registers[0x1a]=0x3e800000; /* .25 */
  init();
  powered = false;
  corrupt = fail;
  mit_frames = 0;
  MotorNetwork_Init(&network,0,axis > 7 ? 0x3FFF : ROBOT_LEG7_MASK);
  for (unsigned i=1;i<=(axis > 7 ? 14 : 7);i++) idle(i);
  RobotMotor *m = &network.motors[axis-1];
  m->measured_position = .125f;
  MotorNetwork_CheckSafety(&network,clock_ms);
  hello(12);
  uint8_t en[14] = {axis,drive}, set[] = {axis,drive,0,0};
  const uint16_t limits[] = {1200,375,420,1250,1800,700};
  for (unsigned j=0;j<6;j++) w16(en+2+2*j,limits[j]);
  if (axis == 1 && !fail) {
    w16(en+8,0);
    command(R14_ENABLE,en,14);
    assert(answer[15]==1 && m->phase==MOTOR_IDLE);
    w16(en+8,1250);
  }
  command(R14_ENABLE,en,14);
  assert(answer_size==31 && !memcmp(answer+17,en+2,12));
  assert(answer[15]==0 && answer[16]==axis);
  assert(!MotorNetwork_Enable(&network,6,clock_ms));
  for (;clock_ms<295 && !network.fault_latched;clock_ms++) {
    if (!(clock_ms%20)) command(R14_NATIVE_SET,set,4);
    native_tick();
  }
  if (fail) {
    assert(network.stop_reason==MOTOR_STOP_PARAM && powered==after);
    if (after) {
      for (unsigned tick=0; tick<40; tick++,clock_ms++) native_tick();
      assert(!powered);
    }
    return;
  }
  assert(!network.fault_latched && powered && m->phase==MOTOR_ACTIVE);
  bool small = axis <= 3 || (axis >= 8 && axis <= 10);
  assert(registers[5]==drive && native_float(0x18)==(small ? 4.7f : 5.3f));
  assert(native_float(0x0b)==(small ? 5.0f : 14.0f));
  assert(native_float(drive==5 ? 0x17 : 0x22)==(drive==5 ? .375f : 1.25f));
  assert(before_reads[0x18] && before_reads[0x0b] && after_reads[0x18] && after_reads[0x0b]);
  if ((axis==7 || axis==14) && drive==5) assert(m->iq_seen && m->iq==.25f && m->gains[0]==30);
  else assert(!m->iq_seen);
  assert(m->confirmed_ref==(drive==5?.125f:0));
  if (drive == 2) {
    assert(MotorNetwork_SetDrive(&network,axis,drive,-420,clock_ms));
    assert(!MotorNetwork_SetDrive(&network,axis,drive,421,clock_ms));
  }
  if (drive == 5) {
    float prev = m->feedback.position;
    float saved_origin = m->origin;
    for (int dir = -1; dir <= 1; dir += 2) {
      m->origin = dir * 5.5008f;
      m->feedback.position = dir * 5.5001f;
      assert(MotorNetwork_TryDrive(&network,axis,drive,dir*1000,clock_ms)==0);
      m->feedback.position = dir * 5.4998f;
      assert(MotorNetwork_TryDrive(&network,axis,drive,dir*1000,clock_ms)==DRIVE_TRACKING);
      assert(MotorNetwork_TryDrive(&network,axis,drive,dir*1001,clock_ms)==DRIVE_TRAVEL);
    }
    m->origin = saved_origin;
    for (int sign = -1; sign <= 1; sign += 2) {
      m->feedback.position = m->origin;
      assert(MotorNetwork_SetDrive(&network,axis,drive,sign*1000,clock_ms));
      m->feedback.position = m->origin - sign * .001f;
      assert(!MotorNetwork_SetDrive(&network,axis,drive,sign*1000,clock_ms));
      m->feedback.position = m->origin + sign * .99f;
      assert(MotorNetwork_SetDrive(&network,axis,drive,sign*1000,clock_ms));
      assert(!MotorNetwork_SetDrive(&network,axis,drive,sign*1001,clock_ms));
    }
    m->feedback.position = prev;
    assert(MotorNetwork_SetDrive(&network,axis,drive,0,clock_ms));
  }
  assert(!MotorNetwork_SetDrive(&network,axis,drive==5?2:5,0,clock_ms));
  assert(!MotorNetwork_SetCommand(&network,axis,&(RsCommand){0},clock_ms));
  w16(set+2,(uint16_t)-40);
  command(R14_NATIVE_SET,set,4);
  for (;clock_ms<330;clock_ms++) native_tick();
  assert(m->confirmed_ref==(drive==5?.125f:0)-.040f && !mit_frames);
  uint8_t standby=BOARD_FSM_ZERO_TORQUE;
  command(R14_MODE,&standby,1);
  for (;clock_ms<420;clock_ms++) native_tick();
  assert(!powered && !m->drive && m->phase==MOTOR_IDLE && !network.fault_latched);
  if (drive==2) assert(!registers[10]);
}

int main(int argc, char **argv) {
  if (argc == 2 && !strcmp(argv[1], "--wire")) {
    telemetry_tests(true);
    return 0;
  }
  for (uint8_t axis=1; axis<=14; ++axis) {
    native_case(axis,2,0,false);
    native_case(axis,5,0,false);
  }
  for (unsigned after=0; after<2; ++after) {
    native_case(3,5,0x18,after);
    native_case(1,5,0x17,after);
    native_case(7,2,0x22,after);
    native_case(4,2,0x0b,after);
  }
  init();
  hello(42);
  uint8_t en[14]={1,0};
  const uint16_t limits[]={1200,375,420,1250,1800,700};
  for (unsigned j=0;j<6;j++) w16(en+2+2*j,limits[j]);
  command(R14_ENABLE,en,14);
  assert(answer_size==31 && !memcmp(answer+17,en+2,12));
  active(1);
  assert(MotorNetwork_SetCommand(&network,1,&(RsCommand){.velocity=1.2f},clock_ms));
  assert(!MotorNetwork_SetCommand(&network,1,&(RsCommand){.velocity=-1.201f},clock_ms));
  network.motors[0].feedback.velocity = 1.801f;
  MotorNetwork_CheckSafety(&network,clock_ms);
  assert(network.stop_reason==MOTOR_STOP_TRAVEL);
  host_and_workbench();
  damping_handover();
  mode_protocol();
  parser_tests();
  lease_batch_tests();
  disable_tests();
  telemetry_tests(false);
  test_group_kd(ROBOT_LEG7_MASK);
  leg_telemetry(ROBOT_LEG7_MASK, 7);
  group_telemetry();
  fuzz();
  puts("Robot14 binary session/batch/leases/disable/telemetry/fuzz passed");
  return 0;
}
