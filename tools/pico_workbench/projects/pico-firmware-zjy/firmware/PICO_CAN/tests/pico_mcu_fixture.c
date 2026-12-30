/* Host-side entry points for offline golden frames and the optional pico_py test. */
#include "Communicate/pico_mcu.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void show_batch(void *unused, const RobotHostBatch *batch) {
  (void)unused;
  printf("%u %u", (unsigned)batch->mask, (unsigned)batch->received_ms);
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; i++) {
    if (!(batch->mask & (1U << i))) continue;
    const RsCommand *c = &batch->motor[i];
    printf(" %u %g %g %g %g %g", i + 1, c->kp, c->kd, c->position, c->velocity, c->torque);
  }
  putchar('\n');
}

static void emit(const MotorNetwork *n, const DualDeviceReader *devices, unsigned id, uint32_t now) {
  uint8_t frame[PICO_MCU_TX_MAX];
  size_t size = PicoMcu_Telemetry(frame, id, n, devices, now);
  assert(fwrite(frame, 1, size, stdout) == size);
}

static void bms_reply(DeviceReader *r, uint16_t id, uint16_t a, uint16_t b, uint16_t c) {
  CanFrame f = {.id = id, .dlc = 8, .timestamp_ms = 100,
                .data = {a >> 8, a, b >> 8, b, c >> 8, c}};
  uint16_t crc = Bms_Crc16(f.data, 6);
  f.data[6] = crc >> 8;
  f.data[7] = (uint8_t)crc;
  assert(DeviceReader_OnFrame(r, &f) >= 0);
}

static void telemetry(void) {
  MotorNetwork n;
  DualDeviceReader devices;
  ReaderConfig bms = {.kind = READER_BMS, .power_id = 0xaa, .max_attempts = 2,
                      .bms_crc_order = BYTE_ORDER_BIG, .power_status_order = BYTE_ORDER_BIG,
                      .timeout_ms = 700, .interval_ms = 200, .stale_ms = 10000};
  ReaderConfig power = bms;
  power.kind = READER_POWER;
  assert(DualDeviceReader_Init(&devices, &bms, &power, 0));
  MotorNetwork_Init(&n, 0, 0x007f);
  bms_reply(&devices.bms, 0x100, 5200, (uint16_t)-225, 400);
  bms_reply(&devices.bms, 0x101, 1200, 5, 78);
  bms_reply(&devices.bms, 0x102, 0, 0, 0x1234);
  bms_reply(&devices.bms, 0x105, 0xffff, 2731+240, 2731+330);
  CanFrame board = {.id = 0x03aa04d2, .extended = true, .dlc = 8, .timestamp_ms = 100,
                    .data = {0x14, 0x50, 0x13, 0x88, 38, 0xdf, 0xa1, 0x35}};
  assert(DeviceReader_OnFrame(&devices.power, &board) == 1);
  CanFrame f = {.extended = true, .dlc = 8, .timestamp_ms = 100,
                .data = {0x80, 0, 0x80, 0, 0x80, 0, 1, 44}};
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    f.id = (2UL << 24) | (2UL << 22) | ((i + 1) << 8) | ROBOT_HOST_ID;
    if (i == 6) f.id |= 0x21UL << 16;
    MotorNetwork_OnFrame(&n, robot_motor_config[i].bus, &f);
  }
  emit(&n, &devices, 0x7fff, 100); /* Active member mask, despite CAN3 traffic. */
  for (unsigned i = 7; i < ROBOT_MOTOR_COUNT; ++i)
    assert(!n.motors[i].feedback_seen);
  MotorNetwork_Init(&n, 0, 0x3fff);
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    f.id = (2UL << 24) | (2UL << 22) | ((i + 1) << 8) | ROBOT_HOST_ID;
    if (i == 6) f.id |= 0x21UL << 16;
    MotorNetwork_OnFrame(&n, robot_motor_config[i].bus, &f);
  }
  emit(&n, &devices, 0, 200); /* All fourteen; feedback exactly at the age limit. */
  n.motors[6].feedback_ms = 201;
  n.motors[0].position_seen = n.motors[0].velocity_seen = true;
  n.motors[0].position_ms = n.motors[0].velocity_ms = 201;
  bms_reply(&devices.bms, 0x105, 0xffff, 0, 0xffff);
  emit(&n, &devices, 1, 201); /* Only ID7 has a complete fresh motor record. */
  bms_reply(&devices.bms, 0x105, 0, 0, 2731);
  devices.bms.last_ok_ms[2] = 0;
  emit(&n, &devices, 2, 10001); /* Still-fresh board, expired BMS protection. */
  emit(&n, &devices, 3, 10101); /* All devices stale. */
}

int main(int argc, char **argv) {
  if (argc == 2 && strcmp(argv[1], "tx") == 0) {
    telemetry();
    return 0;
  }
  assert(argc >= 2 && strcmp(argv[1], "rx") == 0);
  unsigned split = argc > 2 ? (unsigned)strtoul(argv[2], NULL, 0) : 0;
  unsigned gap = argc > 3 ? (unsigned)strtoul(argv[3], NULL, 0) : 0;
  PicoMcuParser p = {0};
  int input;
  for (unsigned i = 0; (input = getchar()) != EOF; i++) {
    PicoMcu_Feed(&p, (uint8_t)input, i < split ? 100 : 100+gap, show_batch, NULL);
    assert(p.used < sizeof(p.bytes));
  }
  return 0;
}
