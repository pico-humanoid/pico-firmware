#include "Communicate/pico_mcu.h"
#include <string.h>

static uint16_t get16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
static uint32_t get32(const uint8_t *p) { return ((uint32_t)get16(p) << 16) | get16(p + 2); }
static void put16(uint8_t *p, uint16_t v) { p[0] = v >> 8; p[1] = (uint8_t)v; }
static void put32(uint8_t *p, uint32_t v) { put16(p, v >> 16); put16(p + 2, (uint16_t)v); }

static uint32_t crc32(const uint8_t *p, size_t size) {
  uint32_t crc = UINT32_MAX;
  while (size--) {
    crc ^= *p++;
    for (unsigned i = 0; i < 8; ++i)
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320UL : 0U);
  }
  return ~crc;
}

static float bipolar(uint16_t code, float limit) {
  return ((int32_t)code * 2 - 65535) * (limit / 65535.0f);
}

static bool decode_batch(const uint8_t *payload, unsigned length, RobotHostBatch *batch) {
  uint32_t wire = get32(payload);
  const uint32_t supported = ((1UL << ROBOT_MOTOR_COUNT) - 1U) << 1;
  if ((wire & ~supported) || length != 4U + 10U * (unsigned)__builtin_popcount(wire))
    return false;
  batch->mask = (uint16_t)(wire >> 1);
  const uint8_t *record = payload + 4;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    if (!(batch->mask & (1U << i))) continue;
    batch->motor[i] = (RsCommand){.kp = get16(record) * (500.0f / 65535.0f),
                                  .kd = get16(record + 2) * (5.0f / 65535.0f),
                                  .position = bipolar(get16(record + 4), 12.57f),
                                  .velocity = bipolar(get16(record + 6), 13),
                                  .torque = bipolar(get16(record + 8), 14)};
    record += 10;
  }
  return true;
}

/* Drop just the damaged prefix: a truncated frame can contain the next SOF. */
static void advance(PicoMcuParser *p, unsigned consumed) {
  const uint8_t *next = memchr(p->bytes + consumed, 1, p->used - consumed);
  p->used = next ? (uint16_t)(p->bytes + p->used - next) : 0;
  if (next) memmove(p->bytes, next, p->used);
  p->expected = 0;
}

void PicoMcu_Feed(PicoMcuParser *p, uint8_t byte, uint32_t arrival_ms,
                  PicoMcuDeliver deliver, void *context) {
  if (p->used && arrival_ms - p->started_ms > 20U) {
    p->bad_frames++;
    p->used = p->expected = 0;
  }
  if (!p->used) {
    if (byte != 1) return;
    p->started_ms = arrival_ms;
  }
  p->bytes[p->used++] = byte;
  while (p->used >= 10) {
    const uint8_t *frame = p->bytes;
    unsigned length = get16(frame + 3);
    if (!p->expected) {
      if (frame[5] != 2 || length < 4 || length > PICO_MCU_RX_MAX - 14 ||
          (length - 4) % 10 || crc32(frame, 6) != get32(frame + 6)) {
        p->bad_frames++;
        advance(p, 1);
        continue;
      }
      p->expected = (uint16_t)(14 + length);
    }
    if (p->used < p->expected) return;
    if (crc32(frame + 10, length) != get32(frame + 10 + length)) {
      p->bad_frames++;
      advance(p, 1);
      continue;
    }
    RobotHostBatch batch = {.received_ms = p->started_ms};
    if (!decode_batch(frame + 10, length, &batch)) p->bad_frames++;
    else if (batch.mask) deliver(context, &batch); /* Empty SDK update is a no-op. */
    advance(p, p->expected);
  }
}

/* 0 and all-ones are directional out-of-range values in pico_py. */
static uint16_t measurement(float value, float lo, float hi, unsigned max_code) {
  if (value < lo) return 0;
  if (value > hi) return (uint16_t)max_code;
  return (uint16_t)(1U + (unsigned)((value - lo) / (hi - lo) * (max_code - 2U) + 0.5f));
}

static bool fresh(const DeviceReader *r, unsigned index, uint32_t now) {
  return (r->valid_mask & (1U << index)) && now - r->last_ok_ms[index] <= r->config.stale_ms;
}

static void pack_battery(uint8_t *p, const DeviceReader *r, uint32_t now) {
  const BmsState *b = &r->bms;
  if (!fresh(r, 0, now) || !fresh(r, 1, now) || !fresh(r, 2, now) || !fresh(r, 4, now)) return;
  int32_t highest = INT32_MIN;
  for (unsigned i = 0; i < 3; ++i) {
    int32_t t = b->temperature_decic[i];
    /* Reject unpopulated raw words 0x0000 / 0xffff before taking the maximum. */
    if (t != -2731 && t != 65535 - 2731 && t > highest) highest = t;
  }
  if (highest == INT32_MIN) return;
  p[11] = measurement(b->voltage_mv / 1000.0f, 0, 75, 255);
  put16(p + 12, measurement(b->current_ma / 1000.0f, -50, 50, 65535));
  p[14] = (uint8_t)b->soc_percent;
  p[15] = measurement(highest / 10.0f, -30, 225, 255);
  put16(p + 16, b->protection);
  p[22] |= 0x04;
}

static void pack_board(uint8_t *p, const DeviceReader *r, uint32_t now) {
  const PowerState *b = &r->power;
  if (!b->numeric_status_confirmed || !fresh(r, 1, now)) return;
  p[4] = measurement(b->battery_mv / 1000.0f, 20, 65, 255);
  p[5] = measurement(b->motor_mv / 1000.0f, 0, 75, 255);
  p[8] = measurement(b->temperature_c, -30, 225, 255);
  put16(p + 9, b->fault_and_switch_bits & 0x7fffU);
  p[22] |= (uint8_t)((b->fault_and_switch_bits >> 20) << 4);
  /* Board current source is selected in the board driver. */
  if (b->total_current_valid) {
    put16(p + 6, measurement(b->total_current_ma / 1000.0f, 0, 50, 65535));
    p[22] |= 0x08;
  }
}

size_t PicoMcu_Telemetry(uint8_t frame[PICO_MCU_TX_MAX], uint16_t id,
                         const MotorNetwork *n, const DualDeviceReader *devices, uint32_t now) {
  uint8_t *p = frame + 10;
  memset(p, 0, 23); /* Only RC CH5 exists. CH1..4 and remote.valid stay zero. */
  pack_board(p, &devices->power, now);
  pack_battery(p, &devices->bms, now);
  uint32_t wire = 0;
  unsigned length = 23;
  for (unsigned i = 0; i < ROBOT_MOTOR_COUNT; ++i) {
    const RobotMotor *m = &n->motors[i];
    if (!(n->fsm.required & (1U << i)) || !m->feedback_seen || now - m->feedback_ms > ROBOT_FEEDBACK_TIMEOUT_MS) continue;
    wire |= 1UL << (i + 1);
    const RsFeedback *f = &m->feedback;
    put16(p + length, measurement(f->position, -12.57f, 12.57f, 65535));
    put16(p + length + 2, measurement(f->velocity, -35, 35, 65535));
    put16(p + length + 4, measurement(f->torque, -50, 50, 65535));
    p[length + 6] = measurement(f->temperature, -30, 225, 255);
    p[length + 7] = (uint8_t)((f->faults << 2) | f->mode);
    length += 8;
  }
  put32(p, wire);
  frame[0] = 1;
  put16(frame + 1, id | 0x8000U); /* MCU-originated TinyFrame ID. */
  put16(frame + 3, length);
  frame[5] = 1;
  put32(frame + 6, crc32(frame, 6));
  put32(p + length, crc32(p, length));
  return 14U + length;
}
