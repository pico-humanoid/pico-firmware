#ifndef ROBOT_PICO_MCU_H
#define ROBOT_PICO_MCU_H

#include "Modules/motor_network.h"
#include "dual_device_reader.h"
#include <stddef.h>

/* pico_py.mcu, default McuRanges. Wire bit i denotes CAN node i. */
#define PICO_MCU_RX_MAX (14U + 4U + 10U * ROBOT_MOTOR_COUNT)
#define PICO_MCU_TX_MAX (14U + 23U + 8U * ROBOT_MOTOR_COUNT)
typedef struct {
  uint8_t bytes[PICO_MCU_RX_MAX];
  uint16_t used, expected;
  uint32_t started_ms, bad_frames;
} PicoMcuParser;

typedef void (*PicoMcuDeliver)(void *context, const RobotHostBatch *batch);
void PicoMcu_Feed(PicoMcuParser *p, uint8_t byte, uint32_t arrival_ms,
                  PicoMcuDeliver deliver, void *context);
size_t PicoMcu_Telemetry(uint8_t frame[PICO_MCU_TX_MAX], uint16_t id,
                         const MotorNetwork *network, const DualDeviceReader *devices,
                         uint32_t now);
#endif
