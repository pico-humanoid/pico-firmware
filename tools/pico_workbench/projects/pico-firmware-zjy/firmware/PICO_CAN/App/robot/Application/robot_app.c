#include "Application/robot_app.h"
#include "board_signals.h"
#include "Communicate/robot_uart.h"
#include "Peripheral/rc_capture.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include <string.h>
typedef struct {
  uint8_t id;
  enum { APP_ENABLE, APP_SET, APP_MODE, APP_KEEP_DAMPING } kind;
  BoardFsmMode mode;
  uint32_t timestamp;
  RsCommand command;
} AppRequest;
static osMessageQueueId_t commands, host_commands;
static volatile bool host_transport_fault;
static uint32_t host_applied, host_rejected, host_faults;
static MotorNetwork network;
static DualDeviceReader devices;
static RobotLink link;
static RcSwitch rc_switch = {.need_low = true};
/* Published inspection point for debugger; write via API, never poke state. */
static RobotSnapshot snapshot;
static volatile bool ready, stop_requested;
static uint32_t rejected, overruns;
static bool device_send(void *ctx, const CanFrame *f, uint32_t now) {
  return RobotCan_Send(ctx, 1, f, now);
}
bool Robot_RequestEnable(uint8_t id) {
  if (!ready || id < 1 || id > ROBOT_MOTOR_COUNT ||
      !(ROBOT_MEMBER_MASK & (1U << (id - 1))))
    return false;
  AppRequest r = {.id = id, .kind = APP_ENABLE, .timestamp = HAL_GetTick()};
  return osMessageQueuePut(commands, &r, 0, 0) == osOK;
}
bool Robot_SetCommand(uint8_t id, const RsCommand *c) {
  if (!ready || !c || id < 1 || id > ROBOT_MOTOR_COUNT ||
      !(ROBOT_MEMBER_MASK & (1U << (id - 1))))
    return false;
  CanFrame validation;
  if (!RsMotor_Command(&robot_motor_config[id - 1], c, &validation))
    return false;
  AppRequest r = {.kind = APP_SET, .id = id, .timestamp = HAL_GetTick(), .command = *c};
  return osMessageQueuePut(commands, &r, 0, 0) == osOK;
}
bool Robot_RequestMode(BoardFsmMode mode) {
  if (!ready || (mode != BOARD_FSM_ZERO_TORQUE && mode != BOARD_FSM_DAMPING &&
                 mode != BOARD_FSM_DEBUG_RESERVED))
    return false;
  AppRequest r = {.kind = APP_MODE, .mode = mode, .timestamp = HAL_GetTick()};
  return osMessageQueuePut(commands, &r, 0, 0) == osOK;
}
bool Robot_KeepDamping(void) {
  if (!ready) return false;
  AppRequest r = {.kind = APP_KEEP_DAMPING, .timestamp = HAL_GetTick()};
  return osMessageQueuePut(commands, &r, 0, 0) == osOK;
}
void Robot_HostTransportFault(void) { host_transport_fault = true; }
void Robot_SubmitHostBatch(const RobotHostBatch *batch) {
  if (ready && !host_transport_fault && osMessageQueuePut(host_commands, batch, 0, 0) != osOK)
    Robot_HostTransportFault();
}

/* RobotComm alone arbitrates motor ownership and writes motor targets. */
static void service_host(uint32_t now) {
  if (host_transport_fault) {
    (void)osMessageQueueReset(host_commands);
    host_transport_fault = false;
    ++host_faults;
    if (network.host_controlled)
      MotorNetwork_StopAllCode(&network, now, MOTOR_STOP_TRANSPORT, 0);
    return;
  }
  RobotHostBatch batch;
  while (osMessageQueueGet(host_commands, &batch, NULL, 0) == osOK) {
    if (!link.controlled && MotorNetwork_HostBatch(&network, &batch, now)) ++host_applied;
    else { ++host_rejected; ++rejected; }
  }
}

void Robot_RequestStop(void) { stop_requested = true; }
bool Robot_GetSnapshot(RobotSnapshot *s) {
  if (!ready || !s)
    return false;
  taskENTER_CRITICAL();
  *s = snapshot;
  taskEXIT_CRITICAL();
  return true;
}
void RobotComm_Task(void *argument) {
  (void)argument;
  _Static_assert(ROBOT_MEMBER_MASK > 0 && ROBOT_MEMBER_MASK <= 0x3fff, "Invalid Robot14 member mask");
  ReaderConfig bms = {.kind = READER_BMS,
                      .power_id = ROBOT_POWER_ID,
                      .bms_rtr_dlc = 0,
                      .max_attempts = 2,
                      .bms_crc_order = BYTE_ORDER_BIG,
                      .power_status_order = BYTE_ORDER_BIG,
                      .timeout_ms = 700,
                      .interval_ms = 200,
                      .stale_ms = 10000};
  ReaderConfig power = bms;
  power.kind = READER_POWER;
  commands = osMessageQueueNew(32, sizeof(AppRequest), NULL);
  host_commands = osMessageQueueNew(8, sizeof(RobotHostBatch), NULL);
  if (!commands || !host_commands ||
      !DualDeviceReader_InitWithDelay(&devices, &bms, &power, HAL_GetTick(),
                                      3000) ||
      !RobotCan_Start())
    Error_Handler();
  uint8_t uid[12];
  uint32_t words[3] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
  memcpy(uid, words, sizeof(uid));
  RobotLink_Init(&link, uid,
                 words[0] ^ words[1] ^ words[2] ^ HAL_GetTick() ^ SysTick->VAL);
  if (!RobotUart_Start())
    Error_Handler();
  MotorNetwork_Init(&network, HAL_GetTick(), ROBOT_MEMBER_MASK);
  BoardSignals signals = {0};
  RcCapture_Start();
  ready = true;
  uint32_t tick = osKernelGetTickCount(), published = 0, stop_generation = 0;
  for (;;) {
    RcPulse pulse = RcCapture_Read();
    uint32_t now = HAL_GetTick();
    RobotCan_Service(now);
    if (stop_requested) {
      stop_requested = false;
      MotorNetwork_StopAllCode(&network, now, MOTOR_STOP_REQUEST, 0);
    }
    for (uint8_t bus = 1; bus <= 3; bus++) {
      /* Only a bus that has already carried traffic can be "lost". An empty
         motor bus keeps probing but must not latch a stop for the other one. */
      if (bus > 1 && (ROBOT_MEMBER_MASK & (bus == 2 ? 0x007FU : 0x3F80U)) &&
          RobotCan_BusFatal(bus))
        MotorNetwork_StopAllCode(&network, now, MOTOR_STOP_CAN_FATAL, bus);
      CanFrame f;
      for (unsigned budget = 0; budget < 63 && RobotCan_Receive(bus, &f);
           budget++) {
        if (bus == 1) {
          (void)DeviceReader_OnFrame(&devices.bms, &f);
          (void)DeviceReader_OnFrame(&devices.power, &f);
        } else
          MotorNetwork_OnFrame(&network, bus, &f);
      }
    }
    /* CAN IRQs can timestamp feedback after the loop started. */
    now = HAL_GetTick();
    MotorNetwork_CheckSafety(&network, now);
    RcSwitch_Step(&rc_switch, &network, &pulse, now);
    AppRequest r;
    for (unsigned budget = 0;
         budget < 32 && osMessageQueueGet(commands, &r, NULL, 0) == osOK;
         budget++) {
      if (now - r.timestamp > ROBOT_COMMAND_LEASE_MS) {
        rejected++;
        continue;
      }
      bool accepted = false;
      switch (r.kind) {
      case APP_ENABLE: accepted = MotorNetwork_Enable(&network, r.id, now); break;
      case APP_SET: accepted = MotorNetwork_SetCommand(&network, r.id, &r.command, now); break;
      case APP_MODE: {
        bool starting_damping = r.mode == BOARD_FSM_DAMPING && network.fsm.target != r.mode;
        accepted = MotorNetwork_RequestMode(&network, r.mode, MODE_LOCAL, now);
        if (accepted && starting_damping) network.mode_lease_ms = r.timestamp;
        break;
      }
      case APP_KEEP_DAMPING:
        accepted = MotorNetwork_KeepDamping(&network, MODE_LOCAL, now);
        if (accepted) network.mode_lease_ms = r.timestamp;
        break;
      }
      if (!accepted) rejected++;
    }
    uint8_t uart_fault = RobotUart_TakeFault();
    if (uart_fault)
      RobotLink_TransportFault(&link, &network, now, uart_fault);
    uint8_t byte;
    uint32_t age_ms;
    for (unsigned budget = 0; budget < 256 && RobotUart_ReadWithAge(&byte, &age_ms);
         budget++) {
      if (age_ms > 50U) {
        RobotLink_TransportFault(&link, &network, now, R14_RX_STALE);
        break;
      }
      RobotLink_Feed(&link, &network, byte, now, RobotUart_Write, NULL);
    }
    RobotLinkHealth health = {.rejected = rejected,
                              .overruns = overruns,
                              .bms_valid = devices.bms.valid_mask,
                              .power_valid = devices.power.valid_mask,
                              .bms_mv = devices.bms.bms.voltage_mv,
                              .power_mv = devices.power.power.battery_mv};
    for (uint8_t bus = 1; bus <= 3; bus++) {
      RobotCanStats s = RobotCan_GetStats(bus);
      uint32_t values[5] = {s.rx_received, s.tx_submitted, s.bus_off,
                            s.rx_dropped + s.fifo_lost, s.tx_expired};
      memcpy(health.can[bus - 1], values, sizeof(values));
    }
    RobotLink_Step(&link, &network, &health, now, RobotUart_Write, NULL);
    service_host(now);
    /* Detect lease/handshake failure BEFORE dispatching any further controls.
     */
    MotorNetwork_CheckSafety(&network, now);
    if (network.stop_generation != stop_generation) {
      RobotCan_AbortMotors();
      stop_generation = network.stop_generation;
    }
    MotorNetwork_Step(&network, now, RobotCan_Send, NULL);
    BoardSignals_Update(&signals, &network.fsm, SIGNAL_FSM, now);
    DualDeviceReader_Step(&devices, now, device_send, NULL);
    if (now - published >= ROBOT_SNAPSHOT_MS) {
      taskENTER_CRITICAL();
      snapshot.network = network;
      snapshot.devices = devices;
      snapshot.uptime_ms = now;
      snapshot.command_rejected = rejected;
      snapshot.host_applied = host_applied;
      snapshot.host_rejected = host_rejected;
      snapshot.host_transport_faults = host_faults;
      snapshot.task_overruns = overruns;
      for (uint8_t bus = 1; bus <= 3; bus++)
        snapshot.can[bus - 1] = RobotCan_GetStats(bus);
      taskEXIT_CRITICAL();
      published = now;
    }
    tick++;
    if ((int32_t)(osKernelGetTickCount() - tick) >= 0) {
      overruns++;
      tick = osKernelGetTickCount();
      osDelay(1);
    } else
      (void)osDelayUntil(tick);
  }
}
void RobotTelemetry_Task(void *argument) {
  (void)argument;
  for (;;) {
    RobotUart_Transmit();
    osDelay(1);
  }
}
