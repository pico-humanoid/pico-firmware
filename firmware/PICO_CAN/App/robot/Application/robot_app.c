#include "Application/robot_app.h"
#include "Application/feedback_clock.h"
#include "board_signals.h"
#include "main.h"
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
static uint32_t snapshot_sequence;
static volatile bool ready, stop_requested;
static uint32_t rejected, overruns;
static bool device_send(void *ctx, const CanFrame *f, uint32_t now) {
  return RobotCan_Send(ctx, 1, f, now);
}
bool Robot_RequestEnable(uint8_t id) {
  if (!ready || id < 1 || id > ROBOT_MOTOR_COUNT)
    return false;
  AppRequest r = {.id = id, .kind = APP_ENABLE, .timestamp = HAL_GetTick()};
  return osMessageQueuePut(commands, &r, 0, 0) == osOK;
}
bool Robot_SetCommand(uint8_t id, const RsCommand *c) {
  if (!ready || id < 1 || id > ROBOT_MOTOR_COUNT || !RsMotor_CommandValid(c))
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
/* Snapshot and sequence must come from the same publication. HostComm
   polls every millisecond but copies a snapshot only once per publication. */
bool Robot_ReadSnapshot(RobotSnapshot *s, uint32_t *sequence) {
  if (!ready || !s) return false;
  taskENTER_CRITICAL();
  bool fresh = snapshot_sequence && (!sequence || *sequence != snapshot_sequence);
  if (fresh) {
    *s = snapshot;
    if (sequence) *sequence = snapshot_sequence;
  }
  taskEXIT_CRITICAL();
  return fresh;
}

bool Robot_GetSnapshot(RobotSnapshot *s) {
  return Robot_ReadSnapshot(s, NULL);
}
static void receive_can(uint8_t bus, uint32_t now) {
  /* A silent, never-connected bus must not stop the other side. */
  if (bus > 1 && RobotCan_BusFatal(bus))
    MotorNetwork_StopAllCode(&network, now, MOTOR_STOP_CAN_FATAL, bus);
  CanFrame f;
  for (unsigned budget = 0; budget < 63 && RobotCan_Receive(bus, &f); budget++) {
    if (bus == 1) {
      (void)DeviceReader_OnFrame(&devices.bms, &f);
      (void)DeviceReader_OnFrame(&devices.power, &f);
    } else
      MotorNetwork_OnFrame(&network, bus, &f);
  }
}

static TaskHandle_t comm_task;
/* TIM2 CH3 is an internal compare. Only wake the task here. All CAN sends,
   state transitions and command validation remain in RobotComm. */
void RobotComm_CompareIRQ(void) {
  if ((TIM2->DIER & TIM_DIER_CC3IE) && (TIM2->SR & TIM_SR_CC3IF)) {
    TIM2->SR = ~TIM_SR_CC3IF;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(comm_task, &wake);
    portYIELD_FROM_ISR(wake);
  }
}

/* One compare wakes the task at the earlier deadline. If both buses are
   due, one pass services both. Millisecond work always resumes on the tick. */
static void pace_motors(uint32_t tick) {
  uint32_t deadline;
  while (xTaskGetTickCount() == tick && !stop_requested &&
         MotorNetwork_NextSlot(&network, TIM2->CNT, &deadline)) {
    if ((int32_t)(TIM2->CNT - deadline) >= 0) {
      uint32_t now = HAL_GetTick();
      RobotCan_Service(now);
      for (unsigned b = 0; b < ROBOT_MOTOR_BUSES; ++b)
        if (network.rates[b].active) receive_can(b + 2, now);
      if (!stop_requested)
        MotorNetwork_RateStep(&network, HAL_GetTick(), TIM2->CNT, RobotCan_Send, NULL);
      continue;
    }
    TIM2->CCR3 = deadline;
    TIM2->SR = ~TIM_SR_CC3IF;
    TIM2->DIER |= TIM_DIER_CC3IE;
    /* Recheck after arming to cover an edge during compare setup. */
    if ((int32_t)(deadline - TIM2->CNT) > 0 && xTaskGetTickCount() == tick)
      (void)ulTaskNotifyTake(pdTRUE, 1);
    TIM2->DIER &= ~TIM_DIER_CC3IE;
  }
}
void RobotComm_Task(void *argument) {
  (void)argument;
  _Static_assert(ROBOT_MEMBER_MASK == ROBOT_CAN2_MASK || ROBOT_MEMBER_MASK == ROBOT_ALL_MASK,
                 "Invalid Robot14 member mask");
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
  network.abort_tx = RobotCan_AbortMotors;
  BoardSignals signals = {0};
  comm_task = xTaskGetCurrentTaskHandle();
  RcCapture_Start();
  CanActivity_Start();
  ready = true;
  FeedbackClock publish = {.last_ms = osKernelGetTickCount()};
  for (;;) {
    /* Always use the actual wake tick. A late pass must not leave the
       compare scheduler permanently one tick behind. */
    const uint32_t tick = osKernelGetTickCount();
    RcPulse pulse = RcCapture_Read();
    uint32_t now = HAL_GetTick();
    RobotCan_Service(now);
    if (stop_requested) {
      stop_requested = false;
      MotorNetwork_StopAllCode(&network, now, MOTOR_STOP_REQUEST, 0);
    }
    for (uint8_t bus = 1; bus <= 3; bus++) receive_can(bus, now);
    /* A CAN ISR may have timestamped the final frame after this tick began.
       Check existing leases before accepting commands that could renew them. */
    now = HAL_GetTick();
    MotorNetwork_CheckSafety(&network, now);
    RcSwitch_Step(&rc_switch, &network, &pulse, now);
    AppRequest r;
    for (unsigned budget = 0;
         budget < 32 && osMessageQueueGet(commands, &r, NULL, 0) == osOK;
         budget++) {
      now = HAL_GetTick();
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
    if (RobotUart_TakeFault())
      RobotLink_TransportFault(&link, &network, now);
    uint8_t byte;
    uint32_t arrival;
    for (unsigned budget = 0; budget < 256 && RobotUart_Read(&byte, &arrival);
         budget++) {
      now = HAL_GetTick();
      if (now - arrival > 50) {
        RobotLink_TransportFault(&link, &network, now);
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
    CanActivity_Service(&health.activity);
    RobotLink_Step(&link, &network, &health, now, RobotUart_Write, NULL);
    service_host(now);
    /* Step checks the updated targets and cancels superseded TX before sending. */
    MotorNetwork_Step(&network, now, RobotCan_Send, NULL);
    BoardSignals_Update(&signals, &network.fsm, SIGNAL_FSM, now);
    DualDeviceReader_Step(&devices, now, device_send, NULL);
    if (FeedbackClock_Due(&publish, osKernelGetTickCount())) {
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
      if (++snapshot_sequence == 0) ++snapshot_sequence; /* Zero means unpublished. */
      taskEXIT_CRITICAL();
    }
    if ((network.rates[0].active || network.rates[1].active) &&
        xTaskGetTickCount() == tick) {
      pace_motors(tick);
      uint32_t wake = xTaskGetTickCount();
      if (wake != tick) {
        overruns += wake - tick - 1U;
        continue;
      }
    }
    uint32_t elapsed = osKernelGetTickCount() - tick;
    if (elapsed) {
      overruns += elapsed;
      osDelay(1);
    } else
      (void)osDelayUntil(tick + 1U);
  }
}
void RobotTelemetry_Task(void *argument) {
  (void)argument;
  for (;;) {
    RobotUart_Transmit();
    osDelay(1);
  }
}
