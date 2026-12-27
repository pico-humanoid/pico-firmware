#ifndef ROBOT_MOTOR_NETWORK_H
#define ROBOT_MOTOR_NETWORK_H
#include "Peripheral/rs_motor.h"
#include "board_fsm.h"
typedef enum {
  MOTOR_IDLE,
  MOTOR_STOP_WAIT,
  MOTOR_MODE_WRITE,
  MOTOR_MODE_QUERY,
  MOTOR_MODE_WAIT,
  MOTOR_WD_WRITE,
  MOTOR_WD_QUERY,
  MOTOR_WD_WAIT,
  MOTOR_ZERO,
  MOTOR_ENABLE,
  MOTOR_ENABLE_WAIT,
  MOTOR_ACTIVE,
  MOTOR_FAULT
} MotorPhase;
typedef struct {
  MotorPhase phase;
  RsFeedback feedback;
  RsCommand command;
  float measured_position, measured_velocity;
  uint32_t position_ms, velocity_ms, feedback_ms, phase_ms, next_tx_ms,
      command_ms, stop_sent_ms;
  uint32_t rx_count, invalid, fault_word, warning_word;
  uint32_t last_damping_ms;
  float last_damping_kd; /* Gain in the last submitted damping frame, not a task tick. */
  bool position_seen, velocity_seen, feedback_seen, enable_after_stop,
      stop_submitted;
} RobotMotor;
enum {
  MOTOR_STOP_UNKNOWN = 0,
  MOTOR_STOP_FEEDBACK_AGE,
  MOTOR_STOP_COMMAND_AGE,
  MOTOR_STOP_EFFORT,
  MOTOR_STOP_HANDSHAKE,
  MOTOR_STOP_MOTOR_FAULT,
  MOTOR_STOP_SET_REJECT,
  MOTOR_STOP_TRANSPORT,
  MOTOR_STOP_REQUEST,
  MOTOR_STOP_CAN_FATAL,
  MOTOR_STOP_NEW_SESSION,
  MOTOR_STOP_HOST_LEASE,
  MOTOR_STOP_FSM_TIMEOUT,
  MOTOR_STOP_RC_SIGNAL
};
typedef enum { MODE_LOCAL, MODE_LINK, MODE_RC } RobotModeSource;
/* One scheduler per motor bus. Bits 0..6 are local to that bus. The
 * scheduler advances next_us by whole microseconds, retaining the remainder
 * in fraction. The pending mask tracks drives still awaiting a reply. */
typedef struct {
  uint8_t active, cursor, pending;
  bool started;
  uint32_t next_us, fraction, missed, deferred, max_gap_us, max_late_us;
  uint32_t sent[ROBOT_MOTORS_PER_BUS], last_rx_us[ROBOT_MOTORS_PER_BUS];
  uint8_t seen;
} MotorRate;
typedef struct {
  BoardFsm fsm;
  RobotModeSource mode_source;
  uint32_t mode_lease_ms;
  bool disarm_confirmed, rc_owns_modes, damping_takeover;
  uint16_t damping_sent;
  /* Exclusive USART1 writer in confirmed DEBUG. Bits use internal id-1. */
  uint16_t host_controlled;
  uint32_t damping_sent_ms[ROBOT_MOTOR_COUNT];
  RobotMotor motors[ROBOT_MOTOR_COUNT];
  uint8_t cursor[2], poll_cursor[2];
  uint32_t next_poll_ms[2];
  uint16_t stop_pending;
  bool fault_latched;
  /* RobotComm binds the hardware cancellation hook. Coalesce any stop or
     mode changes in one tick before submitting the next CAN frame. */
  bool abort_pending;
  void (*abort_tx)(void);
  /* First stop reason, for the diagnostic R14_DEBUG frame. */
  uint8_t stop_reason, stop_motor;
  /* Volatile group preset, independent of individual MIT debug gains. */
  uint16_t damping_kd_milli;
  MotorRate rates[ROBOT_MOTOR_BUSES]; /* CAN2 then CAN3 */
} MotorNetwork;
typedef bool (*RobotMotorSend)(void *context, uint8_t bus,
                               const CanFrame *frame, uint32_t now);
void MotorNetwork_Init(MotorNetwork *n, uint32_t now, uint16_t members);
/* Earliest enabled TIM2 deadline, including wrap. False when neither bus needs a slot. */
bool MotorNetwork_NextSlot(const MotorNetwork *n, uint32_t us, uint32_t *deadline);
void MotorNetwork_RateStep(MotorNetwork *n, uint32_t now, uint32_t us,
                           RobotMotorSend send, void *ctx);
bool MotorNetwork_SetDampingKd(MotorNetwork *n, uint16_t milli, uint32_t now);
bool MotorNetwork_KeepDamping(MotorNetwork *n, RobotModeSource source, uint32_t now);
bool MotorNetwork_RequestMode(MotorNetwork *n, BoardFsmMode mode, RobotModeSource source,
                              uint32_t now);
bool MotorNetwork_Enable(MotorNetwork *n, uint8_t id, uint32_t now);
bool MotorNetwork_Disable(MotorNetwork *n, uint8_t id, uint32_t now);
bool MotorNetwork_SetCommand(MotorNetwork *n, uint8_t id, const RsCommand *c,
                             uint32_t now);
typedef struct {
  uint32_t received_ms;
  uint16_t mask;
  RsCommand motor[ROBOT_MOTOR_COUNT];
} RobotHostBatch;
/* RobotComm only. A neutral batch arms its idle targets in confirmed DEBUG. */
bool MotorNetwork_HostBatch(MotorNetwork *n, const RobotHostBatch *batch, uint32_t now);
void MotorNetwork_StopAll(MotorNetwork *n, uint32_t now);
void MotorNetwork_StopAllCode(MotorNetwork *n, uint32_t now, uint8_t reason,
                              uint8_t motor);
void MotorNetwork_OnFrame(MotorNetwork *n, uint8_t bus, const CanFrame *f);
void MotorNetwork_CheckSafety(MotorNetwork *n, uint32_t now);
void MotorNetwork_Step(MotorNetwork *n, uint32_t now, RobotMotorSend send,
                       void *ctx);
#endif
