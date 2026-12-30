#include "Modules/rc_switch.h"
#include <assert.h>
#include <stdio.h>

static void feed(RcSwitch *r, MotorNetwork *n, uint32_t *seq, uint32_t *ms,
                 uint32_t width) {
  *ms += 20;
  RcPulse p = {.sequence=++*seq,.at_ms=*ms,.width_us=width,.period_us=20000};
  RcSwitch_Step(r,n,&p,*ms);
}
static void test_group(uint16_t members) {
  MotorNetwork n; RcSwitch r={.need_low=true}; uint32_t seq=0, ms=0;
  MotorNetwork_Init(&n,0,members);
  /* Model the completed boot self-check; network transitions are tested elsewhere. */
  n.fsm.state=n.fsm.target=BOARD_FSM_ZERO_TORQUE; n.fsm.pending=false;
  n.disarm_confirmed=true;
  for(unsigned i=0;i<7;i++) {
    if (!(members & (1U << i))) continue;
    n.motors[i].phase=MOTOR_IDLE; n.motors[i].position_seen=true;
    n.motors[i].velocity_seen=true; n.motors[i].position_ms=0;
    n.motors[i].velocity_ms=0; n.motors[i].measured_velocity=0;
  }
  /* Positions 2 and 1 cannot acquire the motor bus. */
  for(int i=0;i<3;i++) feed(&r,&n,&seq,&ms,1000);
  assert(!n.rc_owns_modes && n.fsm.target==BOARD_FSM_ZERO_TORQUE);
  for(int i=0;i<5;i++) feed(&r,&n,&seq,&ms,1500);
  assert(!n.rc_owns_modes && n.fsm.target==BOARD_FSM_ZERO_TORQUE);
  /* Position 0 is the long pulse on this transmitter. */
  for(int i=0;i<3;i++) feed(&r,&n,&seq,&ms,2030);
  assert(n.rc_owns_modes && n.fsm.target==BOARD_FSM_ZERO_TORQUE);
  /* A moving member still blocks ZERO -> DAMPING. Valid frames while waiting
     for 0 are not a link loss, nor permission to replay a refused request. */
  n.motors[2].measured_velocity = 0.2f;
  for(int i=0;i<3;i++) feed(&r,&n,&seq,&ms,1500);
  assert(r.need_low && n.fsm.target == BOARD_FSM_ZERO_TORQUE);
  n.motors[2].measured_velocity = 0;
  for(int i=0;i<6;i++) feed(&r,&n,&seq,&ms,1500);
  assert(!n.fault_latched && r.need_low && n.fsm.target == BOARD_FSM_ZERO_TORQUE);
  for(int i=0;i<3;i++) feed(&r,&n,&seq,&ms,2030);
  assert(!r.need_low);
  for(unsigned i=0;i<7;i++) n.motors[i].position_ms=n.motors[i].velocity_ms=ms;
  /* Same radio, now in confirmed DEBUG with ID1 driving and ID3 coasting. */
  MotorNetwork debug = n;
  RcSwitch dr = r;
  uint32_t ds = seq, dt = ms;
  for(int i=0;i<3;i++) feed(&dr,&debug,&ds,&dt,1000);
  assert(debug.fsm.pending && debug.fsm.target==BOARD_FSM_DEBUG_RESERVED);
  BoardFsm_Step(&debug.fsm,dt,0x7f);
  for(unsigned i=0;i<7;i++) debug.motors[i].phase=MOTOR_IDLE;
  RobotMotor *active=&debug.motors[0];
  active->phase=MOTOR_ACTIVE;
  active->feedback_seen=true;
  active->feedback_ms=active->command_ms=dt;
  active->feedback=(RsFeedback){.mode=2,.velocity=-8};
  active->command=(RsCommand){.torque=0.5f};
  debug.motors[2].measured_velocity=0.2f;
  for(int i=0;i<3;i++) feed(&dr,&debug,&ds,&dt,1500);
  assert(!dr.need_low && debug.fsm.target==BOARD_FSM_DAMPING);
  assert(active->phase==MOTOR_ACTIVE && active->command.kd>0 && !active->command.torque);
  assert(debug.motors[2].phase==MOTOR_STOP_WAIT && debug.motors[2].enable_after_stop);
  for(int i=0;i<6;i++) feed(&dr,&debug,&ds,&dt,1500);
  assert(!debug.fault_latched && debug.mode_lease_ms==dt);
  /* A three-frame damping selection makes exactly one request. */
  for(int i=0;i<3;i++) feed(&r,&n,&seq,&ms,1500);
  assert(n.fsm.target==BOARD_FSM_DAMPING);
  /* Every fresh PWM renews the short receiver lease. */
  for(int i=0;i<6;i++) feed(&r,&n,&seq,&ms,1500);
  RcPulse stale={.sequence=seq,.at_ms=ms,.width_us=1500,.period_us=20000};
  RcSwitch_Step(&r,&n,&stale,ms+ROBOT_COMMAND_LEASE_MS);
  assert(n.fault_latched && n.stop_reason==MOTOR_STOP_RC_SIGNAL);
}
int main(void) {
  test_group(0x007f);
  puts("CH5 debounce, startup-low interlock, and signal-loss latch OK");
}
