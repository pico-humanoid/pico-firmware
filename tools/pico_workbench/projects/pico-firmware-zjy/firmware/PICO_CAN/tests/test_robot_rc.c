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
  test_group(0x000b);
  test_group(0x001b);
  puts("CH5 debounce, startup-low interlock, and signal-loss latch OK");
}
