#ifndef PID_MOTOR_SIM_H
#define PID_MOTOR_SIM_H
#include <stdint.h>
typedef enum { SIM_POSITION=0, SIM_ZERO=1, SIM_DAMPING=2, SIM_MIT=3, SIM_SPEED=4 } SimMode;
typedef struct {
    float target, position, velocity, effort, error, integral;
    float kp, ki, kd, load, p_term, i_term, d_term;
    float speed_target, speed_reference, tau_ff, acceleration;
    uint32_t mode, enabled, fault, rejected, last_reject, speed_continuous, at_limit;
} PidMotor;
void PidMotor_Init(PidMotor *m);
void PidMotor_ResetCommand(PidMotor *m);
void PidMotor_Step(PidMotor *m, float dt);
#endif
