#include "pid_motor_sim.h"
static float clamp(float x,float lo,float hi) { return x<lo?lo:x>hi?hi:x; }
void PidMotor_ResetCommand(PidMotor *m)
{
    m->target=m->position; m->speed_target=0; m->speed_reference=m->velocity;
    m->tau_ff=0; m->integral=0; m->p_term=m->i_term=m->d_term=m->effort=0;
}
void PidMotor_Init(PidMotor *m)
{
    *m=(PidMotor){0}; m->kp=6; m->ki=2; m->kd=0.9f; m->acceleration=1;
    m->mode=SIM_POSITION; /* Explicit enable required after boot. */
}
static float pi_output(PidMotor *m,float dt,float derivative)
{
    const float limit=1.5f;
    float candidate=clamp(m->integral+m->error*dt,-2,2);
    m->p_term=m->kp*m->error; m->d_term=derivative;
    float raw=m->p_term+m->ki*candidate+m->d_term;
    if ((raw<=limit && raw>=-limit)||(raw>limit && m->error<0)||(raw< -limit && m->error>0))
        m->integral=candidate;
    m->i_term=m->ki*m->integral;
    return m->p_term+m->i_term+m->d_term;
}
void PidMotor_Step(PidMotor *m,float dt)
{
    float output=0;
    m->p_term=m->i_term=m->d_term=0;
    if (!m->enabled) {
        m->integral=0; m->error=0;
    } else switch(m->mode) {
    case SIM_POSITION:
        m->error=m->target-m->position;
        output=pi_output(m,dt,-m->kd*m->velocity);
        break;
    case SIM_ZERO:
        m->error=0; m->integral=0;
        break;
    case SIM_DAMPING:
        m->error=-m->velocity; m->integral=0;
        m->d_term=-m->kd*m->velocity; output=m->d_term;
        break;
    case SIM_MIT:
        m->error=m->target-m->position; m->integral=0;
        m->p_term=m->kp*m->error;
        m->d_term=m->kd*(m->speed_target-m->velocity);
        output=m->p_term+m->d_term+m->tau_ff;
        break;
    case SIM_SPEED: {
        float change=clamp(m->speed_target-m->speed_reference,-m->acceleration*dt,m->acceleration*dt);
        m->speed_reference+=change;
        m->error=m->speed_reference-m->velocity;
        output=pi_output(m,dt,0);
        break;
    }
    default: m->enabled=0; m->error=0; break;
    }
    m->effort=clamp(output,-1.5f,1.5f);
    /* Common mechanical plant. Disabled/zero-torque still coast and respond to load. */
    float acceleration=(m->effort-0.12f*m->velocity-m->load)/0.08f;
    m->velocity=clamp(m->velocity+acceleration*dt,-6,6);
    m->position+=m->velocity*dt;
    m->at_limit=0;
    if(!(m->mode==SIM_SPEED && m->speed_continuous)) {
    if(m->position>=12.57f) {m->at_limit=1;m->position=12.57f;if(m->velocity>0)m->velocity=0;}
    if(m->position<= -12.57f) {m->at_limit=1;m->position= -12.57f;if(m->velocity<0)m->velocity=0;}
    }
    if(m->enabled && (m->mode==SIM_POSITION||m->mode==SIM_MIT))m->error=m->target-m->position;
    if(m->enabled && m->mode==SIM_SPEED)m->error=m->speed_reference-m->velocity;
}
