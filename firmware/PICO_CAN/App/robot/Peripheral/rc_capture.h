#ifndef ROBOT_RC_CAPTURE_H
#define ROBOT_RC_CAPTURE_H
#include "Modules/rc_switch.h"
void RcCapture_Start(void);
RcPulse RcCapture_Read(void);
#endif
