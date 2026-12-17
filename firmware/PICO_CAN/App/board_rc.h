#ifndef BOARD_RC_H
#define BOARD_RC_H
#include <stdint.h>
typedef struct {
    uint32_t sequence, at_ms, width_us, period_us;
} RcPulse;
void RcCapture_Start(void);
RcPulse RcCapture_Read(void);
#endif
