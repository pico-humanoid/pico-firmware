#ifndef PICO_BOARD_SIGNALS_H
#define PICO_BOARD_SIGNALS_H

#include "board_fsm.h"
#include "status_pins.h"

/* Only RcBench waits for ownership. The full robot can operate without RC. */
typedef enum {
    SIGNAL_FSM, SIGNAL_NO_RC, SIGNAL_INVALID_PWM, SIGNAL_WAIT_LOW, SIGNAL_READY
} SignalInput;

typedef struct {
    uint32_t since;
    unsigned previous;
    bool chirp_done;
} BoardSignals;

/* Single writer in the application loop. No delays, timers, RTOS calls or
 * changes to the control state. Unsigned tick subtraction tolerates wrap. */
static inline void BoardSignals_Update(BoardSignals *signals, const BoardFsm *fsm,
                                       SignalInput input, uint32_t now)
{
    enum { CHECKING = 10, SWITCHING, LOCKED, NO_RC, INVALID_PWM, WAIT_LOW, READY_TO_ARM };
    unsigned mode;
    if (fsm->state == BOARD_FSM_FAULT) mode = LOCKED;
    else if (fsm->state == BOARD_FSM_SELF_CHECK) mode = CHECKING;
    else if (fsm->pending) mode = SWITCHING;
    else if (input == SIGNAL_NO_RC) mode = NO_RC;
    else if (input == SIGNAL_INVALID_PWM) mode = INVALID_PWM;
    else if (input == SIGNAL_WAIT_LOW) mode = WAIT_LOW;
    else if (input == SIGNAL_READY) mode = READY_TO_ARM;
    else mode = (unsigned)fsm->state;

    if (mode != signals->previous) {
        signals->previous = mode;
        signals->since = now;
        signals->chirp_done = false;
    }
    const uint32_t elapsed = now - signals->since;
    bool green = false, red = false, buzzer = false;
    switch (mode) {
    case BOARD_FSM_ZERO_TORQUE:
    case BOARD_FSM_DAMPING:
    case BOARD_FSM_DEBUG_RESERVED:
        green = BoardFsm_LedOn(fsm, now);
        /* Sound the count only once per confirmed mode, not on every group. */
        if (elapsed >= mode * 160U) signals->chirp_done = true;
        buzzer = !signals->chirp_done && elapsed % 160U < 65U;
        break;
    case READY_TO_ARM:
        green = true;
        break;
    case CHECKING:
        red = true;
        green = elapsed < 100U;
        break;
    case SWITCHING:
        red = elapsed % 500U < 250U;
        break;
    case NO_RC:
    case INVALID_PWM:
    case WAIT_LOW: {
        const uint32_t phase = elapsed % 2000U;
        const unsigned count = mode == NO_RC ? 1U : mode == INVALID_PWM ? 2U : 3U;
        red = phase < count * 300U && phase % 300U < 120U;
        break;
    }
    case LOCKED:
    default: {
        const uint32_t phase = elapsed % 2000U;
        red = phase % 250U < 125U;
        buzzer = phase < 100U || (phase >= 250U && phase < 350U);
        break;
    }
    }
    StatusPins_Write(green, red, buzzer);
}
#endif
