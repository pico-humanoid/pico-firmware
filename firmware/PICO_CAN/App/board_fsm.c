#include "board_fsm.h"

static void start(BoardFsm *fsm, BoardFsmMode target, uint32_t now)
{
    fsm->target = target;
    fsm->started_ms = now;
    fsm->acks = 0;
    fsm->pending = true;
}

void BoardFsm_Begin(BoardFsm *fsm, uint32_t now, bool local_ok)
{
    BoardFsm_BeginGroup(fsm, now, BOARD_FSM_ALL_ACKS, local_ok);
}

void BoardFsm_BeginGroup(BoardFsm *fsm, uint32_t now, uint16_t required, bool local_ok)
{
    *fsm = (BoardFsm){.state = BOARD_FSM_SELF_CHECK, .required = required};
    start(fsm, BOARD_FSM_ZERO_TORQUE, now);
    if (!local_ok || !required) {
        fsm->state = BOARD_FSM_FAULT;
        fsm->fault = BOARD_FSM_LOCAL_CHECK_FAILED;
        fsm->pending = false;
    }
}

BoardFsmReply BoardFsm_Request(BoardFsm *fsm, BoardFsmMode mode, uint32_t now)
{
    if (mode != BOARD_FSM_ZERO_TORQUE && mode != BOARD_FSM_DAMPING &&
        mode != BOARD_FSM_DEBUG_RESERVED) return BOARD_FSM_BAD_MODE;
    if (fsm->state == BOARD_FSM_FAULT) return BOARD_FSM_LOCKED;
    if (fsm->pending) return BOARD_FSM_BUSY;
    if (fsm->state == mode) return BOARD_FSM_ALREADY;
    start(fsm, mode, now);
    return BOARD_FSM_ACCEPTED;
}

void BoardFsm_Step(BoardFsm *fsm, uint32_t now, uint16_t confirmed)
{
    if (!fsm->pending) return;
    if (now - fsm->started_ms >= BOARD_FSM_TIMEOUT_MS) {
        fsm->fault = fsm->state == BOARD_FSM_SELF_CHECK
            ? BOARD_FSM_SELF_CHECK_TIMEOUT : BOARD_FSM_MODE_TIMEOUT;
        fsm->state = BOARD_FSM_FAULT;
        fsm->pending = false;
        return;
    }
    fsm->acks |= confirmed & fsm->required;
    if (fsm->acks == fsm->required) {
        fsm->state = fsm->target;
        fsm->entered_ms = now;
        fsm->pending = false;
    }
}

/* A real disarm must supersede an incomplete transition and collect new ACKs. */
void BoardFsm_RequestDisarm(BoardFsm *fsm, uint32_t now)
{
    if (fsm->state != BOARD_FSM_FAULT) start(fsm, BOARD_FSM_ZERO_TORQUE, now);
}

bool BoardFsm_LedOn(const BoardFsm *fsm, uint32_t now)
{
    if (fsm->pending || fsm->state < BOARD_FSM_ZERO_TORQUE ||
        fsm->state > BOARD_FSM_DEBUG_RESERVED) return false;
    const unsigned flashes = (unsigned)fsm->state;
    const uint32_t end = 400U * (flashes - 1U) + 200U;
    const uint32_t phase = (now - fsm->entered_ms) % (end + 1000U);
    return phase < end && phase % 400U < 200U;
}

const char *BoardFsm_ModeName(BoardFsmMode mode)
{
    switch (mode) {
        case BOARD_FSM_SELF_CHECK: return "SELF_CHECK";
        case BOARD_FSM_ZERO_TORQUE: return "ZERO_TORQUE";
        case BOARD_FSM_DAMPING: return "DAMPING";
        case BOARD_FSM_DEBUG_RESERVED: return "DEBUG_RESERVED";
        case BOARD_FSM_FAULT: return "FAULT_LOCKED";
    }
    return "UNKNOWN";
}

const char *BoardFsm_FaultName(BoardFsmFault fault)
{
    switch (fault) {
        case BOARD_FSM_NO_FAULT: return "NONE";
        case BOARD_FSM_LOCAL_CHECK_FAILED: return "LOCAL_CHECK_FAILED";
        case BOARD_FSM_SELF_CHECK_TIMEOUT: return "SELF_CHECK_TIMEOUT";
        case BOARD_FSM_MODE_TIMEOUT: return "MODE_TIMEOUT";
    }
    return "UNKNOWN";
}
