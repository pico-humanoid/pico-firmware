#include "board_fsm_app.h"
#include "board_fsm.h"
#include "board_rc.h"
#include "board_signals.h"

static BoardSignals signals;
#include "board_fsm_checks.h"

#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *serial;
static BoardFsm fsm;
enum { RC_OFF, RC_WAIT, RC_ACTIVE, RC_LOST };
static struct {
    unsigned control, count;
    uint32_t last_stable;
    RcPulse pulse;
    BoardFsmMode candidate;
} rc;
static const char *const owners[] = {"OFF", "WAIT", "ACTIVE", "LOST"};
static uint8_t drop_next;
static uint8_t drop_active;
static bool built_in_checks_ok;
static uint32_t last_status_ms;
static char input[24];
static size_t input_used;
static bool discard_line;

static void update_signals(uint32_t now);

// The IRQ only stores bytes. The main loop parses lines and sends replies.
enum { RX_CAPACITY = 128 };
static volatile uint8_t rx_bytes[RX_CAPACITY];
static volatile unsigned rx_head;
static volatile unsigned rx_tail;
static volatile bool rx_overflow;

void BoardFsmApp_UartIrq(void)
{
    const uint32_t flags = serial->Instance->ISR;
    const uint32_t errors = flags & (UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE);
    if (errors == 0U && (flags & UART_FLAG_RXNE) == 0U) return;

    uint8_t byte = 0; // NUL marks a receive error and invalidates the current line.
    if ((flags & UART_FLAG_RXNE) != 0U) {
        const uint8_t received = (uint8_t)serial->Instance->RDR;
        if (errors == 0U) byte = received;
    }
    if (errors != 0U) {
        __HAL_UART_CLEAR_FLAG(serial, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    }

    const unsigned next = (rx_head + 1U) % RX_CAPACITY;
    if (next == rx_tail) {
        rx_overflow = true;
    } else {
        rx_bytes[rx_head] = byte;
        rx_head = next;
    }
}

static void send(const char *text)
{
    (void)HAL_UART_Transmit(serial, (const uint8_t *)text, (uint16_t)strlen(text), 40U);
}

static void status(void)
{
    char line[320];
    (void)snprintf(line, sizeof line,
        "# FSM_STATE,t_ms=%lu,source=SIMULATED,state=%s,target=%s,pending=%u,"
        "ack1=%u,ack2=%u,fault=%s,drop_next=%u,led_scheme=COUNTED,io=PB1_PB2_PB0,"
        "rc=%s,ch5=%d,width_us=%lu,period_us=%lu\r\n",
        (unsigned long)HAL_GetTick(), BoardFsm_ModeName(fsm.state),
        BoardFsm_ModeName(fsm.target), (unsigned)fsm.pending,
        (unsigned)((fsm.acks & 1U) != 0U), (unsigned)((fsm.acks & 2U) != 0U),
        BoardFsm_FaultName(fsm.fault), (unsigned)drop_next, owners[rc.control],
        rc.count == 3 ? (int)rc.candidate - (int)BOARD_FSM_ZERO_TORQUE : -1,
        (unsigned long)rc.pulse.width_us, (unsigned long)rc.pulse.period_us);
    send(line);
}

static bool board_check(void)
{
    return built_in_checks_ok &&
        serial->Instance == LPUART1 &&
        serial->Init.BaudRate == 115200U &&
        serial->Init.WordLength == UART_WORDLENGTH_8B &&
        serial->Init.Parity == UART_PARITY_NONE &&
        serial->Init.StopBits == UART_STOPBITS_1 &&
        serial->Init.Mode == UART_MODE_TX_RX;
}

static void begin(uint32_t now)
{
    drop_active = drop_next;
    drop_next = 0;
    memset(&rc, 0, sizeof rc);
    BoardFsm_Begin(&fsm, now, board_check());
    update_signals(now);
    status();
}

static void result(const char *name, int passed)
{
    char line[110];
    (void)snprintf(line, sizeof line, "# FSM_CASE,%s,%s\r\n", name, passed ? "PASS" : "FAIL");
    send(line);
}

static bool run_checks(void)
{
    const unsigned failures = BoardFsm_RunChecks(result);
    send(failures == 0 ? "# FSM_TEST_RESULT=PASS,scope=BOARD_LOGIC_ONLY\r\n"
                       : "# FSM_TEST_RESULT=FAIL,scope=BOARD_LOGIC_ONLY\r\n");
    return failures == 0;
}

static const char *reply_name(BoardFsmReply reply)
{
    switch (reply) {
        case BOARD_FSM_ACCEPTED: return "ACCEPTED";
        case BOARD_FSM_ALREADY: return "ALREADY";
        case BOARD_FSM_BUSY: return "BUSY";
        case BOARD_FSM_LOCKED: return "FAULT_LOCKED";
        case BOARD_FSM_BAD_MODE: return "BAD_MODE";
    }
    return "UNKNOWN";
}

static void reply(const char *command, const char *reason)
{
    char line[100];
    (void)snprintf(line, sizeof line, "# FSM_REPLY,command=%s,result=%s\r\n", command, reason);
    send(line);
}

static void help(void)
{
    send("# FSM_COMMANDS: STATUS | RCON | ZERO | DAMP | DEBUG | MISS1 | MISS2 | RESET | TEST | HELP\r\n");
}

static BoardFsmMode decode(RcPulse p)
{
    if (p.period_us >= 8000 && p.period_us <= 30000) {
        if (p.width_us >= 1800 && p.width_us <= 2100) return BOARD_FSM_ZERO_TORQUE;
        if (p.width_us >= 1350 && p.width_us <= 1650) return BOARD_FSM_DAMPING;
        if (p.width_us >= 900 && p.width_us <= 1200) return BOARD_FSM_DEBUG_RESERVED;
    }
    return BOARD_FSM_FAULT;
}

static void remote_step(RcPulse p, uint32_t now)
{
    if (fsm.state == BOARD_FSM_FAULT || rc.control == RC_OFF) return;
    if (rc.control == RC_ACTIVE && now - rc.last_stable >= 100U) {
        rc.control = RC_LOST;
        rc.count = 0;
        fsm.state = BOARD_FSM_FAULT;
        fsm.fault = BOARD_FSM_RC_LOST;
        fsm.pending = false;
        return;
    }
    if (now - p.at_ms > 30U) {
        rc.count = 0;
        rc.pulse.width_us = rc.pulse.period_us = 0;
        return;
    }
    if (p.sequence == rc.pulse.sequence) return;
    BoardFsmMode mode = decode(p);
    if (p.sequence - rc.pulse.sequence != 1 || p.at_ms - rc.pulse.at_ms > 32U ||
        rc.candidate != mode) rc.count = 0;
    rc.pulse = p;
    rc.candidate = mode;
    if (mode == BOARD_FSM_FAULT) {
        rc.count = 0;
        return;
    }
    if (rc.count < 3) ++rc.count;
    if (rc.count < 3 || (rc.control == RC_WAIT && mode != BOARD_FSM_ZERO_TORQUE)) return;
    rc.control = RC_ACTIVE;
    rc.last_stable = p.at_ms;
    // Withdraw an unconfirmed request when the switch changes.
    if (fsm.pending && fsm.target != mode) {
        fsm.pending = false;
        fsm.target = fsm.state;
        fsm.acks = BOARD_FSM_ALL_ACKS;
    }
    if (BoardFsm_Request(&fsm, mode, now) == BOARD_FSM_ACCEPTED) {
        drop_active = drop_next;
        drop_next = 0;
    }
}

static void command(uint32_t now)
{
    if (strcmp(input, "STATUS") == 0) {
        status();
    } else if (strcmp(input, "RCON") == 0) {
        if (fsm.pending || fsm.state != BOARD_FSM_ZERO_TORQUE || rc.control != RC_OFF) {
            reply(input, "NOT_READY");
        } else {
            rc.control = RC_WAIT;
            rc.pulse.sequence = RcCapture_Read().sequence;
            reply(input, "ACCEPTED");
        }
        status();
    } else if (strcmp(input, "HELP") == 0) {
        help();
    } else if (strcmp(input, "TEST") == 0) {
        if (fsm.pending) reply(input, "BUSY");
        else (void)run_checks();
    } else if (strcmp(input, "RESET") == 0) {
        if (fsm.pending) reply(input, "BUSY");
        else {
            reply(input, "ACCEPTED");
            begin(now);
        }
    } else if (strcmp(input, "MISS1") == 0 || strcmp(input, "MISS2") == 0) {
        if (fsm.pending || fsm.state == BOARD_FSM_FAULT) {
            reply(input, fsm.pending ? "BUSY" : "FAULT_LOCKED");
        } else {
            drop_next = input[4] == '1' ? 1U : 2U;
            reply(input, "ARMED_FOR_NEXT_TRANSITION");
        }
    } else {
        BoardFsmMode mode;
        if (strcmp(input, "ZERO") == 0) mode = BOARD_FSM_ZERO_TORQUE;
        else if (strcmp(input, "DAMP") == 0) mode = BOARD_FSM_DAMPING;
        else if (strcmp(input, "DEBUG") == 0) mode = BOARD_FSM_DEBUG_RESERVED;
        else {
            reply("UNKNOWN", "BAD_COMMAND");
            return;
        }
        if (rc.control != RC_OFF && fsm.state != BOARD_FSM_FAULT) {
            if (mode != BOARD_FSM_ZERO_TORQUE) {
                reply(input, "RC_CONTROL");
                status();
                return;
            }
            memset(&rc, 0, sizeof rc);
            if (fsm.pending) {
                fsm.pending = false;
                fsm.target = fsm.state;
                fsm.acks = BOARD_FSM_ALL_ACKS;
            }
        }
        const BoardFsmReply response = BoardFsm_Request(&fsm, mode, now);
        if (response == BOARD_FSM_ACCEPTED) {
            drop_active = drop_next;
            drop_next = 0;
            update_signals(now);
        }
        reply(input, reply_name(response));
        status();
    }
}

static void receive(void)
{
    for (unsigned count = 0; count < sizeof input; ++count) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if (rx_overflow) {
            // A gap in the queue makes any incomplete command unsafe to interpret.
            rx_tail = rx_head;
            rx_overflow = false;
            input_used = 0;
            discard_line = true;
        }
        if (rx_tail == rx_head) {
            __set_PRIMASK(primask);
            return;
        }
        const uint8_t ch = rx_bytes[rx_tail];
        rx_tail = (rx_tail + 1U) % RX_CAPACITY;
        __set_PRIMASK(primask);
        if (ch == '\r' || ch == '\n') {
            if (discard_line) reply("INVALID_LINE", "DISCARDED");
            else if (input_used != 0) {
                input[input_used] = '\0';
                command(HAL_GetTick());
            }
            discard_line = false;
            input_used = 0;
            // Give the state update priority before handling another command.
            return;
        }
        if (discard_line) continue;
        if ((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9')) {
            if (input_used < sizeof input - 1U) input[input_used++] = (char)ch;
            else discard_line = true;
        } else {
            discard_line = true;
        }
    }
}

static void update_signals(uint32_t now)
{
    BoardSignals_Update(&signals, &fsm, SIGNAL_FSM, now);
}

void BoardFsmApp_Init(UART_HandleTypeDef *uart)
{
    signals = (BoardSignals){0};
    serial = uart;
    RcCapture_Start();
    __HAL_UART_SEND_REQ(serial, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(serial, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    HAL_NVIC_SetPriority(LPUART1_IRQn, 0, 0);
    __HAL_UART_ENABLE_IT(serial, UART_IT_ERR);
    __HAL_UART_ENABLE_IT(serial, UART_IT_RXNE);
    HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    send("# PICO_BOARD_FSM=1,source=SIMULATED,can=OFF,motor_commands=OFF,uart_rx=IRQ,led_scheme=COUNTED,io=PB1_PB2_PB0\r\n");
    help();
    built_in_checks_ok = run_checks();
    last_status_ms = HAL_GetTick();
    begin(last_status_ms);
}

void BoardFsmApp_Step(void)
{
    const RcPulse pulse = RcCapture_Read();
    const uint32_t now = HAL_GetTick();
    const BoardFsm before = fsm;
    const unsigned owner = rc.control;
    remote_step(pulse, now);
    const uint8_t simulated = BoardFsm_SimulatedAcks(now - fsm.started_ms, drop_active);
    BoardFsm_Step(&fsm, now, simulated);
    update_signals(now);
    if (fsm.state != before.state || fsm.target != before.target || owner != rc.control ||
        fsm.acks != before.acks || now - last_status_ms >= (rc.control == RC_WAIT ||
        rc.control == RC_ACTIVE ? 250U : 1000U)) {
        last_status_ms = now;
        status();
    }
    receive();
}
