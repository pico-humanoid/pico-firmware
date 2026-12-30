#include "board_signals.h"
#include <assert.h>

static BoardSignals signals;
static BoardFsm fsm;
static bool led, red, buzz;
static unsigned writes;

void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned level)
{
    assert(port == GPIOB);
    assert(level == GPIO_PIN_SET || level == GPIO_PIN_RESET);
    ++writes;
    if (pin == GPIO_PIN_1) led = level != PICO_LEDS_ACTIVE_LOW;
    else if (pin == GPIO_PIN_2) red = level != PICO_LEDS_ACTIVE_LOW;
    else if (pin == GPIO_PIN_0) buzz = level;
    else assert(0);
}

static void check(uint32_t now, SignalInput input, bool g, bool r, bool b)
{
    writes = 0;
    BoardSignals_Update(&signals, &fsm, input, now);
    assert(writes == 3 && led == g && red == r && buzz == b);
}

static void check_group(uint32_t start, unsigned count)
{
    const uint32_t group = 400 * count + 800;
    for (uint32_t t = 0; t < 2 * group; ++t) {
        const uint32_t phase = t % group;
        bool light = phase < 400 * count && phase % 400 < 200;
        bool beep = t < 160 * count && t % 160 < 65;
        check(start + t, SIGNAL_FSM, light, false, beep);
    }
}

int main(void)
{
    uint32_t t = UINT32_MAX - 200;
    BoardFsm_BeginGroup(&fsm, t, 0x007f, true);
    check(t, SIGNAL_FSM, true, true, false);
    check(t + 100, SIGNAL_FSM, false, true, false);
    t += 150;
    BoardFsm_Step(&fsm, t, 0x007f);
    check_group(t, 1); /* crosses tick wrap */
    for (unsigned count = 2; count <= 3; ++count) {
        t += 5000;
        assert(BoardFsm_Request(&fsm, (BoardFsmMode)count, t) == BOARD_FSM_ACCEPTED);
        check(t, SIGNAL_FSM, false, true, false);
        BoardFsm_Step(&fsm, t + 250, 0x000f);
        check(t + 250, SIGNAL_FSM, false, false, false);
        t += 300;
        BoardFsm_Step(&fsm, t, 0x0070);
        check_group(t, count);
    }
    t += 5000;
    BoardFsm_RequestDisarm(&fsm, t);
    BoardFsm_Step(&fsm, t + 900, 0);
    assert(fsm.fault == BOARD_FSM_MODE_TIMEOUT);
    t += 900;
    for (unsigned ms = 0; ms < 10000; ++ms) {
        unsigned phase = ms % 5000;
        check(t + ms, SIGNAL_NO_RC, false, phase % 250 < 125,
              phase < 100 || (250 <= phase && phase < 350));
    }
    t += 10000;
    BoardFsm_BeginGroup(&fsm, t, 0x3fff, true);
    check(t, SIGNAL_FSM, true, true, false);
    BoardFsm_Step(&fsm, t + 900, 0x007f);
    check(t + 900, SIGNAL_FSM, false, true, true);
    assert(fsm.fault == BOARD_FSM_SELF_CHECK_TIMEOUT);
    t += 1000;
    BoardFsm_BeginGroup(&fsm, t, 1, true);
    BoardFsm_Step(&fsm, t, 1);
    for (unsigned count = 1; count <= 3; ++count) {
        SignalInput input = count == 1 ? SIGNAL_NO_RC :
                            count == 2 ? SIGNAL_INVALID_PWM : SIGNAL_WAIT_LOW;
        for (unsigned ms = 0; ms < 2000; ++ms)
            check(t + ms, input, false, ms < count * 300 && ms % 300 < 120, false);
        t += 2000;
    }
    check(t++, SIGNAL_READY, true, false, false);
    BoardFsm_Begin(&fsm, t, false);
    check(t, SIGNAL_FSM, false, true, true);
    return 0;
}
