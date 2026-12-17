#include <stdbool.h>
#include "gpio.h"
#include <assert.h>

static unsigned written, inits;
static bool enabled;

void fake_gpioa_clock_enable(void) { }
void fake_gpiob_clock_enable(void) { enabled = true; }

void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState level)
{
    assert(enabled && !inits && port == GPIOB);
    assert(pin == GPIO_PIN_0 || pin == GPIO_PIN_1 || pin == GPIO_PIN_2);
    assert(level == (PICO_LEDS_ACTIVE_LOW && pin != GPIO_PIN_0 ? GPIO_PIN_SET : GPIO_PIN_RESET));
    written |= pin;
}
void HAL_GPIO_Init(void *port, const GPIO_InitTypeDef *cfg)
{
    assert(enabled && port == GPIOB);
    assert(written == 7 && cfg->Pin == 7);
    assert(cfg->Mode == GPIO_MODE_OUTPUT_PP && cfg->Pull == GPIO_NOPULL);
    ++inits;
}
int main(void)
{
    MX_GPIO_Init();
    assert(inits == 1);
    return 0;
}
