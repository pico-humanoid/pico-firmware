#ifndef PICO_STATUS_PINS_H
#define PICO_STATUS_PINS_H

#include "stm32g4xx_hal.h"
#include <stdbool.h>

/* PICO base board. PB0 drives Q1, not the buzzer load directly. */
#define STATUS_BUZZER GPIO_PIN_0
#define STATUS_GREEN  GPIO_PIN_1
#define STATUS_RED    GPIO_PIN_2
#define STATUS_PINS   (STATUS_BUZZER | STATUS_GREEN | STATUS_RED)

static inline void StatusLed_Write(uint16_t pin, bool on)
{
#if PICO_LEDS_ACTIVE_LOW
    on = !on;
#endif
    HAL_GPIO_WritePin(GPIOB, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline void StatusPins_Write(bool green, bool red, bool buzzer)
{
    HAL_GPIO_WritePin(GPIOB, STATUS_BUZZER, buzzer ? GPIO_PIN_SET : GPIO_PIN_RESET);
    StatusLed_Write(STATUS_GREEN, green);
    StatusLed_Write(STATUS_RED, red);
}

#endif
