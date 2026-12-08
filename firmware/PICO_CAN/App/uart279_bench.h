#ifndef UART279_BENCH_H
#define UART279_BENCH_H

#include "stm32g4xx_hal.h"

void Uart279_Init(UART_HandleTypeDef *uart);
void Uart279_Step(void);

#endif
