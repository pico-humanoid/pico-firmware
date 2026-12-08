#ifndef MCU_SIM_H
#define MCU_SIM_H
#include "stm32g4xx_hal.h"

void McuSim_Init(UART_HandleTypeDef *uart);
void McuSim_Step(void);

#endif
