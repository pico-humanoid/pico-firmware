#include "uart279_bench.h"

#include "TinyFrame.h"

enum { PAYLOAD_SIZE = 279, PERIOD_MS = 50 };
static TinyFrame frame;
static UART_HandleTypeDef *serial;
static uint8_t payload[PAYLOAD_SIZE];
static uint32_t last_send;

void Uart279_Init(UART_HandleTypeDef *uart)
{
    serial = uart;
    TF_InitStatic(&frame, TF_MASTER);
    for (unsigned i = 0; i < PAYLOAD_SIZE; ++i)
    {
        payload[i] = (uint8_t)i;
    }
    last_send = HAL_GetTick() - PERIOD_MS;
}

void Uart279_Step(void)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_send) >= PERIOD_MS)
    {
        last_send = now;
        (void)TF_SendSimple(&frame, 0x01, payload, sizeof(payload));
    }
}

void TF_WriteImpl(TinyFrame *instance, const uint8_t *data, uint32_t size)
{
    (void)instance;
    (void)HAL_UART_Transmit(serial, data, (uint16_t)size, 100U);
}
