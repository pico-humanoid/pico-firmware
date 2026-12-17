#include "mf7_can.h"
#include <assert.h>
#include <string.h>

FDCAN_GlobalTypeDef mock_regs[3];
static unsigned tick, irq_mask;
static uint32_t latest[3], aborted[3], started[3];
static FDCAN_FilterTypeDef filters[3][5];
static FDCAN_RxHeaderTypeDef incoming[3];

static unsigned idx(const FDCAN_HandleTypeDef *h) { return (unsigned)(h->Instance - mock_regs); }
uint32_t HAL_GetTick(void) { return tick; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 16000000U; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { irq_mask |= 1U << irq; }
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h)
{
    assert(h->Init.NominalPrescaler == 1 && h->Init.NominalTimeSeg1 == 13 && h->Init.NominalTimeSeg2 == 2);
    assert(h->Init.FrameFormat == FDCAN_FRAME_CLASSIC && h->Init.AutoRetransmission == DISABLE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { started[idx(h)] = 1U; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f)
{
    assert(f->FilterIndex < 5U && f->IdType == FDCAN_EXTENDED_ID && f->FilterType == FDCAN_FILTER_MASK);
    filters[idx(h)][f->FilterIndex] = *f;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    (void)h;
    assert(a == FDCAN_REJECT && b == FDCAN_REJECT && c == FDCAN_REJECT_REMOTE && d == FDCAN_REJECT_REMOTE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *h, uint32_t fifo, uint32_t mode)
{
    (void)h;
    assert(fifo == FDCAN_RX_FIFO0 && mode == FDCAN_RX_FIFO_BLOCKING);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{
    aborted[idx(h)] |= mask; /* Hardware acknowledgement can happen later. */
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *h) { return (h->Instance->TXBRP & 7U) != 7U; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *frame, const uint8_t *data)
{
    (void)data;
    assert(frame->IdType == FDCAN_EXTENDED_ID && frame->DataLength == FDCAN_DLC_BYTES_8);
    assert(frame->FDFormat == FDCAN_CLASSIC_CAN && frame->TxFrameType == FDCAN_DATA_FRAME);
    for (unsigned i=0; i<3; ++i) {
        const uint32_t bit = 1U << i;
        if (h->Instance->TXBRP & bit) continue;
        latest[idx(h)] = bit;
        h->Instance->TXBRP |= bit;
        return HAL_OK;
    }
    return HAL_ERROR;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *h) { return latest[idx(h)]; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t f)
{
    (void)f;
    return incoming[idx(h)].Identifier != 0;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t f, FDCAN_RxHeaderTypeDef *out, uint8_t *data)
{
    (void)f;
    *out = incoming[idx(h)];
    incoming[idx(h)].Identifier = 0;
    memset(data, 0xA5, 8);
    return HAL_OK;
}

int main(void)
{
    FDCAN_HandleTypeDef h[3] = {0};
    assert(!Mf7Can_Init(0,&h[0],0xFD));
    for (unsigned i = 0; i < 3; ++i) {
        assert(Mf7Can_Init((uint8_t)(i+1),&h[i],0xFD) && started[i]);
        assert(filters[i][0].FilterID1 == 0x020000FDU && filters[i][0].FilterID2 == 0x1F0000FFU);
        assert(filters[i][1].FilterID1 == 0x110000FDU && filters[i][2].FilterID1 == 0x150000FDU);
        assert(filters[i][3].FilterID1 == 0xFEU && filters[i][4].FilterID1 == 0xFDU);
    }
    assert(irq_mask == 63U);
    CanFrame effort = {.id=0x017FFF01,.dlc=8,.extended=true};
    CanFrame stop = {.id=0x0400FD01,.dlc=8,.extended=true};
    CanFrame received;
    assert(!Mf7Can_Send(1,&(CanFrame){.id=0x0700FD01,.dlc=8,.extended=true}));
    assert(Mf7Can_Send(1,&effort) && Mf7Can_Send(1,&effort) && Mf7Can_Send(1,&effort));
    assert(!Mf7Can_Send(1,&effort) && Mf7Can_Healthy(1)); /* Temporary backpressure. */
    assert(Mf7Can_Send(2,&effort));  /* No global singleton/queue interference. */
    Mf7Can_Cancel(1);
    assert(aborted[0] == 7U && aborted[1] == 0U && !Mf7Can_Send(1,&stop));
    mock_regs[0].TXBRP = 0U;
    assert(Mf7Can_Send(1,&stop));
    mock_regs[0].TXBRP = 0U;
    tick=20U;
    assert(Mf7Can_Healthy(1) && !Mf7Can_Healthy(2));
    assert(Mf7Can_Faults(2) == MF7_CAN_FAULT_TX_TIMEOUT && aborted[1] == 1U);
    mock_regs[1].TXBRP = 0U;
    assert(!Mf7Can_Send(2,&effort) && Mf7Can_Send(2,&stop)); /* STOP survives sticky fault. */
    incoming[2] = (FDCAN_RxHeaderTypeDef){.Identifier=0x020001FD,.IdType=FDCAN_EXTENDED_ID,
        .RxFrameType=FDCAN_DATA_FRAME,.DataLength=FDCAN_DLC_BYTES_8,.FDFormat=FDCAN_CLASSIC_CAN};
    assert(!Mf7Can_Poll(1,&received) && Mf7Can_Poll(3,&received));
    assert(received.id == 0x020001FD && received.timestamp_ms == 20U && received.data[7] == 0xA5);
    incoming[2] = (FDCAN_RxHeaderTypeDef){.Identifier=0x110001FD,.IdType=FDCAN_EXTENDED_ID};
    assert(!Mf7Can_Poll(3,&received));
    assert(Mf7Can_Faults(3) == MF7_CAN_FAULT_MALFORMED);
    mock_regs[2].PSR = FDCAN_PSR_BO;
    assert(Mf7Can_Faults(3) & MF7_CAN_FAULT_BUS_OFF);
    assert(Mf7Can_Healthy(1)); /* The third bus fault is independent. */
    return 0;
}
