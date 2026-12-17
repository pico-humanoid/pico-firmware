/* Host-only fake for the mf7_can driver contract tests; never linked into firmware. */
#ifndef MF7_HAL_FAKE_H
#define MF7_HAL_FAKE_H
#include <stdint.h>
typedef uint32_t IRQn_Type;
enum {FDCAN1_IT0_IRQn,FDCAN2_IT0_IRQn,FDCAN3_IT0_IRQn,FDCAN1_IT1_IRQn,FDCAN2_IT1_IRQn,FDCAN3_IT1_IRQn};
enum {HAL_OK,HAL_ERROR,HAL_FDCAN_STATE_RESET=0,HAL_FDCAN_STATE_BUSY=2};
typedef unsigned HAL_StatusTypeDef;
typedef struct { uint32_t IR, PSR, TXBRP; } FDCAN_GlobalTypeDef;
extern FDCAN_GlobalTypeDef mock_regs[3];
#define FDCAN1 (&mock_regs[0])
#define FDCAN2 (&mock_regs[1])
#define FDCAN3 (&mock_regs[2])
#define FDCAN_IR_BO (1U << 0)
#define FDCAN_IR_EP (1U << 1)
#define FDCAN_IR_EW (1U << 2)
#define FDCAN_IR_RF0L (1U << 3)
#define FDCAN_IR_PEA (1U << 4)
#define FDCAN_IR_PED (1U << 5)
#define FDCAN_IR_MRAF (1U << 6)
#define FDCAN_PSR_BO (1U << 7)
#define FDCAN_PSR_EP (1U << 6)
#define FDCAN_PSR_EW (1U << 5)
enum {FDCAN_TX_BUFFER0=1,FDCAN_TX_BUFFER1=2,FDCAN_TX_BUFFER2=4};
enum {FDCAN_EXTENDED_ID=1,FDCAN_FILTER_MASK,FDCAN_FILTER_TO_RXFIFO0,FDCAN_CLOCK_DIV1,
      FDCAN_FRAME_CLASSIC,FDCAN_MODE_NORMAL,DISABLE,FDCAN_TX_FIFO_OPERATION,FDCAN_REJECT,
      FDCAN_REJECT_REMOTE,FDCAN_RX_FIFO0,FDCAN_RX_FIFO_BLOCKING,FDCAN_DATA_FRAME,
      FDCAN_DLC_BYTES_8,FDCAN_ESI_ACTIVE,FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN,FDCAN_NO_TX_EVENTS};
typedef struct {
    uint32_t ClockDivider, FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
    uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
    uint32_t DataPrescaler, DataSyncJumpWidth, DataTimeSeg1, DataTimeSeg2;
    uint32_t StdFiltersNbr, ExtFiltersNbr, TxFifoQueueMode;
} FDCAN_InitTypeDef;
typedef struct { FDCAN_GlobalTypeDef *Instance; FDCAN_InitTypeDef Init; unsigned State; } FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat; } FDCAN_RxHeaderTypeDef;
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
void HAL_NVIC_DisableIRQ(IRQn_Type);
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *, uint32_t);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *, const uint8_t *);
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
#endif
