/* Only the register fields used by can_activity.c. */
#include <stdint.h>
static struct { uint32_t PSC, ARR, EGR, SR, DIER, CR1, CNT; } tim2, tim7;
static struct { uint32_t IFCR, ISR; } dma;
static struct { uint32_t CCR, CPAR, CMAR, CNDTR; } channel, mux;
static struct { uint32_t PSR, ECR; } can;
#define TIM2 (&tim2)
#define TIM7 (&tim7)
#define DMA1 (&dma)
#define DMA1_Channel3 (&channel)
#define DMAMUX1_Channel2 (&mux)
#define FDCAN2 (&can)
#define __HAL_RCC_TIM7_CLK_ENABLE()
#define __HAL_RCC_TIM7_FORCE_RESET()
#define __HAL_RCC_TIM7_RELEASE_RESET()
#define __DMB()
#define TIM_EGR_UG 1U
#define TIM_DIER_UDE 256U
#define TIM_CR1_URS 4U
#define TIM_CR1_CEN 1U
#define DMA_REQUEST_TIM7_UP 9U
#define DMA_IFCR_CGIF3 256U
#define DMA_ISR_TEIF3 2048U
#define DMA_CCR_EN 1U
#define DMA_CCR_CIRC 32U
#define DMA_CCR_MINC 128U
#define DMA_CCR_PSIZE_1 512U
#define DMA_CCR_MSIZE_1 2048U
#define FDCAN_PSR_LEC 7U
#define FDCAN_PSR_ACT_Pos 3U
#define FDCAN_PSR_ACT 24U
#define FDCAN_PSR_BO 128U
#define FDCAN_ECR_TEC 255U
#define FDCAN_ECR_REC_Pos 8U
#define FDCAN_ECR_REC 0x7f00U
#define FDCAN_ECR_CEL_Pos 16U
#define FDCAN_ECR_CEL 0xff0000U
