/* Exercise the production pin initialization and vector handlers, including
   both instances sharing one peripheral clock. No physical CAN is simulated. */
#include "fdcan.h"
#include "stm32g4xx_it.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef PICO_ROBOT14
#define EXPECT_IRQ_PRIORITY 5U
#define EXPECT_CAN1_MODE FDCAN_MODE_NORMAL
#define EXPECT_MOTOR_PRESCALER 5U
#else
#define EXPECT_IRQ_PRIORITY 1U
#define EXPECT_CAN1_MODE FDCAN_MODE_INTERNAL_LOOPBACK
#define EXPECT_MOTOR_PRESCALER 2U
#endif
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
FDCAN_GlobalTypeDef fake_fdcan1, fake_fdcan2, fake_fdcan3;
static GPIO_InitTypeDef gpio;
static uint32_t deinit_pins, clock_enables;
static bool clock_on, gpio_clock_on, irq_enabled[4];
static FDCAN_HandleTypeDef *last_irq;
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *);
void HAL_FDCAN_MspDeInit(FDCAN_HandleTypeDef *);

void Error_Handler(void) { CHECK(false); }
void fake_fdcan_clock_enable(void) { clock_on = true; ++clock_enables; }
void fake_fdcan_clock_disable(void) { clock_on = false; }
void fake_gpioa_clock_enable(void) { gpio_clock_on = true; }
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(const RCC_PeriphCLKInitTypeDef *config) {
    CHECK(config->PeriphClockSelection == RCC_PERIPHCLK_FDCAN);
    CHECK(config->FdcanClockSelection == RCC_FDCANCLKSOURCE_PCLK1);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle) {
    HAL_FDCAN_MspInit(handle);
    return HAL_OK;
}
void HAL_GPIO_Init(void *port, const GPIO_InitTypeDef *config) {
    CHECK((port == GPIOA || port == GPIOB) && clock_on && gpio_clock_on);
    gpio = *config;
}
void HAL_GPIO_DeInit(void *port, uint32_t pins) { CHECK(port == GPIOA || port == GPIOB); deinit_pins = pins; }
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t priority, uint32_t subpriority) {
    CHECK((irq == FDCAN1_IT0_IRQn || irq == FDCAN2_IT0_IRQn || irq == FDCAN3_IT0_IRQn) && priority == EXPECT_IRQ_PRIORITY && subpriority == 0U);
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { irq_enabled[irq] = true; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { irq_enabled[irq] = false; }
void HAL_FDCAN_IRQHandler(FDCAN_HandleTypeDef *handle) { last_irq = handle; }
void HAL_IncTick(void) { }

#ifdef PICO_ROBOT14
UART_HandleTypeDef hlpuart1, huart1;
DMA_HandleTypeDef hdma_usart1_rx, hdma_usart1_tx;
static unsigned compare_calls;
void RobotComm_CompareIRQ(void) { ++compare_calls; }
static UART_HandleTypeDef *uart_irq;
static DMA_HandleTypeDef *dma_irq;
void HAL_UART_IRQHandler(UART_HandleTypeDef *uart) { uart_irq = uart; }
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *dma) { dma_irq = dma; }
#endif

int main(void) {
#ifdef PICO_ROBOT14
    TIM2_IRQHandler();
    CHECK(compare_calls == 1);
    USART1_IRQHandler();
    CHECK(uart_irq == &huart1);
    DMA1_Channel1_IRQHandler();
    CHECK(dma_irq == &hdma_usart1_rx);
    DMA1_Channel2_IRQHandler();
    CHECK(dma_irq == &hdma_usart1_tx);
#endif
    MX_FDCAN1_Init();
    CHECK(hfdcan1.Instance == FDCAN1 && hfdcan1.Init.Mode == EXPECT_CAN1_MODE);
#ifdef PICO_ROBOT14
    CHECK(hfdcan1.Init.NominalPrescaler == 10U && hfdcan1.Init.StdFiltersNbr == 1U && hfdcan1.Init.ExtFiltersNbr == 1U);
#endif
    CHECK(gpio.Pin == (GPIO_PIN_11 | GPIO_PIN_12) && gpio.Alternate == GPIO_AF9_FDCAN1);
    CHECK(irq_enabled[FDCAN1_IT0_IRQn]);
    FDCAN1_IT0_IRQHandler();
    CHECK(last_irq == &hfdcan1);

    MX_FDCAN3_Init();
    CHECK(hfdcan3.Instance == FDCAN3 && hfdcan3.Init.Mode == FDCAN_MODE_NORMAL);
    CHECK(gpio.Pin == (GPIO_PIN_8 | GPIO_PIN_15) && gpio.Alternate == GPIO_AF11_FDCAN3);
    CHECK(gpio.Mode == GPIO_MODE_AF_PP && gpio.Pull == GPIO_NOPULL);
    CHECK(hfdcan3.Init.NominalPrescaler == EXPECT_MOTOR_PRESCALER && hfdcan3.Init.NominalTimeSeg1 == 13U && hfdcan3.Init.NominalTimeSeg2 == 2U);
    CHECK(irq_enabled[FDCAN3_IT0_IRQn] && clock_enables == 1U);
    FDCAN3_IT0_IRQHandler();
    CHECK(last_irq == &hfdcan3);

    MX_FDCAN2_Init();
    CHECK(hfdcan2.Instance == FDCAN2 && gpio.Pin == (GPIO_PIN_12 | GPIO_PIN_13));
    CHECK(gpio.Alternate == GPIO_AF9_FDCAN2 && irq_enabled[FDCAN2_IT0_IRQn]);
#ifdef PICO_ROBOT14
    CHECK(hfdcan2.Init.NominalPrescaler == 5U && hfdcan2.Init.AutoRetransmission == ENABLE && hfdcan2.Init.ExtFiltersNbr == 1U);
#endif
    CHECK(clock_enables == 1U);
    FDCAN2_IT0_IRQHandler();
    CHECK(last_irq == &hfdcan2);
    HAL_FDCAN_MspDeInit(&hfdcan2);
    CHECK(clock_on && !irq_enabled[FDCAN2_IT0_IRQn]);
    HAL_FDCAN_MspDeInit(&hfdcan1);
    CHECK(clock_on && !irq_enabled[FDCAN1_IT0_IRQn] && irq_enabled[FDCAN3_IT0_IRQn]);
    HAL_FDCAN_MspDeInit(&hfdcan3);
    CHECK(!clock_on && !irq_enabled[FDCAN3_IT0_IRQn]);
    CHECK(deinit_pins == (GPIO_PIN_8 | GPIO_PIN_15));
    /* Device transport reinitializes its instance after the generated init. */
    MX_FDCAN3_Init();
    CHECK(clock_on && clock_enables == 2U && irq_enabled[FDCAN3_IT0_IRQn]);
    puts("CAN3 pins, clocks and interrupt routing passed; CAN1 bring-up retained");
    return 0;
}

#if defined(PICO_TEST_CAN2)
/* Robot14 routes the timer IRQ; hardware capture itself is outside this test. */
void RcCapture_IRQHandler(void) {}
#endif
