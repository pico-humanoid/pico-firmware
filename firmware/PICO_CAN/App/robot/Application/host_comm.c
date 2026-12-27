#include "Application/robot_app.h"
#include "Communicate/host_uart.h"
#include "Communicate/pico_mcu.h"
#include "cmsis_os2.h"
#include "usart.h"

static void submit(void *unused, const RobotHostBatch *batch) {
  (void)unused;
  Robot_SubmitHostBatch(batch);
}

void RobotHost_Task(void *argument) {
  (void)argument;
  static RobotSnapshot sample;
  static PicoMcuParser parser;
  static uint8_t received[HOST_RX_SIZE], frame[PICO_MCU_TX_MAX];
  uint16_t id = 0;
  uint32_t sequence = 0;
  (void)HostUart_Start(); /* Read retries an interrupted/failed DMA start. */
  for (;;) {
    unsigned count;
    uint32_t arrival;
    if (HostUart_Read(received, &count, &arrival)) {
      for (unsigned i = 0; i < count; ++i) PicoMcu_Feed(&parser, received[i], arrival, submit, NULL);
    } else {
      parser.used = parser.expected = 0;
      Robot_HostTransportFault();
    }
    /* RobotComm owns the 300 Hz clock. Never resend an old sample just
       because the receive task woke up, and do not throttle DMA polling. */
    if (Robot_ReadSnapshot(&sample, &sequence)) {
      size_t size = PicoMcu_Telemetry(frame, id, &sample.network, &sample.devices, HAL_GetTick());
      if (HostUart_Write(frame, size)) ++id;
    }
    osDelay(1);
  }
}
