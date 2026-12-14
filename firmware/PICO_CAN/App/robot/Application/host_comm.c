#include "Application/robot_app.h"
#include "Communicate/host_uart.h"
#include "Communicate/pico_mcu.h"
#include "cmsis_os2.h"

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
  uint32_t last_tx = HAL_GetTick();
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
    uint32_t now = HAL_GetTick();
    if (now - last_tx >= ROBOT_SNAPSHOT_MS && Robot_GetSnapshot(&sample)) {
      last_tx = now;
      size_t size = PicoMcu_Telemetry(frame, id, &sample.network, &sample.devices, HAL_GetTick());
      if (HostUart_Write(frame, size)) ++id;
    }
    osDelay(1);
  }
}
