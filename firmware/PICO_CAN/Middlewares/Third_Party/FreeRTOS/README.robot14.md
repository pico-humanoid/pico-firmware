# Robot14 vendor provenance

Only the `Robot14-FSM7` and `Robot14-FSM14` variants (both Debug and
Release) link this middleware via
[robot14.cmake](../../../App/robot/robot14.cmake). Both use a 1 kHz tick
and the same three application tasks (RobotComm, HostComm, Telemetry),
created in [freertos.c](../../../Core/Src/freertos.c). `RcBench` runs
without FreeRTOS. Both robot builds use TIM2 CH3 to wake RobotComm
between ticks for a fixed 300 Hz schedule per active motor. RobotComm
publishes three snapshots per ten ticks for HostComm to transmit at
300 Hz over USART1. HostComm still polls RX DMA every tick. Both builds
sample CAN2 activity with TIM7 and DMA. These features use the same three tasks.

The offline source copy comes from
`new_dog2.4_6014/Middlewares/Third_Party/FreeRTOS/Source`.

- Kernel: FreeRTOS V10.3.1 (see [task.h](Source/include/task.h)), MIT license in `Source/LICENSE`.
- ARM_CM4F GCC port and heap_4, not the reference H7 port.
- CMSIS-RTOS2 adapter: original Arm/ST files, with Apache-2.0 notices retained;
  full license in `Source/CMSIS_RTOS_V2/LICENSE.Apache-2.0`.
- Source files copied unchanged; no remote dependency installation is required.
- Robot14-specific configuration lives in [FreeRTOSConfig.h](../../../Core/Inc/FreeRTOSConfig.h), not here.
- This is the reference project's pinned version, not a claim to use the latest
  FreeRTOS release. Upgrading requires separate adapter/port regression testing.
