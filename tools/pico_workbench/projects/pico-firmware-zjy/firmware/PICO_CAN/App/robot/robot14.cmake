# Added at top-level (CubeMX does not own this file).
set(RTOS ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source)
add_library(robot14_rtos STATIC
    ${RTOS}/tasks.c ${RTOS}/queue.c ${RTOS}/list.c ${RTOS}/timers.c
    ${RTOS}/event_groups.c ${RTOS}/stream_buffer.c
    ${RTOS}/portable/GCC/ARM_CM4F/port.c ${RTOS}/portable/MemMang/heap_4.c
    ${RTOS}/CMSIS_RTOS_V2/cmsis_os2.c)
target_link_libraries(robot14_rtos PUBLIC stm32cubemx)
target_include_directories(robot14_rtos PUBLIC ${RTOS}/include ${RTOS}/portable/GCC/ARM_CM4F ${RTOS}/CMSIS_RTOS_V2)
# Pass to HAL objects as well as the executable (same timebase/clock configuration).
target_compile_definitions(stm32cubemx INTERFACE PICO_ROBOT14=1)
target_link_libraries(${CMAKE_PROJECT_NAME} robot14_rtos)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE App/robot App)
set(PICO_ROBOT_MEMBER_MASK "0x3FFF" CACHE STRING "Required motor IDs, bit 0 is ID1")
if(NOT PICO_ROBOT_MEMBER_MASK MATCHES "^0x[0-9A-Fa-f][0-9A-Fa-f][0-9A-Fa-f][0-9A-Fa-f]$")
    message(FATAL_ERROR "Expected four hex digits in PICO_ROBOT_MEMBER_MASK")
endif()
math(EXPR robot_members "${PICO_ROBOT_MEMBER_MASK}")
if(robot_members LESS 1 OR robot_members GREATER 16383)
    message(FATAL_ERROR "Choose at least one motor from IDs 1..14")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ROBOT_MEMBER_MASK=${PICO_ROBOT_MEMBER_MASK})
option(PICO_POWER_CURRENT_ID_LOW16_CONFIRMED "Verified type03 ID[15:0] reports board current in 0.01 A" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ROBOT_POWER_CURRENT_ID_LOW16=$<BOOL:${PICO_POWER_CURRENT_ID_LOW16_CONFIRMED}>)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/robot/Communicate/pico_mcu.c App/robot/Communicate/host_uart.c
    App/robot/Application/host_comm.c Core/Src/dma.c
    App/robot/Peripheral/rc_capture.c App/robot/Modules/rc_switch.c
    App/board_fsm.c
    App/robot/Peripheral/rs_motor.c App/robot/Modules/motor_network.c
    App/robot/Communicate/robot_link.c App/robot/Communicate/robot_uart.c
    App/robot/Communicate/robot_can.c App/robot/Application/robot_app.c
    App/dual_device_reader.c App/device_reader.c App/protocol/bms_protocol.c App/protocol/power_protocol.c
    Core/Src/freertos.c Core/Src/stm32g4xx_hal_timebase_tim.c)
