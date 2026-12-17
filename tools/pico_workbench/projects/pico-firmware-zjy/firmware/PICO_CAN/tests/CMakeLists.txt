cmake_minimum_required(VERSION 3.22)
project(pico_device_host_tests C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
option(PICO_TEST_SANITIZERS "Enable address/undefined behavior sanitizers on host" OFF)
add_compile_options(-Wall -Wextra -Werror -Wpedantic)
if(PICO_TEST_SANITIZERS)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
enable_testing()
include_directories(../../../../../App/status)
if(UNIX)
    link_libraries(m)
endif()
set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../App)
add_executable(test_board_fsm test_board_fsm.c ${APP}/board_fsm.c board_fsm_checks.c)
target_include_directories(test_board_fsm PRIVATE ${APP})
add_test(NAME board_fsm_confirmations_timeout_recovery_and_reserved_mode COMMAND test_board_fsm)
add_library(device_protocols STATIC ${APP}/protocol/bms_protocol.c ${APP}/protocol/power_protocol.c ${APP}/device_reader.c ${APP}/dual_device_reader.c)
target_include_directories(device_protocols PUBLIC ${APP})
add_executable(test_protocols test_protocols.c)
target_link_libraries(test_protocols PRIVATE device_protocols)
add_test(NAME device_protocols_and_scheduler COMMAND test_protocols)
add_executable(test_dual_reader test_dual_reader.c)
target_link_libraries(test_dual_reader PRIVATE device_protocols)
add_test(NAME dual_reader_shared_bus_scheduler COMMAND test_dual_reader)
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Production Robot14 pure state machine: no MCU or RTOS dependency.
add_executable(test_robot14 test_robot14.c ${APP}/robot/Peripheral/rs_motor.c ${APP}/board_fsm.c ${APP}/robot/Modules/motor_network.c)
target_include_directories(test_robot14 PRIVATE ${APP} ${APP}/robot)
target_link_libraries(test_robot14 PRIVATE m device_protocols)
add_test(NAME robot14_topology_handshake_watchdog_and_peer_stop COMMAND test_robot14)

add_executable(test_robot_can test_robot_can.c ${APP}/robot/Communicate/robot_can.c)
target_include_directories(test_robot_can PRIVATE robot_fakes ../Core/Inc ${APP} ${APP}/robot)
target_compile_definitions(test_robot_can PRIVATE PICO_TEST_CAN2=1)
add_test(NAME robot14_three_bus_transport_rings_deadlines_and_busoff COMMAND test_robot_can)

add_executable(test_robot_routing test_can_routing.c ../Core/Src/fdcan.c ../Core/Src/stm32g4xx_it.c)
target_include_directories(test_robot_routing PRIVATE fakes ../Core/Inc)
target_compile_definitions(test_robot_routing PRIVATE PICO_TEST_CAN2=1 PICO_ROBOT14=1)
add_test(NAME robot14_production_pins_timing_irq_and_shared_clock COMMAND test_robot_routing)
add_test(NAME robot14_cubemx_clock_pins_and_rtos_invariants
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_robot_config.py)

add_executable(test_robot_link test_robot_link.c ${APP}/robot/Communicate/robot_link.c
    ${APP}/board_fsm.c ${APP}/robot/Modules/motor_network.c ${APP}/robot/Peripheral/rs_motor.c)
target_include_directories(test_robot_link PRIVATE ${APP} ${APP}/robot)
add_test(NAME robot14_binary_session_batch_leases_disable_telemetry_fuzz COMMAND test_robot_link)
add_executable(test_robot_uart test_robot_uart.c ${APP}/robot/Communicate/robot_uart.c)
target_include_directories(test_robot_uart PRIVATE uart_fakes ${APP} ${APP}/robot)
add_test(NAME robot14_uart_ring_overflow_repair_and_tx_reserve COMMAND test_robot_uart)

add_executable(test_host_uart test_host_uart.c ${APP}/robot/Communicate/host_uart.c)
target_include_directories(test_host_uart PRIVATE host_uart_fakes ${APP} ${APP}/robot)
add_test(NAME robot14_host_dma_wrap_fault_recovery_and_tx_lifetime COMMAND test_host_uart)

add_executable(test_robot_rc test_robot_rc.c ${APP}/robot/Modules/rc_switch.c
    ${APP}/robot/Modules/motor_network.c ${APP}/robot/Peripheral/rs_motor.c ${APP}/board_fsm.c)
target_include_directories(test_robot_rc PRIVATE ${APP} ${APP}/robot)
target_link_libraries(test_robot_rc PRIVATE m device_protocols)
add_test(NAME robot14_rc_ch5_three_position_debounce_lease_and_safe_fallback COMMAND test_robot_rc)

# Exercise the production codecs and both power-board variants without an SDK dependency.
foreach(board_current 0 1)
    add_executable(pico_mcu_fixture_${board_current} pico_mcu_fixture.c
        ${APP}/robot/Communicate/pico_mcu.c ${APP}/robot/Peripheral/rs_motor.c
        ${APP}/robot/Modules/motor_network.c ${APP}/board_fsm.c
        ${APP}/dual_device_reader.c ${APP}/device_reader.c
        ${APP}/protocol/power_protocol.c ${APP}/protocol/bms_protocol.c)
    target_include_directories(pico_mcu_fixture_${board_current} PRIVATE ${APP} ${APP}/robot)
    target_compile_definitions(pico_mcu_fixture_${board_current} PRIVATE ROBOT_POWER_CURRENT_ID_LOW16=${board_current})
    add_test(NAME robot14_pico_mcu_wire_board_current_${board_current}
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_pico_mcu.py
                $<TARGET_FILE:pico_mcu_fixture_${board_current}> ${board_current})
endforeach()

add_executable(test_rc_bench test_rc_bench.c ${APP}/rc_bench.c ${APP}/board_fsm.c
    ${APP}/robot/Modules/rc_switch.c ${APP}/robot/Modules/motor_network.c ${APP}/robot/Peripheral/rs_motor.c)
target_include_directories(test_rc_bench PRIVATE board_fsm_fakes ${APP} ${APP}/robot)
target_link_libraries(test_rc_bench PRIVATE device_protocols)
add_test(NAME rc_bench_no_motors_ch5_led_uart_and_loss COMMAND test_rc_bench)

foreach(active_low 0 1)
    add_executable(test_signals_${active_low} test_signals.c ${APP}/board_fsm.c)
    target_include_directories(test_signals_${active_low} PRIVATE board_fsm_fakes ${APP})
    target_compile_definitions(test_signals_${active_low} PRIVATE PICO_LEDS_ACTIVE_LOW=${active_low})
    add_test(NAME status_pins_active_low_${active_low} COMMAND test_signals_${active_low})
endforeach()

foreach(active_low 0 1)
    add_executable(test_indicator_gpio_${active_low} test_indicator_gpio.c ../Core/Src/gpio.c)
    target_include_directories(test_indicator_gpio_${active_low} PRIVATE fakes ../Core/Inc)
    target_compile_definitions(test_indicator_gpio_${active_low} PRIVATE PICO_LEDS_ACTIVE_LOW=${active_low})
    add_test(NAME status_gpio_preload_active_low_${active_low} COMMAND test_indicator_gpio_${active_low})
endforeach()
