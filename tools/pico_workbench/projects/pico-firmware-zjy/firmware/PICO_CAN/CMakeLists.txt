cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME PICO_CAN)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
# Shared by the desktop console's firmware targets.
option(PICO_LEDS_ACTIVE_LOW "Invert PB1 and PB2 for active-low LEDs" OFF)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ../../../../App/status)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE PICO_LEDS_ACTIVE_LOW=$<BOOL:${PICO_LEDS_ACTIVE_LOW}>)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

set(PICO_APP "RcBench" CACHE STRING "Firmware application")
set_property(CACHE PICO_APP PROPERTY STRINGS RcBench Robot14)
if(PICO_ROBOT_SWAP_CAN12)
    message(FATAL_ERROR "CAN swap was removed. Use CAN1 for devices and CAN2/3 for motors.")
endif()
set(PICO_RC_CH5_PIN "PA0" CACHE STRING "Receiver CH5 PWM input")
set_property(CACHE PICO_RC_CH5_PIN PROPERTY STRINGS PA0 PA1)
if(NOT PICO_RC_CH5_PIN MATCHES "^PA[01]$")
    message(FATAL_ERROR "PICO_RC_CH5_PIN must be PA0 or PA1")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RC_CH5_${PICO_RC_CH5_PIN}=1)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE App)

if(PICO_APP STREQUAL "RcBench")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE PICO_RC_BENCH=1)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE App/robot)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/rc_bench.c App/board_fsm.c
        App/robot/Modules/motor_network.c App/robot/Modules/rc_switch.c App/robot/Peripheral/rc_capture.c)
elseif(PICO_APP STREQUAL "Robot14")
    include(App/robot/robot14.cmake)
else()
    message(FATAL_ERROR "Use RcBench, Robot14-FSM3, Robot14-FSM4, Robot14-FSM7 or Robot14-FSM14 presets")
endif()
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wall -Wextra -Werror)
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/PICO_CAN.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/PICO_CAN.hex)
