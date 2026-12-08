#!/bin/bash
set -e
pid_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
project_dir="$(cd -- "$pid_dir/../.." && pwd)"
cmake -S "$project_dir/projects/pico-firmware/firmware/PICO_CAN" -B "$project_dir/build/PidSim" -G Ninja \
 -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug -DPICO_APP=McuSim
cmake --build "$project_dir/build/PidSim"
