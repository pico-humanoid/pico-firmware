#!/bin/bash
set -e
pid_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
project_dir="$(cd -- "$pid_dir/../.." && pwd)"
image="$project_dir/build/PidSim/PICO_CAN.elf"
if [ ! -f "$image" ]; then echo '请先编译 PID 固件。';exit 1;fi
exec openocd -f interface/stlink.cfg -f target/stm32g4x.cfg -c "program {$image} verify reset exit"
