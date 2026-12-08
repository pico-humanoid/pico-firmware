#!/usr/bin/env bash
set -e
pid_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
source "$pid_dir/ros_env.sh"
if ! command -v ros2 >/dev/null || ! ros2 pkg executables pico_ros2 | grep -Fxq 'pico_ros2 pid_sim_bridge'; then
    echo "找不到 pid_sim_bridge。请按 PID 模拟电机使用说明构建 ROS 2 工作区，并设置 PICO_ROS_WORKSPACE。"
    exit 1
fi
exec /usr/bin/python3 "$pid_dir/pid_console.py" "$@"
