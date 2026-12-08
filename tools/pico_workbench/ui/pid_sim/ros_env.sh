#!/usr/bin/env bash
# Source from a Bash launcher before importing rclpy.
if [[ -z "${ROS_DISTRO:-}" ]] && [[ -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi
pid_workspace="${PICO_ROS_WORKSPACE:-$HOME/pico_ros2_ws}"
if [[ -f "$pid_workspace/install/local_setup.bash" ]]; then
    source "$pid_workspace/install/local_setup.bash"
fi
pid_sdk="${PICO_PY_SOURCE:-$pid_workspace/pico-packages/pico_py/src}"
if [[ ! -d "$pid_sdk/pico_py" && -d "$pid_workspace/pico_py/src/pico_py" ]]; then
    pid_sdk="$pid_workspace/pico_py/src"
fi
if [[ -d "$pid_sdk/pico_py" ]]; then
    export PYTHONPATH="$pid_sdk${PYTHONPATH:+:$PYTHONPATH}"
fi
