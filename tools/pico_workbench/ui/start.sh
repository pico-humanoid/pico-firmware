#!/usr/bin/env bash
set -euo pipefail
ui_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
project_dir="$(dirname -- "$ui_dir")"
# ROS 2 uses the system Python and native libraries.
if [[ -f "$ui_dir/pid_sim/ros_env.sh" ]]; then
  set +u
  source "$ui_dir/pid_sim/ros_env.sh"
  set -u
  if command -v ros2 >/dev/null && ros2 pkg executables pico_ros2 | grep -Fxq 'pico_ros2 pid_sim_bridge'; then
    mkdir -p "$project_dir/logs"
    exec /usr/bin/python3 "$ui_dir/native.py" "$@"
  fi
fi
if [[ -x "$project_dir/../PICOConsole" ]]; then
  exec "$project_dir/../PICOConsole" "$@"
fi
tools_root="$(printenv PICO_TOOLS_ROOT || true)"
if [[ -z "$tools_root" ]]; then tools_root="$(dirname -- "$(dirname -- "$project_dir")")/STM32Tools/ubuntu"; fi
if [[ -x "$tools_root/python-env/bin/python" ]]; then
  python_exe="$tools_root/python-env/bin/python"
elif command -v python3 >/dev/null 2>&1; then
  python_exe="$(command -v python3)"
else
  printf '未找到 Python 3。请使用已准备的 Ubuntu 开发环境。\n' >&2
  exit 1
fi
mkdir -p "$project_dir/logs"
nohup "$python_exe" "$ui_dir/native.py" "$@" >> "$project_dir/logs/ui_desktop.log" 2>&1 < /dev/null &
printf 'PICO 桌面开发控制台已启动。\n'
