#!/bin/bash
set -e
cd "$(dirname "$0")"
if [[ -n "${LD_LIBRARY_PATH_ORIG:-}" ]]; then export LD_LIBRARY_PATH="$LD_LIBRARY_PATH_ORIG"; elif [[ -n "${_PYI_APPLICATION_HOME_DIR:-}" ]]; then unset LD_LIBRARY_PATH; fi
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-92}
if [[ "$1" == relay ]]; then
    exec /usr/bin/python3 feedback.py
fi
if [[ "$1" == monitor ]]; then
    shift
    exec /usr/bin/python3 monitor.py "$@"
fi
exec /usr/bin/python3 main.py "$@"
