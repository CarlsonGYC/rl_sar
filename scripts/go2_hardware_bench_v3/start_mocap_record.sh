#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/foxy/setup.bash
source "${RL_SAR_ROS2_WS:-$HOME/Projects/Locomotion/ros2_ws}/install/setup.bash"
# Isolate ROS discovery from the robot control DDS domain 0.
export ROS_DOMAIN_ID="${RL_SAR_MOCAP_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RL_SAR_MOCAP_RMW:-rmw_fastrtps_cpp}"
# A malformed discovery stream must not exhaust the robot's system RAM.
ulimit -v 2097152
exec /usr/bin/python3 "$(dirname "$0")/mocap_record.py" "$@"
