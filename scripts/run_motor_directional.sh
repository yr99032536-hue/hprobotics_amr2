#!/bin/bash
# Run motor_driver_node with EXPERIMENTAL directional safety enabled.
# Survives terminal close; intended for manual SLAM mapping sessions.
#
# Usage: run_motor_directional.sh [initial_odom_x] [initial_odom_y] [initial_odom_yaw]
# Capture the current pose BEFORE killing the previous motor node:
#   ros2 topic echo /control/odom --once --field pose.pose
# and pass it here so the odom frame stays continuous for SLAM.

INIT_X="${1:-0.0}"
INIT_Y="${2:-0.0}"
INIT_YAW="${3:-0.0}"

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)" || exit 1
workspace="${AMR_WORKSPACE:-$workspace}"
if [[ ! -f "$workspace/install/setup.bash" ]]; then
    echo "Build the workspace first: $workspace (colcon build --symlink-install)" >&2
    exit 2
fi
if [[ -z "${AMR_MOTOR_DRIVER_PORT:-}" ]]; then
    echo "Set AMR_MOTOR_DRIVER_PORT or source the configured config/usb_ports.env first." >&2
    exit 2
fi
source /opt/ros/humble/setup.bash || exit 1
source "$workspace/install/setup.bash" || exit 1

exec ros2 run helper_control motor_driver --ros-args \
  -r __node:=motor_driver_node \
  -p "serial_port:=$AMR_MOTOR_DRIVER_PORT" \
  -p cmd_vel_topic:=/control/cmd_vel_test \
  -p directional_safety_enabled:=true \
  -p directional_scan_topic:=/perception/scan/raw \
  -p initial_odom_x:="$INIT_X" \
  -p initial_odom_y:="$INIT_Y" \
  -p initial_odom_yaw:="$INIT_YAW"
