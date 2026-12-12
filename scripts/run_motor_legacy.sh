#!/bin/bash
# Motor node in LEGACY scalar-gate mode (proven working 2026-09-15 morning).
# Directional mode blocked all motion: lidar publishes inconsistent
# 129-beam/0.5deg scans (64deg coverage claimed as 360deg) -> gate flaps
# between obstacle_in_path (self-returns) and coverage failure, latch holds.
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
  -p directional_safety_enabled:=false \
  -p initial_odom_x:="${1:-0.0}" -p initial_odom_y:="${2:-0.0}" -p initial_odom_yaw:="${3:-0.0}"
