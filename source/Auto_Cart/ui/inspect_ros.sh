#!/usr/bin/env bash
# Read the existing ROS graph and sample the transforms needed by the monitor.
if ! command -v ros2 >/dev/null; then
  source /opt/ros/jazzy/setup.bash || exit 1
fi

map_frame="${1:-map}"
odom_frame="${2:-odom}"
base_frame="${3:-base_link}"
printf 'Host %s | ROS_DOMAIN_ID=%s\n' "$(hostname)" "${ROS_DOMAIN_ID:-0}"
printf '\nNodes\n'
timeout 8s ros2 node list
printf '\nRelevant topics, including action status\n'
timeout 8s ros2 topic list -t --include-hidden-topics |
  grep -Ei 'OccupancyGrid|Odometry|Path|BatteryState|LaserScan|CameraInfo|sensor_msgs/msg/Imu|battery|bms|e[_-]?stop|emergency|button|home|safety|/tf([_[:space:]]|$)|/clock|navigate_to_pose|cmd_vel'
printf '\nSerial device IDs and physical USB paths\n'
ls -l /dev/serial/by-id/ /dev/serial/by-path/ 2>/dev/null || true
printf '\nExisting actions\n'
timeout 8s ros2 action list -t
printf '\nTF %s -> %s\n' "$map_frame" "$odom_frame"
timeout -s INT 5s ros2 run tf2_ros tf2_echo "$map_frame" "$odom_frame"
printf '\nTF %s -> %s\n' "$odom_frame" "$base_frame"
timeout -s INT 5s ros2 run tf2_ros tf2_echo "$odom_frame" "$base_frame"
printf '\nTF %s -> %s\n' "$map_frame" "$base_frame"
timeout -s INT 5s ros2 run tf2_ros tf2_echo "$map_frame" "$base_frame"
printf '\nInspection finished. TF sample commands end automatically.\n'
