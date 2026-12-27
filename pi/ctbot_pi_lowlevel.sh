#!/usr/bin/env bash
# CTBOT Pi low-level services: micro-ROS agent + RPLIDAR C1 driver.
# TF/URDF/SLAM/Nav2 are started on the PC by tools/ctbot_gui.py --real.
set -euo pipefail

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ERROR: /opt/ros/jazzy/setup.bash not found (install ROS 2 Jazzy)."
  exit 1
fi
if [ ! -f "$HOME/ros2_ws/install/setup.bash" ]; then
  echo "ERROR: ~/ros2_ws/install/setup.bash not found."
  echo "Build micro_ros_agent and sllidar_ros2 first (see docs/pi_setup.md)."
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$HOME/ros2_ws/install/setup.bash"

AGENT_PORT="$(ls /dev/serial/by-id/*CP2102_USB_to_UART_Bridge_Controller_0001* 2>/dev/null | head -1 || true)"
LIDAR_PORT="$(ls /dev/serial/by-id/*CP2102N* 2>/dev/null | head -1 || true)"

if [ -z "$AGENT_PORT" ]; then
  echo "ERROR: ESP32 USB adapter (CP2102 _0001) not found." >&2
  exit 1
fi
if [ -z "$LIDAR_PORT" ]; then
  echo "ERROR: LiDAR USB adapter (CP2102N) not found." >&2
  exit 1
fi

echo "ESP32 port: $AGENT_PORT"
echo "LiDAR port: $LIDAR_PORT"

# Stop only our own previous low-level processes.
pkill -f '[m]icro_ros_agent.*serial' 2>/dev/null || true
pkill -f '[s]llidar_node' 2>/dev/null || true
sleep 1

mkdir -p "$HOME/ctbot_logs"

nohup setsid ros2 run micro_ros_agent micro_ros_agent serial \
  --dev "$AGENT_PORT" -b 115200 -v 4 \
  </dev/null >"$HOME/ctbot_logs/agent.log" 2>&1 &

nohup setsid ros2 run sllidar_ros2 sllidar_node --ros-args \
  -p serial_port:="$LIDAR_PORT" -p serial_baudrate:=460800 \
  -p frame_id:=lidar -p inverted:=false -p angle_compensate:=true \
  </dev/null >"$HOME/ctbot_logs/lidar.log" 2>&1 &

sleep 2
echo "Pi low-level services started. Logs: ~/ctbot_logs/"
