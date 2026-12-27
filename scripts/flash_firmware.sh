#!/usr/bin/env bash
# Build and flash the ESP32 firmware using an already configured ESP-IDF shell.
# Usage:
#   . ~/esp/esp-idf/export.sh
#   scripts/flash_firmware.sh [serial-port]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PORT="${1:-/dev/ttyUSB0}"
FW_DIR="$ROOT/firmware/esp32"
COMP_DIR="$FW_DIR/components/micro_ros_espidf_component"

if [ -z "${IDF_PATH:-}" ] && [ -f "$HOME/esp/esp-idf/export.sh" ]; then
  # shellcheck disable=SC1091
  source "$HOME/esp/esp-idf/export.sh"
fi

if ! command -v idf.py >/dev/null 2>&1; then
  echo "ERROR: ESP-IDF environment is not active."
  echo "Run: . ~/esp/esp-idf/export.sh"
  exit 1
fi

if [ ! -d "$COMP_DIR" ]; then
  echo "ERROR: micro-ROS ESP-IDF component not found:"
  echo "  $COMP_DIR"
  echo "Clone it with:"
  echo "  cd \"$FW_DIR\" && git clone -b jazzy --depth 1 \\"
  echo "    https://github.com/micro-ROS/micro_ros_espidf_component.git \\"
  echo "    components/micro_ros_espidf_component"
  exit 1
fi

cd "$FW_DIR"
idf.py set-target esp32
idf.py build

if [ ! -e "$PORT" ]; then
  echo "ERROR: serial port not found: $PORT"
  echo "Available ports:"
  ls /dev/ttyUSB* 2>/dev/null || true
  exit 1
fi

idf.py -p "$PORT" flash
echo "Firmware flashed to $PORT."
