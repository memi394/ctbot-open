#!/usr/bin/env bash
# Build the CTBOT ROS 2 workspace on a PC with ROS 2 Jazzy installed.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ERROR: ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash."
  echo "Install Ubuntu 24.04 + ROS 2 Jazzy first (see docs/pc_setup.md)."
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

if ! python3 -c 'import PyQt5, yaml' >/dev/null 2>&1; then
  echo "ERROR: missing Python dependencies. Install python3-pyqt5 python3-yaml."
  exit 1
fi

if command -v rosdep >/dev/null 2>&1; then
  echo "Installing ROS dependencies with rosdep..."
  rosdep install --from-paths src --ignore-src -r -y || true
else
  echo "rosdep not found; skipping dependency installation."
  echo "Install python3-rosdep and run: rosdep install --from-paths src --ignore-src -r -y"
fi

echo "Building workspace..."
colcon build --symlink-install

cat <<'EOF'

Build complete.

Run the GUI:
  source install/setup.bash
  tools/ctbot_gui.sh          # simulation (default)
  tools/ctbot_gui.sh --real   # real robot
EOF
