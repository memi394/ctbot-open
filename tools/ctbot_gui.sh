#!/usr/bin/env bash
# CTBOT Kontrol Paneli başlatıcısı.
# Distrobox içinde: doğrudan çalışır. Host'tan: ros-jazzy konteynerine girer.
# Kullanım: tools/ctbot_gui.sh [--viz rviz|lichtblick] [--real]
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(dirname "$HERE")"
cd "$ROOT"

if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  [ -f install/setup.bash ] && source install/setup.bash
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json
  export __GLX_VENDOR_LIBRARY_NAME=mesa
  export DRI_PRIME=0
  export QT_QPA_PLATFORM=xcb
  exec python3 tools/ctbot_gui.py "$@"
fi

if [ "$#" -gt 0 ]; then
  ARGS="$(printf ' %q' "$@")"
else
  ARGS=""
fi
exec distrobox enter ros-jazzy -- bash -c \
  "cd '$ROOT' && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json && export __GLX_VENDOR_LIBRARY_NAME=mesa && export DRI_PRIME=0 && export QT_QPA_PLATFORM=xcb && python3 tools/ctbot_gui.py$ARGS"
