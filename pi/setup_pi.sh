#!/usr/bin/env bash
# One-time Raspberry Pi setup: low-level service + CTBOT Wi-Fi hotspot.
# Run as the normal user from the cloned repo:  pi/setup_pi.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="$HOME/ctbot_pi"
SERVICE="ctbot-lowlevel.service"
SSID="${CTBOT_SSID:-CTBOT}"
PASSWORD="${CTBOT_PASSWORD:-ctbot12345}"

echo "CTBOT Raspberry Pi setup"
echo "------------------------"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ERROR: ROS 2 Jazzy is not installed (/opt/ros/jazzy/setup.bash missing)."
  exit 1
fi
if [ ! -f "$HOME/ros2_ws/install/setup.bash" ]; then
  echo "ERROR: ~/ros2_ws/install/setup.bash is missing."
  echo "Build micro_ros_agent and sllidar_ros2 first (see docs/pi_setup.md)."
  exit 1
fi
if ! command -v sudo >/dev/null 2>&1; then
  echo "ERROR: sudo is required."
  exit 1
fi

mkdir -p "$TARGET"
cp -f "$HERE/ctbot_pi_lowlevel.sh" "$TARGET/"
chmod +x "$TARGET/ctbot_pi_lowlevel.sh"

echo "Installing systemd service: $SERVICE"
sudo tee "/etc/systemd/system/$SERVICE" >/dev/null <<EOF
[Unit]
Description=CTBOT Pi low-level services (micro-ROS agent + LiDAR)
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
RemainAfterExit=yes
User=$USER
Group=$(id -gn)
Environment=HOME=$HOME
WorkingDirectory=$TARGET
ExecStartPre=/bin/sleep 5
ExecStart=/bin/bash $TARGET/ctbot_pi_lowlevel.sh

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable "$SERVICE" >/dev/null
sudo systemctl restart "$SERVICE" || true
echo "Service enabled and started."

if command -v nmcli >/dev/null 2>&1; then
  IFACE="${CTBOT_WIFI_IF:-}"
  if [ -z "$IFACE" ]; then
    IFACE="$(nmcli -t -f DEVICE,TYPE device 2>/dev/null | \
             awk -F: '$2=="wifi"{print $1; exit}' || true)"
  fi
  IFACE="${IFACE:-wlan0}"
  echo "Configuring Wi-Fi hotspot on $IFACE (SSID: $SSID)"

  if nmcli -t -f NAME connection show 2>/dev/null | grep -qx 'ctbot-hotspot'; then
    sudo nmcli connection modify ctbot-hotspot \
      connection.autoconnect yes connection.autoconnect-priority 100 \
      802-11-wireless.ssid "$SSID" 802-11-wireless.mode ap \
      802-11-wireless.band bg wifi-sec.key-mgmt wpa-psk \
      wifi-sec.psk "$PASSWORD" ipv4.method shared
  else
    sudo nmcli connection add type wifi ifname "$IFACE" con-name ctbot-hotspot \
      autoconnect yes connection.autoconnect-priority 100 \
      ssid "$SSID" 802-11-wireless.mode ap 802-11-wireless.band bg \
      wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASSWORD" \
      ipv4.method shared >/dev/null
  fi

  if nmcli -t -f DEVICE,STATE device status 2>/dev/null | grep -q "^${IFACE}:unmanaged"; then
    echo "WARNING: $IFACE is unmanaged by NetworkManager."
    echo "Set 'renderer: NetworkManager' in your netplan config and reboot."
    echo "See docs/pi_setup.md for details."
  fi
  echo "Hotspot profile saved. It will be activated on reboot."
else
  echo "WARNING: nmcli not found; hotspot was not configured."
fi

echo
echo "Done. Reboot the Pi to start the hotspot and low-level services:"
echo "  sudo reboot"
echo
echo "Service logs: ~/ctbot_logs/agent.log and ~/ctbot_logs/lidar.log"
