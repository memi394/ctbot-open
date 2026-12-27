# Raspberry Pi Setup

The Raspberry Pi 4 handles the low-level hardware interface only:

- micro-ROS agent for the ESP32 serial link
- RPLIDAR C1 driver (`/scan`)
- Wi-Fi hotspot `CTBOT`

TF/URDF, SLAM, AMCL, Nav2 and the GUI run on the PC. The PC's GUI starts the
ROS 2 TF/URDF layer in real mode (`real_bringup.launch.py`).

## 1. Base system

Install Ubuntu 24.04 (64-bit) and ROS 2 Jazzy on the Pi. Then:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base \
  git \
  python3-colcon-common-extensions \
  python3-yaml \
  network-manager \
  iw
```

Add your user to the serial port group:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in (or reboot) after changing groups.

## 2. Build micro-ROS agent and LiDAR driver

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone -b jazzy https://github.com/micro-ROS/micro-ROS-Agent.git micro_ros_agent
git clone https://github.com/Slamtec/sllidar_ros2.git

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select micro_ros_agent sllidar_ros2
```

Verify:

```bash
source ~/ros2_ws/install/setup.bash
ros2 pkg prefix micro_ros_agent
ros2 pkg prefix sllidar_ros2
```

The low-level script expects:

- `~/ros2_ws/install/setup.bash`
- ESP32 serial adapter: CP2102 with `_0001` in the `/dev/serial/by-id` name
- LiDAR serial adapter: CP2102N in the `/dev/serial/by-id` name

If your adapters have different USB names, edit the `ls /dev/serial/by-id/...`
patterns at the top of `pi/ctbot_pi_lowlevel.sh`.

## 3. Install automatic startup and hotspot

Clone or copy this repository to the Pi, then run:

```bash
cd ~/ctbot-open
chmod +x pi/*.sh
./pi/setup_pi.sh
```

The script:

- installs `ctbot-lowlevel.service` (systemd) and enables it at boot;
- creates/updates the `ctbot-hotspot` NetworkManager profile with SSID
  `CTBOT`, password `ctbot12345`, autoconnect enabled and priority 100.

You can override the defaults when running the script:

```bash
CTBOT_SSID=MyRobot CTBOT_PASSWORD='my-secret-password' ./pi/setup_pi.sh
```

If you change them, update the PC connection notes accordingly.

## 4. NetworkManager / netplan note

If `nmcli device status` shows `wlan0 unmanaged`, systemd-networkd/netplan is
likely controlling the Wi-Fi interface. Make NetworkManager the renderer for
the Wi-Fi device. On Ubuntu Server, edit the netplan YAML (usually
`/etc/netplan/50-cloud-init.yaml`) and add the renderer line:

```yaml
network:
  version: 2
  renderer: NetworkManager
  # ... existing ethernet/wifi definitions
```

Then apply safely. If you are connected over Wi-Fi this may drop your SSH
session, so keep a local keyboard/monitor or be ready to reconnect:

```bash
sudo netplan generate
sudo netplan apply
sudo systemctl restart NetworkManager
sleep 10
nmcli device status
```

`wlan0` should now be managed by NetworkManager.

## 5. Reboot and verify

```bash
sudo reboot
```

After reboot, the Pi should create the `CTBOT` hotspot and start the
low-level service. On the PC, connect to `CTBOT` (default password
`ctbot12345`) and check:

```bash
ping 10.42.0.1
```

On the Pi you can inspect:

```bash
systemctl status ctbot-lowlevel --no-pager
tail -n 30 ~/ctbot_logs/agent.log
tail -n 30 ~/ctbot_logs/lidar.log
```

The PC GUI (`tools/ctbot_gui.sh --real`) will show `/scan` and `/odom` when
both services are running. The PC GUI also starts the URDF and odometry TF
nodes; do not run a second SLAM/Nav2 stack on the Pi at the same time.

## Troubleshooting

- **Service fails immediately**: check `~/ros2_ws/install/setup.bash`, the
  serial adapter patterns, and that your user is in `dialout`.
- **Hotspot not visible after reboot**: check `nmcli -f GENERAL.STATE,
  GENERAL.CONNECTION device show wlan0` and the NetworkManager log. Make sure
  the `ctbot-hotspot` profile exists and `wlan0` is managed.
- **LiDAR not detected**: verify the adapter appears in `ls /dev/ttyUSB*`
  and `ls /dev/serial/by-id/`. The reference C1 uses 460800 baud.
- **ESP32 not detected**: verify the CP2102 adapter and USB cable; the
  micro-ROS agent uses 115200 baud.
