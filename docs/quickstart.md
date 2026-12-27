# Quick Start

This guide gets you from a fresh clone to a working simulation, then to the
real robot.

## 1. What you need

- **PC**: Ubuntu 24.04 with ROS 2 Jazzy, Python 3, PyQt5, and RViz.
- **Real robot only**:
  - Raspberry Pi 4 with Ubuntu 24.04 + ROS 2 Jazzy.
  - ESP32-WROOM-32D with the CTBOT firmware flashed.
  - Built robot with motors, BTS7960 drivers, encoders, RPLIDAR C1 and a
    3S LiPo battery.
  - Wi-Fi hotspot from the Raspberry Pi (`CTBOT`, password `ctbot12345` by
    default).

## 2. Try the simulation first

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash

sudo apt install -y ros-jazzy-ros-base ros-jazzy-ros-gz \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-rviz2 ros-jazzy-xacro python3-colcon-common-extensions \
  python3-rosdep python3-pyqt5 python3-yaml

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

tools/ctbot_gui.sh
```

The panel opens in simulation mode with RViz. In the **Ana** tab:

1. Choose a mode:
   - **Keşif (SLAM)**: SLAM + Nav2 + autonomous frontier exploration.
   - **Teleop SLAM (manuel)**: SLAM only; drive manually and build a map.
   - **Harita (AMCL)**: navigation on a saved map.
2. Press **Başlat**.
3. Wait for the status labels to show the stack is ready.
4. Drive with the **Teleop** tab or `W/A/S/D`; release to stop, `Space` to
   stop immediately.

To test the full simulation launch directly:

```bash
ros2 launch ctbot bringup.launch.py
```

`src/ctbot/maps/sample_map.yaml` is a synthetic map generated from the
`apartment.sdf` simulation world. It is only a demo map; save your own map from the
GUI for any other world.

## 3. Build the real robot

Follow these guides in order:

1. **Mechanical assembly and wiring** — [hardware.md](hardware.md) and
   [../cad/README.md](../cad/README.md).
2. **ESP32 firmware** — [firmware.md](firmware.md).
3. **Raspberry Pi** — [pi_setup.md](pi_setup.md).
4. **PC workspace** — [pc_setup.md](pc_setup.md).

## 4. First real run

1. Put the robot on a stand or in a clear area; keep wheels off the ground
   for the first test.
2. Power the Raspberry Pi, ESP32 and LiDAR. Open the 12 V motor switch last.
3. Wait for the `CTBOT` Wi-Fi hotspot to appear on the PC and connect to it.
4. On the PC:

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/ctbot_gui.sh --real
```

5. In the GUI choose **Teleop SLAM (manuel)** → **Başlat**.
6. Check that the LiDAR data and robot odometry are present, then test small
   movements with the wheels lifted.
7. Save the map from **Navigasyon → Harita → Kaydet** when mapping is done.

## 5. Safety rules

- Always keep a hand near the emergency stop (`Space` or physical power
  switch) during the first tests.
- Verify the 12 V polarity and the 33 kΩ / 10 kΩ battery divider before
  connecting the ESP32.
- Do not connect a 5 V USB-UART adapter directly to the RPLIDAR C1 UART; its
  logic level must be 3.3 V.
- Never short-circuit the LiPo battery; use the 10 A fuse and main switch.
- Start with wheels lifted whenever firmware, motor direction or PID settings
  changed.
