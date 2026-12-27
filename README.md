# CTBOT — Open-Source Autonomous Mobile Robot

CTBOT is a complete, reproducible ROS 2 robot platform: a differential-drive
robot built from off-the-shelf parts, an ESP32 micro-ROS motor controller, a
Raspberry Pi 4 companion computer, a RPLIDAR C1 LiDAR, and a PyQt5 control
panel for simulation and real hardware.

The project includes the mechanical CAD, wiring diagrams, firmware, ROS 2
packages, simulation worlds, navigation configuration, and a step-by-step
build guide.

![CTBOT completed CAD assembly](cad/assembly_preview.png)

> The documentation is in English. The control panel UI is currently in
> Turkish (the screenshots and walkthrough explain every button).

## Features

- **ESP32 micro-ROS firmware**: closed-loop PID speed control, quadrature
  encoders, 20 kHz PWM, 500 ms watchdog, `/odom`, `/battery` and diagnostics.
- **ROS 2 Jazzy packages**: URDF/Xacro, Gazebo Harmonic simulation, SLAM
  Toolbox, Nav2 with Regulated Pure Pursuit, AMCL localization, frontier
  exploration, and a BehaviorTree.CPP mission layer.
- **PyQt5 control GUI**: mode-based start/stop, teleop, SLAM/AMCL modes,
  map save/load, waypoints, live parameter editing, logs, and RViz support.
- **Real hardware support**: Raspberry Pi low-level services, Wi-Fi hotspot
  setup, battery monitoring, and an SSH-friendly installation script.
- **Open hardware**: full wiring/BOM documentation and FreeCAD + STEP CAD.

## Repository layout

```text
ctbot-open/
├── README.md
├── LICENSE                  # Apache-2.0
├── CONTRIBUTING.md
├── cad/                     # FreeCAD parts, DXF/STL, assembly STEP
├── docs/                    # English build, wiring, setup and usage guides
├── firmware/esp32/          # ESP-IDF + micro-ROS firmware
├── pi/                      # Raspberry Pi low-level service + hotspot setup
├── routes/                  # Route graph / mission route examples
├── scripts/                 # PC setup helper
├── src/
│   ├── ctbot/               # Main ROS 2 package (URDF, launch, config, maps)
│   ├── ctbot_interfaces/    # Custom ROS 2 actions
│   └── ctbot_mission_bt/    # BehaviorTree.CPP mission package
└── tools/                   # Main control GUI and helper tools
```

## Quick start (simulation)

Requirements: Ubuntu 24.04 with ROS 2 Jazzy. The GUI runs in simulation mode
by default and uses RViz.

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-rviz2 \
  ros-jazzy-xacro python3-colcon-common-extensions python3-rosdep \
  python3-pyqt5 python3-yaml

cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

tools/ctbot_gui.sh
```

In the GUI, select **Teleop SLAM (manuel)** or keep **Keşif (SLAM)** and press
**Başlat**. A full walkthrough is in [docs/usage.md](docs/usage.md).

You can also launch the simulation directly:

```bash
ros2 launch ctbot bringup.launch.py
```

The repository includes a synthetic sample map (`sample_map.yaml`) generated
from the `apartment.sdf` simulation world so the AMCL demo starts without any local
map files.

## Quick start (real robot)

1. Build and wire the robot: [docs/hardware.md](docs/hardware.md) and
   [cad/README.md](cad/README.md).
2. Flash the ESP32 firmware: [docs/firmware.md](docs/firmware.md).
3. Set up the Raspberry Pi: [docs/pi_setup.md](docs/pi_setup.md).
4. Set up and build on the PC: [docs/pc_setup.md](docs/pc_setup.md).
5. Power the robot, connect the PC to the `CTBOT` Wi-Fi hotspot, then run:

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/ctbot_gui.sh --real
```

See [docs/quickstart.md](docs/quickstart.md) for the full checklist and
[docs/troubleshooting.md](docs/troubleshooting.md) if something does not
respond.

## Hardware summary

| Part | Role |
|---|---|
| Raspberry Pi 4 (4 GB recommended) | ROS 2 companion computer, SLAM/Nav2/GUI host side |
| ESP32-WROOM-32D | micro-ROS motor controller |
| 2 × JGB37-520 (530 rpm, 1:19) with encoders | Differential drive |
| 2 × BTS7960 | Motor drivers |
| Slamtec RPLIDAR C1 | 2D LiDAR (`/scan`, 460800 baud) |
| MPU6050 | Optional I²C IMU expansion |
| 3S LiPo 2200 mAh + powerbank | Motor power / Pi power |
| USB-UART adapter | LiDAR serial interface |

See [docs/hardware.md](docs/hardware.md) for the complete BOM, wiring, and
power-up checklist.

## Documentation

- [Quick start](docs/quickstart.md)
- [Hardware, BOM and wiring](docs/hardware.md)
- [PC setup](docs/pc_setup.md)
- [Raspberry Pi setup](docs/pi_setup.md)
- [ESP32 firmware](docs/firmware.md)
- [Using the control panel](docs/usage.md)
- [Troubleshooting](docs/troubleshooting.md)
- [CAD files](cad/README.md)

## License

Licensed under the Apache License 2.0. See [LICENSE](LICENSE).
