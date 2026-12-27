# PC Setup

The PC runs the main PyQt5 control GUI, SLAM, Nav2 and visualization. It does
not need to build the ESP32 firmware.

## Requirements

- Ubuntu 24.04 (ROS 2 Jazzy target platform)
- ROS 2 Jazzy (`ros-jazzy-ros-base`)
- Python 3 with `PyQt5` and `PyYAML`
- RViz (default visualization)
- Optional: Gazebo Harmonic packages for simulation

## Install dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pyqt5 \
  python3-yaml
```

If `rosdep` has not been initialized on this machine:

```bash
sudo rosdep init
rosdep update
```

## Build the workspace

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Or run the helper script:

```bash
scripts/setup_pc.sh
```

## Run the GUI

Simulation mode (default):

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/ctbot_gui.sh
```

Real robot mode:

```bash
tools/ctbot_gui.sh --real
```

Visualization options:

```bash
tools/ctbot_gui.sh --rviz          # RViz (default)
tools/ctbot_gui.sh --viz rviz
tools/ctbot_gui.sh --viz lichtblick  # only if you have a Lichtblick helper setup
```

### Distrobox / container note

If ROS 2 Jazzy is installed inside a Distrobox container named `ros-jazzy`,
`tools/ctbot_gui.sh` automatically enters it when `/opt/ros/jazzy/setup.bash`
is not available on the host. Build the workspace inside the same container
before running the GUI.

## Quick self-test

The GUI has a diagnostic mode:

```bash
source install/setup.bash
python3 tools/ctbot_gui.py --selftest
```

In simulation or on the real robot, this prints whether `/map`, `/scan`, TF
and the simulation clock are visible. Exit with Ctrl+C after a few seconds if
run manually; the self-test returns after roughly 8 seconds.

## Optional: SSH to the Raspberry Pi

The real-robot workflow does not require SSH for normal operation: the
Raspberry Pi starts its low-level services and Wi-Fi hotspot automatically.
For debugging you can still configure an SSH alias:

```bash
# Example ~/.ssh/config
Host ctbot
    HostName 10.42.0.1
    User pi
```

Use your own Raspberry Pi username in the `User` field. It must be in
the `dialout` group and own the Pi setup.
