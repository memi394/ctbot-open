# Using the Control Panel

The main control panel is a PyQt5 application (`tools/ctbot_gui.py`). It can
run a Gazebo simulation or control the real robot, and uses RViz by default
for visualization.

> The panel labels and log messages are in Turkish in this release. This
> guide maps the Turkish labels to their English meanings.

## Starting the GUI

Simulation:

```bash
cd ~/ctbot-open
source /opt/ros/jazzy/setup.bash
source install/setup.bash
tools/ctbot_gui.sh
```

Real robot:

```bash
tools/ctbot_gui.sh --real
```

Optional visualization selection:

```bash
tools/ctbot_gui.sh --rviz
tools/ctbot_gui.sh --viz lichtblick   # requires your own Lichtblick helper
```

## Main tab (Ana)

### Mode selection

| UI label | Meaning |
|---|---|
| **Keşif (SLAM)** | SLAM + Nav2 + autonomous frontier exploration |
| **Teleop SLAM (manuel)** | SLAM only; drive manually and map the area |
| **Harita (AMCL)** | Load a saved map, localize with AMCL, navigate with Nav2 |

1. Select a mode.
2. Optionally select a map for **Harita (AMCL)** mode.
3. Press **Başlat** (Start).
4. Press **Durdur** (Stop) to stop the stack.

The status labels show the current stack state.

### Map management

- **Harita** dropdown lists YAML maps in `src/ctbot/maps/`.
- **Yenile** rescans the map folder.
- **Dosya...** selects a map from another folder.
- Save the current SLAM map from **Navigasyon → Harita → Kaydet**.

The repository includes `sample_map.yaml`, generated synthetically from the
`apartment.sdf` simulation world.

### Exploration settings

Shown when **Keşif (SLAM)** is selected. Hover each field for a tooltip in the
GUI; common settings include frontier size thresholds, gain/cost weights,
maximum exploration time and return-to-home behavior. Changes take effect on
the next **Başlat**.

### Autonomous speed

**Ana → Otonom sürüş → hız [m/s] → Uygula** updates Nav2 RPP desired linear
velocity (0.10–0.60 m/s, default 0.30 m/s).

### Nav2 controls

- **Nav2'yi yeniden başlat** restarts Nav2 + mission BT without restarting
  SLAM/AMCL.
- On the real robot, the **Nav2** group status is shown separately.

## Navigation tab

- **Waypoint**: enter x / y / yaw and send a goal.
- **Cancel goal**: stop the active navigation goal.
- **Initial pose**: set the AMCL pose numerically (x / y / yaw) or use
  RViz's `2D Pose Estimate`.
- **Global localizer**: start/stop the global localization helper.
- **Map**: save or load a map; map save uses `nav2_map_server/map_saver_cli`
  and writes `.pgm` + `.yaml` to `src/ctbot/maps/`.

## Teleop tab

- On-screen arrow buttons or `W/A/S/D` drive the robot.
- Release a key/button to stop.
- `Space` or the **DUR** button stops immediately.
- The Nav2 controller is stopped before teleop commands are sent.
- Teleop speed defaults: 0.20 m/s linear, 0.50 rad/s angular (Turtle-style
  scaling in the panel).

## Parameters tab

- **Live**: inspect a node, read parameters, edit values and apply them
  (not persistent).
- **Files**: open `nav2_params.yaml`, `slam.yaml`, `amcl.yaml` and launch
  files; validate and save with a `.bak` backup. Restart the stack to apply.

## Log tab

Shows `/rosout` messages and child process logs with filters, clear and save
options.

## RViz / Lichtblick

RViz is opened automatically for the selected stack when the mode is started.
Default RViz config is `src/ctbot/config/rviz.rviz`.

Lichtblick support is optional and expects external host scripts
(`~/.local/bin/lichtblick-up`, `~/.local/bin/lichtblick-down`). If those do
not exist, use the default RViz mode.

## Real robot workflow (`--real`)

The Raspberry Pi runs only the low-level services:
micro-ROS agent + RPLIDAR C1 driver. The PC runs the high-level stack:

- TF/URDF: `real_bringup.launch.py` is started automatically when the GUI
  opens in real mode.
- **Teleop SLAM (manuel)**: PC starts SLAM (`real_slam.yaml`); drive with
  teleop and save the map from the Navigation tab.
- **Keşif (SLAM)**: PC starts SLAM + Nav2 + frontier explorer.
- **Harita (AMCL)**: select a saved map and press **Başlat**; PC starts
  `localization.launch.py` (map_server + AMCL) and Nav2.
- **Durdur** stops the PC-side SLAM/Nav2/explorer stack; it does not stop
  the Pi's agent/LiDAR.

### First real map

1. Connect the PC to the `CTBOT` Wi-Fi hotspot.
2. Start the GUI with `tools/ctbot_gui.sh --real`.
3. Choose **Teleop SLAM (manuel)** → **Başlat**.
4. Drive slowly around the area with the Teleop tab or a gamepad/keyboard.
5. In **Navigasyon → Harita**, press **Kaydet** and give the map a name.
6. Switch to **Harita (AMCL)**, select the saved map, press **Başlat**.
7. Set the robot's initial pose if needed, then send goals from the
   Navigation tab or RViz (`Nav2 Goal`).

## Battery status

The status bar shows the battery percentage and voltage from `/battery`.
If the voltage divider is not connected or the ESP32 is off, the panel shows
`pil: -`. This does not prevent driving.

## Simulation map note

The simulation includes `src/ctbot/maps/sample_map.yaml`, generated from the
`apartment.sdf` world. It is a convenience demo map. For any other world, map it
with **Teleop SLAM (manuel)** and save your own map first.
