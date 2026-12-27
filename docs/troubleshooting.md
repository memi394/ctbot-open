# Troubleshooting

## Simulation

| Symptom | Things to check |
|---|---|
| GUI does not open | ROS 2 Jazzy sourced? `python3 -c "import PyQt5, yaml"` works? Run `scripts/setup_pc.sh` and check missing packages. |
| `colcon build` fails | Run inside a ROS 2 Jazzy environment. Check `rosdep install --from-paths src --ignore-src -r -y`. |
| Gazebo starts but robot does not move | Check the GUI log tab and the terminal/process log. |
| `Harita (AMCL)` says no map | Maps are in `src/ctbot/maps/`. The repo ships `sample_map.yaml`; use `Yenile` or save a map with SLAM first. |
| RViz says missing transform | Make sure the stack is running and simulation time is used. Wait a few seconds after Gazebo starts. |
| Lichtblick not opening | This repo defaults to RViz. Lichtblick requires optional host scripts not included. Use `tools/ctbot_gui.sh --rviz`. |

## Real robot

| Symptom | Things to check |
|---|---|
| `CTBOT` Wi-Fi network not visible | Pi power, NetworkManager managing `wlan0`, `pi/setup_pi.sh` run, then reboot. Check `nmcli device status` on the Pi. |
| PC cannot reach `10.42.0.1` | Is the PC connected to `CTBOT`? Some phones/laptops auto-switch away from networks without internet. Disable auto-switch or forget other networks temporarily. |
| No `/scan` in ROS | Pi low-level service running? Check `systemctl status ctbot-lowlevel` and `~/ctbot_logs/lidar.log`. Verify LiDAR USB adapter and 3.3 V logic. |
| No `/odom` in ROS | ESP32 USB connected to Pi? Check `~/ctbot_logs/agent.log`. Verify firmware is flashed and CP2102 `_0001` serial adapter is present. |
| `dialout` permission denied | Add the user to `dialout`, log out/in or reboot. Check `ls -l /dev/ttyUSB*`. |
| GUI real mode opens but no robot/TF | Check `/scan` and `/odom` are visible in ROS; the PC GUI starts `real_bringup` for URDF and odom TF. |
| Robot does not move in teleop | 12 V switch on? Battery charged? Nav2 controller stopped? Check `/cmd_vel` and the GUI log tab. Start with wheels lifted. |
| Wheels spin opposite direction | Swap motor leads or change `MOTOR_L_INVERT` / `MOTOR_R_INVERT` in `config.h`, rebuild and flash. |
| Odometry direction/scale wrong | Check `ENCODER_*_INVERT`, encoder counts, wheel radius and track width in `config.h`. |
| `/battery` reads 0 V / `Pil: 12V kapalı` | Measure divider midpoint (~2.9 V at 12.6 V) with a multimeter; check wiring to GPIO36, 10 kΩ to GND, 33 kΩ to 12 V after switch and 100 nF. |
| Map saving fails | Run from the workspace with `source install/setup.bash`; ensure `src/ctbot/maps/` is writable. |
| Teleop works but navigation does not | Is the mode **Harita (AMCL)** with a selected map? Set the initial pose. Check Nav2 lifecycle status in the log tab. |
| `Message Filter dropping message...` | Usually harmless SLAM/TF queue warning; ignore if mapping/navigation works. |

## Firmware and serial

| Symptom | Things to check |
|---|---|
| ESP32 not found by `idf.py` | Data-capable USB cable, CP2102 driver, `ls /dev/ttyUSB*`, `dialout` group. |
| Build fails at micro-ROS include | Micro-ROS component not cloned into `firmware/esp32/components/micro_ros_espidf_component` or wrong branch. Use the `jazzy` branch. |
| Firmware boots but no ROS topics | micro-ROS agent not running or wrong baud (`115200`). Check agent logs. |
| `/odom` timestamp is zero | Ensure the micro-ROS agent is reachable so time synchronization can complete; reconnect/reset ESP32 if needed. |

## Collecting logs

- Pi low-level logs: `~/ctbot_logs/agent.log`, `~/ctbot_logs/lidar.log`
- Pi service: `journalctl -u ctbot-lowlevel -b`
- GUI: **Log** tab and the terminal where `tools/ctbot_gui.sh` was launched
- ROS topics: `ros2 topic list`, `ros2 topic hz /scan`, `ros2 topic hz /odom`
