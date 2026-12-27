# ESP32 Firmware

The ESP32 firmware is an ESP-IDF + micro-ROS application that controls the two
drive motors, reads the encoders, estimates odometry and publishes battery
voltage.

## Features and ROS 2 interface

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | subscribe | Target linear/angular velocity |
| `/cmd_pwm` | `std_msgs/Int32MultiArray` | subscribe | Raw PWM diagnostics ([-1000, 1000]) |
| `/odom` | `nav_msgs/Odometry` | publish | 20 Hz odometry from encoders |
| `/battery` | `sensor_msgs/BatteryState` | publish | 1 Hz, GPIO36 divider (12.6 V = 100 %, 10.2 V = 0 %) |
| `/encoder/counts` | `std_msgs/Int32MultiArray` | publish | 5 Hz quadrature diagnostics |

Behavior:

- Closed-loop PID speed control per wheel at 50 Hz.
- 20 kHz PWM on BTS7960 drivers.
- 500 ms `/cmd_vel` watchdog stops the motors if commands stop.
- The micro-ROS agent runs over the ESP32 UART/USB serial link at 115200 baud.

## Key configuration (`main/config.h`)

| Parameter | Default | Meaning |
|---|---:|---|
| `WHEEL_RADIUS_M` | 0.04235 | Wheel radius in metres |
| `WHEEL_SEPARATION_M` | 0.275 | Track width in metres |
| `ENCODER_COUNTS_PER_REV` | 836 | Counts per wheel revolution |
| `PWM_FREQ_HZ` | 20000 | PWM frequency |
| `PWM_MAX_DUTY` | 0.60 | Software duty limit |
| `MOTOR_MIN_DUTY` | 0.05 | Minimum duty to overcome stiction |
| `PID_KP` / `PID_KI` / `PID_KD` | 0.9 / 2.0 / 0.0 | Initial PID gains |
| `CMD_VEL_TIMEOUT_MS` | 500 | Watchdog timeout |
| `MAX_LINEAR_VEL` | 0.45 | Maximum linear speed (m/s) |
| `MAX_ANGULAR_VEL` | 1.2 | Maximum angular speed (rad/s) |
| `MOTOR_L_INVERT` / `MOTOR_R_INVERT` | -1 / +1 | Motor direction signs |
| `ENCODER_L_INVERT` / `ENCODER_R_INVERT` | +1 / -1 | Encoder direction signs |

Calibrate PID gains and direction signs on a lifted robot before driving on
the floor. The values above are working starting points for the reference
hardware, not a guarantee for every motor/wiring combination.

## Build and flash

### 1. Install ESP-IDF v5.3

```bash
git clone -b v5.3 --recursive https://github.com/espressif/esp-idf.git ~/esp/esp-idf
cd ~/esp/esp-idf
./install.sh esp32
. ~/esp/esp-idf/export.sh
```

### 2. Add the micro-ROS ESP-IDF component

The component is intentionally not committed to this repository:

```bash
cd ~/ctbot-open/firmware/esp32
git clone -b jazzy --depth 1 \
  https://github.com/micro-ROS/micro_ros_espidf_component.git \
  components/micro_ros_espidf_component
```

### 3. Build and flash

```bash
cd ~/ctbot-open/firmware/esp32
idf.py set-target esp32
idf.py build
```

Connect the ESP32 USB cable to the PC and find the serial port:

```bash
ls /dev/ttyUSB*
```

On Linux, ensure your user is in the `dialout` group, then flash and monitor:

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

Exit the monitor with `Ctrl+]`.

If no `/dev/ttyUSB*` appears, check the USB cable (charge-only cables do not
carry data) and `dmesg` for the CP2102 driver.

## First-time hardware checks

1. Keep the wheels off the ground.
2. Run the micro-ROS agent on the PC (or just use the GUI's real mode).
3. Confirm `/odom` appears and increases when you rotate a wheel by hand.
4. Send a small `/cmd_vel` command and verify each wheel direction.
5. If a wheel spins backward, change the corresponding `MOTOR_*_INVERT` or
   swap the motor leads; if odometry moves in the wrong direction, adjust
   `ENCODER_*_INVERT`.
6. Check `/battery` voltage against a multimeter measurement and verify the
   divider ratio if needed.

## Battery monitoring note

`/battery` uses a 33 kΩ / 10 kΩ divider on GPIO36. The voltage reading must
be physically present; a floating or unconnected ADC input can read 0 V.
The GUI will then show `Pil: 12V kapalı` or no battery percentage. Measure
the divider midpoint with a multimeter before assuming a firmware issue.
