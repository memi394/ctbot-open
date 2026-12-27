# Hardware, BOM and Wiring

This guide describes the CTBOT electrical and mechanical build. The reference
schematic files are in [hardware/](hardware/) and the mechanical CAD is in
[../cad/](../cad/).

> Always verify pin order and connector orientation with the markings on your
> actual board and a multimeter. Simplified schematics are not a substitute
> for checking your hardware.

## Bill of materials

### Main components

| Item | Quantity | Notes |
|---|---:|---|
| Raspberry Pi 4 Model B | 1 | 4 GB recommended; Ubuntu 24.04 + ROS 2 Jazzy |
| MicroSD card | 1 | 16 GB or larger |
| ESP32-WROOM-32D dev board | 1 | micro-ROS motor controller |
| JGB37-520 DC gear motor (530 rpm, 1:19) | 2 | With quadrature encoder |
| BTS7960 motor driver | 2 | One per motor |
| RPLIDAR C1 | 1 | With USB adapter or 3.3 V USB-UART adapter |
| 3S LiPo battery, ~2200 mAh | 1 | 11.1 V nominal, 12.6 V full |
| USB powerbank | 1 | Powers the Raspberry Pi separately |
| MPU6050 IMU | 1 (optional) | I²C; expansion/planned feature |
| 10 A fuse + holder | 1 | Main battery protection |
| Main power switch | 1 | 10 A rated |
| 0.5 A fuse + holder | 1 | 5 V logic supply to BTS7960 boards |
| 1000 µF electrolytic capacitor | 2 | Across each BTS7960 supply |
| 33 kΩ and 10 kΩ resistors | 1 each | Battery voltage divider |
| 100 nF capacitor | 1 | Battery ADC noise filter |
| 4 × 10 kΩ pull-down resistors | 1 set | BTS PWM inputs if not onboard |
| 3S LiPo low-voltage buzzer alarm | 1 | Optional but recommended |
| 3-way 12 V bus + 3-way 5 V bus | 1 each | Wago or screw terminals |
| 5-way common GND bus | 1 | Wago or screw terminal |

### Wiring materials

See the WireViz BOM lists for exact conductor counts and designators:

- [hardware/ctbot_wireviz_power.bom.tsv](hardware/ctbot_wireviz_power.bom.tsv)
- [hardware/ctbot_wireviz_control.bom.tsv](hardware/ctbot_wireviz_control.bom.tsv)
- [hardware/ctbot_wireviz_usb.bom.tsv](hardware/ctbot_wireviz_usb.bom.tsv)

Use 18 AWG for the 12 V / motor power path, 22 AWG for logic/signals, and
26 AWG for encoder/ADC/sensor signals. Keep motor and PWM cables away from
sensor cables where possible.

## Reference diagrams

Files in [hardware/](hardware/):

- `ctbot_wireviz_tek.png` — complete single-page power + control + USB view
- `ctbot_wireviz_power.png` — battery, fuse, switch, 2× BTS7960, motors
- `ctbot_wireviz_control.png` — ESP32, PWM, encoders, MPU6050, battery divider
- `ctbot_wireviz_usb.png` — Raspberry Pi, ESP32 USB, LiDAR USB adapter
- `ctbot_sema_tum.png` / `.svg` — complete system diagram
- `svg/` — editable/vector copies of the WireViz diagrams

## Pin map (ESP32)

The firmware pin definitions are in
[../firmware/esp32/main/config.h](../firmware/esp32/main/config.h).

| Function | ESP32 pin | Connects to |
|---|---|---|
| Left motor forward PWM | GPIO25 | Left BTS7960 `R_PWM` |
| Left motor reverse PWM | GPIO26 | Left BTS7960 `L_PWM` |
| Right motor forward PWM | GPIO27 | Right BTS7960 `R_PWM` |
| Right motor reverse PWM | GPIO14 | Right BTS7960 `L_PWM` |
| Left encoder A | GPIO34 | Left motor encoder `A` |
| Left encoder B | GPIO35 | Left motor encoder `B` |
| Right encoder A | GPIO32 | Right motor encoder `A` |
| Right encoder B | GPIO33 | Right motor encoder `B` |
| I²C SDA (optional IMU) | GPIO21 | MPU6050 `SDA` |
| I²C SCL (optional IMU) | GPIO22 | MPU6050 `SCL` |
| Battery voltage ADC | GPIO36 | 33 kΩ / 10 kΩ divider midpoint |

Configuration details:

- Encoder supply: **3.3 V**, never 5 V.
- GPIO34/35 have no internal pull-ups; add 10 kΩ pull-ups to 3.3 V if the
  encoder output is open-collector.
- MPU6050: `AD0` to GND for I²C address `0x68`; optional in the current
  firmware feature set.
- LiDAR UART logic must be **3.3 V**; do not use a 5 V USB-UART signal level.

## Power distribution

### 12 V motor bus

```text
LiPo + -> 10 A fuse -> main switch -> 12V bus -> left BTS7960 B+ / right BTS7960 B+
LiPo - -> common GND -> left/right BTS7960 B-
```

- Add one 1000 µF capacitor across each BTS7960 `B+` / `B-` pair, close to
  the driver.
- Connect BTS7960 logic `VCC` to a fused 5 V supply from the ESP32/regulator
  path. Tie `R_EN` and `L_EN` high on each driver.
- Add 10 kΩ pull-downs on the four PWM inputs if the driver board does not
  provide them internally.
- Verify continuity and polarity **before** connecting the LiPo.

### 5 V and Raspberry Pi supply

- Power the Raspberry Pi from a USB powerbank (separate from the motor 12 V
  rail) to prevent brownouts when motors stall.
- Connect the Pi GND (pin 6) to the common GND bus with a 22 AWG wire so all
  logic shares one reference.
- ESP32 is powered and connected to the Pi via its USB cable.

### Battery voltage divider

```text
12 V after switch -- 33 kΩ --+-- ESP32 GPIO36
                             |
                            10 kΩ
                             |
                            GND

100 nF from GPIO36 to GND
```

The firmware reads GPIO36 (1 Hz) and publishes `/battery`
(`sensor_msgs/BatteryState`) using 12.6 V = 100 % and 10.2 V = 0 %.
The node also publishes `/odom` and `/encoder/counts`.

## LiDAR connection

### Option A: LiDAR USB adapter (recommended)

Plug the RPLIDAR C1 USB adapter directly into a Raspberry Pi USB port. The
adapter appears as `/dev/ttyUSB*` (CP2102N on the reference build).

### Option B: 3.3 V USB-UART adapter

```text
USB-UART 5V  -> LiDAR VCC (red)
USB-UART GND -> LiDAR GND (black)
USB-UART TX  -> LiDAR RX (green)
USB-UART RX  -> LiDAR TX (yellow)
```

Leave `MOTOCTL` unconnected. Verify TX idle voltage is ~3.3 V before
connecting.

## Mechanical notes

- Full CAD is in [../cad/](../cad/).
- The LiDAR is mounted rotated 180° relative to the robot front. This is
  compensated in software: `real_bringup.launch.py` sets LiDAR yaw to π.
  If you mechanically rotate the LiDAR to face forward, change the yaw to 0
  in that launch file and in the URDF mapping.
- Default drive geometry:
  - wheel radius `0.04235 m` (Ø84.7 mm)
  - track width `0.275 m`
  - encoder counts per wheel revolution `836` (11 PPR × 4 × 19)
- Motor/encoder direction signs are in `config.h`:
  `MOTOR_L_INVERT=-1`, `MOTOR_R_INVERT=+1`,
  `ENCODER_L_INVERT=+1`, `ENCODER_R_INVERT=-1`.
  Change these if your wiring reverses a wheel direction.

## First power-up checklist

With the LiPo disconnected and 12 V switch off:

1. Check there is no short between 12 V, 5 V and GND rails.
2. Verify fuse ratings and capacitor polarity.
3. Verify the voltage divider outputs ~2.9 V at 12.6 V battery voltage
   (measure at the divider before connecting GPIO36).
4. Connect LiPo, turn the switch on briefly and check the 12 V bus.
5. Check BTS logic 5 V and ESP32 3.3 V rails.
6. Check the LiDAR supply and UART adapter voltage.
7. Keep the wheels lifted and test motor direction and encoders with the
   firmware/teleop before putting the robot on the floor.
