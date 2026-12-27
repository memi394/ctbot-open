# Hardware Schematics and BOM

This folder contains the editable and rendered wiring diagrams for CTBOT.
For the full wiring walkthrough and pin map, see
[../hardware.md](../hardware.md).

## Files

- `ctbot_wireviz_power.yaml` + `.svg` + `.png` + `.bom.tsv` — 12 V power path,
  fuse, switch, BTS7960 drivers and motors.
- `ctbot_wireviz_control.yaml` + `.svg` + `.png` + `.bom.tsv` — ESP32, PWM,
  encoders, MPU6050, battery divider and pull-downs.
- `ctbot_wireviz_usb.yaml` + `.svg` + `.png` + `.bom.tsv` — Raspberry Pi,
  ESP32 USB, LiDAR USB and powerbank.
- `ctbot_wireviz_tek.png` — combined single-page wiring diagram.
- `ctbot_sema_tum.svg` + `.png` — complete system block diagram.
- `svg/` — additional SVG copies of the wire diagrams.

The WireViz YAML source files can be regenerated with
[WireViz](https://github.com/wireviz/WireViz) if you change the harness.
