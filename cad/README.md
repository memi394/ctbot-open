# CTBOT CAD

This folder contains the mechanical design of the CTBOT robot.

## Completed assembly preview

![CTBOT completed CAD assembly](assembly_preview.png)

*Isometric view of the completed assembly (chassis plates, motors, wheels,
electronics, LiDAR and battery).*

![CTBOT assembly top view](assembly_top.png)

*Top view of the same assembly.*

## Contents

- `assembly.step.gz` — full assembly exported as STEP, gzip-compressed
  (~11 MB compressed). Decompress before opening:

  ```bash
  gzip -dk assembly.step.gz
  ```

- `custom_parts/` — FreeCAD source files and fabrication exports for the
  project-specific parts:
  - `alt_plaka1.FCStd`, `alt_plaka1.dxf` — lower chassis plate
  - `ara_plaka1.FCStd`, `ara_plaka1.dxf`, `ara_plaka1-Body.dxf` — middle plate
  - `üst_plaka.FCStd` — upper plate
  - `braketM3.FCStd`, `braketM3.stl`, `braketM3-Body.step` — M3 motor bracket
  - `montaj.FCStd` — FreeCAD assembly source

## Notes

- FreeCAD files were created with FreeCAD 1.x. Newer versions should open them.
- The `.dxf` files are intended for laser cutting / CNC; `.stl` files are
  intended for 3D printing or slicing.
- Vendor models (Raspberry Pi, RPLIDAR C1, motor, driver boards, etc.) are not
  duplicated here to keep the repository lightweight; the compressed assembly
  STEP contains the complete geometry.
- Dimensions in the CAD are in millimetres.

If you modify a part, please include both the editable FreeCAD file and the
exported fabrication file in your pull request.
