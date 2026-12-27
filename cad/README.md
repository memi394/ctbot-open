# CTBOT CAD

This folder contains the mechanical design of the CTBOT robot.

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
  - `standoff_50.FCStd` — 50 mm standoff spacer
  - `tekerlek.FCStd`, `teker2.FCStd`, `solid_teker.FCStd` — wheel-related parts
  - `pil.FCStd` — battery holder/placement part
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
