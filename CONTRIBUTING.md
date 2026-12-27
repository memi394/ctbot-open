# Contributing to CTBOT

Thanks for your interest in improving CTBOT.

## Development setup

1. Follow [docs/pc_setup.md](docs/pc_setup.md) to build the ROS 2 workspace.
2. Run the simulation first (`tools/ctbot_gui.sh`) before testing on hardware.
3. Keep hardware-specific changes documented in `docs/hardware.md` or
   `firmware/esp32/README.md`.

## Pull requests

- Keep changes focused and describe the problem being solved.
- Run `python3 -m py_compile` on modified Python files and `bash -n` on
  modified shell scripts.
- If you change ROS 2 packages, verify a clean `colcon build` succeeds.
- Do not commit local maps, logs, build artifacts, or personal environment
  data.
- By contributing, you agree that your contributions are licensed under
  Apache-2.0.

## Reporting issues

Include:

- Hardware/software versions (Ubuntu, ROS 2, ESP-IDF, Python).
- Whether the issue occurs in simulation or on real hardware.
- Relevant log output (from the GUI log tab or `~/ctbot_logs/`).
