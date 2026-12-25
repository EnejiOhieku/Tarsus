# Instructions for AI coding tools

Tarsus is an 18-DOF hexapod robot: CAD, a controller board, two firmwares on a shared C core, ROS 2 packages, a simulation and an app. **Nothing has been built yet.** The design is v1, the board is Rev 1.0.

## Read first

| Task | Read |
|:---|:---|
| Anything touching pins, power, connectors or servo channels | `docs/hardware.md` |
| Frames, leg order, joint signs and limits | `docs/architecture.md` |
| Regenerating files, checks, branch names | `docs/development.md` |
| New firmware, ROS or app features | `docs/superpowers/specs/2026-12-24-software-design.md` (check its status) |
| A subproject | its own `README.md` |

## Rules

1. **Use `cad/` for mechanics.** `mechanics/` is an earlier prototype design. Do not edit it or take dimensions, joint limits or servo types from it.
2. **Do not edit generated files:** `cad/exports/`, `electronics/tarsus_main_board/fabrication/`, `software/tarsus_sim/tarsus.xml`, `tarsus.urdf`, `cad_properties.xacro`. Change the source and regenerate.
3. **SolidCraft 0.25.1 only.** Opening and saving a `.sc` file in another version can break it.
4. **Check pins against the schematic** (`tarsus_main_board.kicad_sch`), not old notes. Notes and logs may describe parts that are no longer fitted: MPU-6050, BQ25886, XL4015, AMS1117, three USB-C ports.
5. **Never present simulated or calculated values as measured.** Say which they are.
6. **Say what works honestly.** The firmwares and the app pass software tests only: neither has run on the robot. The app has been opened on a phone, but has not driven anything from there. Do not describe them as working on hardware, or a planned feature as finished.
7. **Check `git status` before editing CAD or KiCad files.** Uncommitted changes may be someone's work in progress, and these files cannot be merged.
8. **Update the docs in the same change** when you alter a pin, limit, command or file location.

## Hardware safety

Wrong code or wiring here can start a LiPo fire or break servos.

- Keep servo outputs off (`SERVO_OE` high) until positions are known.
- Clamp every joint command to the limits in `docs/architecture.md`, including femur + tibia >= -60 deg.
- Do not change charger, fuse, battery or converter values without the datasheet. Explain the change and ask for review.
- Never tell someone to charge with the power switch closed.
- Do not order parts or boards, or flash hardware, unless asked to.

## Checks

Run what matches your change. `docs/development.md` has the full list.

```bash
python3 software/tarsus_sim/stand.py
python3 software/tarsus_sim/walk.py
pytest software/tarsus_core/tests
pytest software/tarsus_sim/test_core_walk.py -n auto
```

Board: `bash electronics/tarsus_main_board/scripts/export_fab.sh` (several minutes, rewrites `fabrication/`).
ROS: `colcon build` in `software/tarsus_ros`.
Report any check you could not run.

## Easy mistakes

- `FSR_L1` to `FSR_L6` count **legs**, right side first. The `L` does not mean left.
- Driver 0x40 is the **right** side. Its channels run in reverse order.
- +Y is forward in this project. ROS tools usually expect +X.
- The link between the MCUs is named from the vision side. On the main MCU, TX is GPIO15 (net `INTER_UART_RX`) and RX is GPIO16 (net `INTER_UART_TX`). Swapping them makes both chips drive the same wire.
- Motion, safety, message and parameter code belongs in `software/tarsus_core`, not in a firmware. The simulation runs the same code.
- Outside commands are body-level only. Never add a topic, service or parameter that moves a single joint. Emotes are whole moves fixed in `tarsus_core`, chosen by name.
- A plain `rmw_zenohd` does not answer the robot's search for a router. The `tarsus_bringup` launch files do.
- Both ESP32 modules are N8R2: 2 MB quad PSRAM, not octal.
