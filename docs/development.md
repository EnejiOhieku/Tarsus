# Development

## Sources of truth

Edit the source, then regenerate. Never edit a generated file by hand.

| Source | Generates |
|:---|:---|
| `cad/*.sc` | `cad/exports/` |
| `cad/*.sc` and `cad/exports/*.stl` | Meshes in `tarsus_description/meshes/visual`, `cad_properties.xacro` |
| `tarsus_main_board.kicad_pcb`, by `cad/scripts/export_board.py` | Board meshes `cad/exports/main_board_ref_<colour>.stl` |
| `tarsus.urdf.xacro` | `tarsus.urdf` |
| `tarsus.urdf` | `software/tarsus_sim/tarsus.xml` |
| `tarsus_main_board.kicad_sch`, `.kicad_pcb` | `fabrication/`, DRC and ERC reports |
| The logo in `tarsus_lair/splash.py`, by running it | `tarsus_lair/splash.json` |
| ROS 2's own message definitions and `tarsus_msgs`, by `tarsus_core/tools/gen_ros_types.py` | `tc_ros_types.h`, `tarsus_lair/ros_types.py` |
| `scripts/silk_cleanup.py` | Board silkscreen labels |

If you change the board's shape or connectors, rebuild `cad/main_board_ref.sc` too, run `python3 cad/scripts/export_board.py` (needs `kicad-cli`), then follow the steps below.

## After a CAD change

Export the changed parts to `cad/exports` from SolidCraft 0.25.1, then run from the repository root (needs ROS 2's `xacro`):

```bash
python3 software/tarsus_ros/src/tarsus_description/scripts/build_from_cad.py
(cd software/tarsus_ros/src/tarsus_description/urdf && xacro tarsus.urdf.xacro > tarsus.urdf)
python3 software/tarsus_sim/build_model.py
python3 software/tarsus_sim/stand.py
python3 software/tarsus_sim/walk.py
```

## After a board change

```bash
bash electronics/tarsus_main_board/scripts/export_fab.sh
```

It takes several minutes and stops if DRC finds a violation. If a pin, connector or rail changed, update [hardware.md](hardware.md) and the header comments in both firmware `main.c` files.

## Checks

| Changed | Run | Pass |
|:---|:---|:---|
| CAD legs | `python3 cad/scripts/check_leg.py "$(which solidcraft-cli)" femur_pitch 0 90 5` | No overlaps |
| Model or gait | `stand.py` and `walk.py` in `software/tarsus_sim` | `All checks passed` |
| `tarsus_core` | `pytest software/tarsus_core/tests`, again with `TARSUS_SANITIZE=1` and libasan preloaded, then `pytest software/tarsus_sim/test_core_walk.py -n auto` | All pass |
| Mapping | `pytest software/tarsus_ros/src/tarsus_slam/test software/tarsus_sim/test_ros_slam.py`, in a sourced workspace | All pass. Drives a simulated room, 90 s |
| Walking network, `brain.py` | Copy `brain.py` and `policy.npz` to `software/tarsus_lair`, then `pytest software/tarsus_ros/src/tarsus_walk/test software/tarsus_lair/tests/test_network.py`, `pytest software/tarsus_rl/test_gpu.py` (needs `torch` and `mujoco-warp`), `evaluate.py` in `software/tarsus_rl`, and `software/tarsus_sim/test_ros_walk.py` in a sourced workspace | All pass, and no worse than the table in [its README](../software/tarsus_rl/README.md#results) |
| Messages | `pytest software/tarsus_core/tests/ros software/tarsus_lair/tests_ros`, in a sourced workspace | All pass |
| Simulated robot | `test_worlds.py`, `test_senses.py`, and `test_ros_robot.py` and `test_ros_tools.py` in `software/tarsus_sim`, in a sourced workspace | All pass |
| Going by itself, `guide.py`, `places.py`, `sight.py`, `agent.py`, `tools.py`, `script.py`, `shapes.py`, `nose.py`, `report.py`, `free.py` | `pytest software/tarsus_rl/test_ways.py software/tarsus_rl/test_stuck.py -n auto` and `pytest software/tarsus_lair/tests/test_guide.py software/tarsus_lair/tests/test_free.py software/tarsus_lair/tests/test_ground.py software/tarsus_lair/tests/test_gas.py software/tarsus_lair/tests/test_agent.py software/tarsus_lair/tests/test_script.py`, and `pytest software/tarsus_sim/test_ros_guide.py` in a sourced workspace (both need onnxruntime) | All pass |
| App | `xvfb-run -a pytest software/tarsus_lair/tests` | All pass |
| Live control, model or gait | `teleop.py --check` in `software/tarsus_sim` | `All checks passed` |
| Board | `export_fab.sh` | 0 violations, 0 unconnected, 0 ERC errors |
| ROS packages | `colcon build` in `software/tarsus_ros` | All packages finish |
| Main firmware | `west build -b esp32s3_devkitc/esp32s3/procpu`, and [its tests](../software/tarsus_firmware/README.md#test-without-hardware) | Builds, all pass |
| Vision firmware | `idf.py build`, and [its tests](../software/tarsus_vision_firmware/README.md#test-without-hardware) | Builds, all pass |
| `tarsus_msgs` | Run `gen_ros_types.py`, then rebuild both firmwares | Old and new do not talk to each other |

There is no automated CI yet, so run these before opening a pull request.

## Branches and commits

- Work on a branch named by area, for example `electronics/fix-buck`, and merge to `main` by pull request.
- Start commit messages with the area: `cad:`, `pcb:`, `sch:`, `sim:`, `firmware:`, `ros:`, `docs:`.
- `.sc`, `.kicad_pcb` and `.kicad_sch` files cannot be merged sensibly. Only one person or tool should edit each at a time.

## Versions

The design is **v1** and the board is **Rev 1.0**, because nothing has been built. Raise the number only when a design changes after it has been built or ordered.

## Writing docs

- Put a fact in one place and link to it. Pins belong in [hardware.md](hardware.md), part dimensions in the [CAD README](../cad/README.md).
- Say whether a number is measured, simulated, calculated or assumed.
- Mark unfinished features as planned.
- Dated files in `docs/superpowers/` and `electronics/tarsus_main_board/reports/` record a moment in time. Write a new one instead of updating the facts in an old one.
