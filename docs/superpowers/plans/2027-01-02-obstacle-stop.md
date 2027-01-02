# Obstacle Stop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The obstacle stop follows the ground ahead and only halts for what sticks out of it.

**Architecture:** `tarsus_core` gets `tc_obstacle` with the old and the new rule and a link message with the robot's posture. The firmwares and the simulator only carry data to it.

**Tech Stack:** C11, Zephyr, ESP-IDF, MuJoCo, Python, pytest.

**Spec:** `docs/superpowers/specs/2027-01-02-obstacle-stop-design.md`

## Global Constraints

- `tarsus_core` makes no operating system calls and allocates no memory.
- Safety parameters may only be made stricter than their defaults.
- Without a posture, or with one older than 300 ms, the old rule decides.
- Core frame +Y forward, +X right. `rx` is front up, `ry` right side down.
- Link version 3. Nothing may make the robot walk forward with an older partner.
- Never report a simulated or calculated number as measured. Do not flash hardware.

## Review Focus

- Sitting, rising and standing up on a slope: the height sent must fit, or the floor itself latches the stop.
- The latch: an obstacle that vanishes because the rule changed back and forth must still need backing away, and a slope must not latch it.
- `safety.obstacle_stop` raised to 1.5 m: the rule must follow the ground that far.
- Depth binning 2 and 4: fewer pixels per piece of ground.
- NaN or absurd posture from a broken message: never less careful than the old rule.

## Tasks

### Task 1: Both rules in the core

**Files:** create `software/tarsus_core/{include/tarsus/tc_obstacle.h,src/tc_obstacle.c,tests/test_obstacle.py}`; modify `tc_a010.{h,c}` (the old rule moves out), `CMakeLists.txt`, `tc_config.{h,c}`, `tests/test_protocols.py`

**Produces:** `struct tc_posture { bool known; float rx, ry, height; }`; `struct tc_obstacle_config { int32_t top, bottom, left, right, min_pixels; bool ground; float step, slope; }` as `tc_vision_config.obstacle`; `bool tc_obstacle_find(const struct tc_obstacle_config *c, const struct tc_a010_frame *f, int unit_mm, const struct tc_posture *p, uint16_t *mm)`

- [ ] Tests first, with pictures drawn by ray casting: floor and ramps to 15° give nothing within 0.6 m; a 50 mm edge, 50 mm pipe, post, wall and bars at 60 to 180 mm are found within 2 cm, at 66 and 95 mm body height; a bar at 250 mm is not; a 30° ramp is; posture unknown, absurd or `ground` off gives exactly the old rule; the cases of the spec for wrong tilt, noise, unseen floor, blind zone and binning; random pictures under the sanitizer. They fail: no such function.
- [ ] Implement. Tests and the existing core tests pass. Commit.

### Task 2: Posture over the link, body height, settings

**Files:** modify `tc_link.{h,c}`, `tc_robot.{h,c}`, `tc_config.c`, `tests/test_protocols.py`, `tests/test_robot.py`

**Produces:** `TC_LINK_POSTURE = 5` with `u.posture.{rx, ry, height}` (floats; 0.1 mrad and 0.1 mm on the wire), `TC_LINK_VERSION 3`; `float tc_robot_height(const struct tc_robot *r)`; parameters `obstacle.ground`, `obstacle.step`, `obstacle.slope`

- [ ] Tests first: round trip with negative angles, a wrong length is refused; height is 37.5 mm seated, the gait's height standing, and moves between them without a jump while rising and sitting; step and slope cannot be set looser than their defaults.
- [ ] Implement, tests pass, commit.

### Task 3: Simulator

**Files:** modify `software/tarsus_sim/core.py`, `software/tarsus_sim/test_core_walk.py`

- [ ] Tests first: up a 12° ramp without being held; stops for a wall, post, bar and 50 mm edge, body normal and raised; without tilt it behaves as before; sits and stands up on a 10° ramp and walks on.
- [ ] `_tick` sends the posture over the simulated link, `depth()` uses it with its age. Commit.

### Task 4: Firmwares

**Files:** modify `software/tarsus_firmware/src/{robot.c,robot.h,vision_link.c,console.c}`, `software/tarsus_vision_firmware/main/{link.c,depth.c,vision.h}` and what shows the link's state

- [ ] Main: posture at 50 Hz from the link thread while the tilt is known. Vision: newest posture with its time, used if younger than 300 ms; more stack for the depth task.
- [ ] Builds: native + tests, ESP32-S3 for the main MCU, vision host build + tests. Say which build could not be run. Commit.

### Task 5: Measure

- [ ] Single obstacles and wrong inputs with the final C code; `stuck.py` with `obstacle.ground` off and on, same new seeds, both gaits. No stop that the old rule made and the new one misses, except what the spec names.

### Task 6: Guides

- [ ] READMEs of core, both firmwares, sim, lair and rl, `docs/tutorial.md`, `docs/architecture.md`, and "Changed while building" of the software design. Full tests. Push. Ask before merging.
