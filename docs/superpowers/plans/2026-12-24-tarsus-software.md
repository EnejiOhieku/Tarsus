# Tarsus Software Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the core, both firmwares, the simulated robot and the Lair app described in the spec.

**Architecture:** One portable C library (`software/tarsus_core`) holds everything that decides, encodes or parses. The Zephyr firmware, the ESP-IDF firmware and the MuJoCo simulator are thin shells around it. All of them, and Lair, speak the `rmw_zenoh` key format.

**Tech Stack:** C11, Zephyr v4.4.2, Zenbedded `5f12f89`, ESP-IDF v5.5, zenoh-pico, ROS 2 Lyrical, MuJoCo, Python 3, Kivy, eclipse-zenoh.

**Spec:** `docs/superpowers/specs/2026-12-24-software-design.md`

## Global Constraints

- Core frame +Y forward, +X right; ROS frame +X forward, +Y left. Convert only in the message layer.
- Leg order `rf rm rr lf lm lr`; joint order `coxa femur tibia`. Limits ±30, ±90, -60..+90 deg, femur + tibia >= -60 deg.
- No message, service or parameter can set a joint angle.
- `SERVO_OE` high until a leg is enabled on purpose, and on every error path.
- `tarsus_core` makes no operating system calls and allocates no memory.
- Safety parameters may only be made stricter than their defaults.
- Never report a simulated or calculated number as measured.
- Do not edit generated files; do not flash hardware.

## Review Focus

- `teleop_twist_keyboard` without `repeat_rate` goes silent between keys: the robot must stop and sit, not keep walking.
- Router restarts or Wi-Fi drops mid-walk: the robot stops, then reconnects without a reset.
- NaN, huge or truncated messages: rejected, and they must not refresh the command timer.
- Gait switched mid-stride, repeatedly: no foot jump and never fewer than three feet down.
- App killed while driving: same as commands lost.

## Tasks

### Task 1: Motion core

**Files:** `software/tarsus_core/{CMakeLists.txt,include/tarsus/*.h,src/tc_kinematics.c,src/tc_gait.c,src/tc_stabilise.c}`, tests `software/tarsus_core/tests/`

**Produces:** `tc_leg_ik(leg, foot[3], q[3]) -> bool`; `tc_gait_check(def) -> bool`; `tc_gait_tick(gait, dt, cmd, q[18]) -> bool`; `tc_filter_update(f, dt, gyro, accel)`; `tc_level_update(l, dt, ...)`

- [ ] Tests first: IK equals `gait.py` within 0.01 deg on random reachable points and agrees on every unreachable one; steady tripod equals `gait.py` within 0.01 deg; presets pass `tc_gait_check` and a two-foot gait fails; under random commands and gait changes at least three feet are down, joints stay in limits, and no foot target moves faster than the limit.
- [ ] Implement, run `pytest software/tarsus_core/tests`, commit.

### Task 2: Safety core

**Files:** `src/tc_robot.c`, `include/tarsus/tc_robot.h`, `tests/test_robot.py`

**Produces:** `tc_robot_init`, `tc_robot_request(r, source, request, now_ms, msg) -> bool`, `tc_robot_command(r, source, cmd, now_ms) -> bool`, `tc_robot_tick(r, inputs, outputs)`

- [ ] Tests first: one per row of the spec's mode, ownership and safety tables, with simulated time, including body speed zero within 1 s of the last command and seated within 2 s for every preset.
- [ ] Implement, run, commit.

### Task 3: Messages, parameters, link, depth

**Files:** `src/{tc_cdr,tc_msgs,tc_params,tc_config,tc_param_srv,tc_link,tc_a010}.c`, `tools/gen_ros_types.py`, `software/tarsus_ros/src/tarsus_msgs`

- [ ] Tests first: every message round-trips with the real ROS 2 Lyrical serializer; parameter ranges refuse; UART and depth parsers recover after garbage; every decoder survives random and truncated bytes under AddressSanitizer.
- [ ] Implement, run, commit.

### Task 4: Main firmware

**Files:** `software/tarsus_firmware/{src/*,app.overlay,prj.conf,west.yml,boards/*,patches/*}`

- [ ] Zenbedded patch: application type hashes, `zenbedded_transport_declare_service`, `zenbedded_transport_is_alive`, scouting when the address is empty.
- [ ] Threads per the spec; `native_sim` build uses fake sensors.
- [ ] End-to-end test against real ROS 2: topics, services, `ros2 param`, teleop, router restart.
- [ ] ESP32-S3 build. Commit.

### Task 5: Vision firmware

**Files:** `software/tarsus_vision_firmware/{main/*,components/*,sdkconfig.defaults}`

- [ ] Host-built test of the same network code against real ROS 2: compressed image, depth, parameters.
- [ ] ESP32-S3 build. Commit.

### Task 6: Simulated robot

**Files:** `software/tarsus_sim/{robot.py,core.py,test_core_walk.py}`, `build_model.py` for the depth camera

- [ ] Tests: every preset walks at the commanded speed within 10 %; levels to within 1 deg on a 5 deg slope; a 300 ms command loss stops within 1 s and seats within 2 s; an obstacle blocks forward motion; topics visible to real ROS 2.
- [ ] Implement, run with `stand.py` and `walk.py`, commit.

### Task 7: Lair

**Files:** `software/tarsus_lair/{main.py,lair.kv,rosz.py,robot.py,android_zenoh.py,tests/*}`

- [ ] Tests: messages match real ROS 2 bytes; drives the simulated robot as router and as client; stop on focus loss; settings built from the parameter list; screenshots checked.
- [ ] Implement, run, commit.

### Task 8: ROS workspace and docs

- [ ] `tarsus_depth`, `base_forward` frame, launch file; `colcon build`; metric depth matches the simulated scene.
- [ ] Update every README, `architecture.md`, `getting-started.md`, `development.md`, `AGENTS.md`. Final review of the whole branch. Commit and push.
