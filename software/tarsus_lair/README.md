# tarsus_lair

Control app for Tarsus, for desktop and Android. It speaks ROS 2's own protocol directly, and is its own Zenoh router, so it needs neither ROS nor a laptop.

**State: works on a computer, tested against the [simulated robot](../tarsus_sim/README.md#the-simulated-robot).** It has never met the real robot. On a phone it opens. The first try, version 0.4.0, could not start its router; later versions should fix that and has not been tried yet.

## Run on a computer

```bash
pip install -r requirements.txt
python3 main.py                              # is a router, and links to others on this network
python3 main.py --router 192.168.1.5:7447    # also links to this one, if it is not found by itself
```

To try it without a robot, start `python3 ../tarsus_sim/robot.py` in a second terminal.

## With and without a laptop

| On the network | What happens |
|:---|:---|
| Robot and app | The robot finds the app's router and joins it |
| Also a laptop with `ros2 launch tarsus_bringup tarsus.launch.py` | Both routers link within seconds, whichever started first. ROS and the app see the same robot |
| The laptop leaves | The app keeps working. If the robot was on the laptop's router, it stops, then joins the app's |
| Another phone or computer with Lair | Links the same way. The first to take control drives |

The **Connection** page shows what it is linked with, takes an address for a router that is not found by itself, and has a switch to keep to itself.

Two robots on linked networks need different ROS domains (`net.domain` on the robot), or they answer to the same commands. The app has no button for that yet: put `"domain": 1` in its `lair.json`.

## Drive

1. **Switch servos on**, then **Stand up**. The orange button always offers the next step.
2. Left stick walks, right stick turns. Let go and the robot stops. Keyboard: `W A S D`, `Q` and `E`, space to stop.
3. **Sit down**, then **Switch servos off**.

- The **Posture** page shows yaw, pitch and roll from the robot's IMU, and has sliders for height, pitch and roll. They also hold while it walks. Yaw starts at zero and drifts slowly, because the robot has no compass.
- **On a phone you can steer by tilting it.** Both ways count only while your finger is down, from how you held the phone at that moment. Let go and the robot stops.
    - Drive page: **Steer by tilting**, then hold the left stick. Tilt the far edge down to walk, up to walk back, and to a side to turn.
    - Posture page: hold **Hold and tilt**, and the body copies the phone's pitch and roll, and turns as far as you turn. The pitch and roll stay when you let go; **Level** ends them. On phones without a gyro it copies only pitch and roll.
    - Tested with a made-up phone sensor against the simulated robot, not on a phone yet.
- **The AI page lets the walking network choose how to walk**, on the phone or computer itself, without ROS or a laptop. You steer as before. The network picks speed, gait, step and posture from the depth sensor, IMU and feet. Switch it on there or on the Drive page; the Posture sliders wait while it drives.
    - Its weights come with the app. **Get the newest** downloads those on the project's `main` branch, **Choose a file** takes a `policy.npz` from the phone, and an https address or shared Google Drive link works too. On a computer you can also drop the file on the page.
    - A file is checked first: if it does not fit this robot, the old weights stay. Weights are only numbers, nothing in the file is run. Even so, bad weights can make the robot walk badly, so use files you trust and try them in the simulator first. The robot's own limits always stay on.
    - Train your own: [tarsus_rl](../tarsus_rl/README.md#train-longer-on-a-graphics-card). Tested in simulation only.
- The **Emotes** page has nine short moves and a dance, once the robot stands.
- **Stop** is on every page. After it, press **Continue** to walk again.
- The robot also stops if you switch to another window, close the app, or lose Wi-Fi.
- The app can take control from ROS. ROS cannot take it from the app.
- The top view shows each leg where it was told to be. A foot gets brighter with its load.
- The settings pages list whatever the robot offers, so they need no update when the firmware changes.

> [!WARNING]
> Anyone on the same Wi-Fi can drive the robot. Use a network with a password that only you know.

## Build for Android

Needs Linux, Java, [rustup](https://rustup.rs) because Zenoh is compiled for the phone, and `autoconf automake libtool libltdl-dev cmake zip unzip`. The first build downloads several gigabytes, including Google's Android tools, whose licence you have to accept.

```bash
pip install buildozer
buildozer android debug deploy run
```

If it stops with `Aidl not found`, buildozer picked a preview of the build tools. Install a stable one with its own `sdkmanager "build-tools;36.0.0" "platforms;android-33"`, and set `android.skip_update = True` in `buildozer.spec`.

`splash.py` draws the moving logo. After changing it, run `python3 splash.py`: Android plays the `splash.json` it writes.

On the phone the router runs in a foreground service, so it stays up when the screen is off. If that service does not start, the router runs inside the app instead, and stops with it. The Connection page says which. The simplest network is the phone's own hotspot: the robot looks for a router there first.

## Test

```bash
pytest tests                      # needs mujoco, and a display: xvfb-run -a pytest tests
pytest tests_ros                  # message encoding against ROS 2, in a sourced workspace
```

## Files

| File | What it is |
|:---|:---|
| `main.py`, `screens.kv` | The app and its layout |
| `pilot.py` | What the app knows and can ask. Usable from your own scripts |
| `network.py`, `brain.py`, `policy.npz` | The walking network: weights, downloads, running it. The last two are copies from `tarsus_walk` |
| `tilt.py` | How the phone was moved: yaw, pitch and roll |
| `rosz.py`, `cdr.py`, `ros_types.py` | A ROS 2 node over Zenoh, message encoding, type hashes (generated by `tarsus_core/tools`) |
| `splash.py`, `splash.json` | The moving logo, and the same for Android (generated) |
| `android_parts.py`, `router_service.py`, `p4a_recipes`, `buildozer.spec` | Android |
| `fonts` | B612, under the [Open Font License](fonts/OFL.txt) |
