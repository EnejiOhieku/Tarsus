# tarsus_lair

Control app for Tarsus, built with Kivy for desktop and phones.

**State: scaffold.** It opens a window with placeholder buttons and cannot connect to the robot.

## Run on a computer

```bash
pip install -r requirements.txt
python3 main.py
```

## Build for Android

```bash
pip install buildozer
buildozer android debug
buildozer android deploy run
```

Neither has been checked recently.

## Planned

- [ ] Connect to the robot over Wi-Fi
- [ ] Joystick control and a stop button
- [ ] Battery, IMU and robot state
- [ ] Live camera view
- [ ] Depth view

The app will be a Zenoh node with a built-in router, see the [software design](../../docs/superpowers/specs/2026-12-24-software-design.md).

## Files

| File | What it is |
|:---|:---|
| `main.py` | The app and its layout |
| `requirements.txt` | Desktop dependencies |
| `buildozer.spec` | Android and iOS packaging |
