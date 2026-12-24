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

The planned connection goes through the vision MCU, see the [software architecture spec](../../docs/superpowers/specs/2026-12-23-software-architecture-design.md) (draft).

## Files

| File | What it is |
|:---|:---|
| `main.py` | The app and its layout |
| `requirements.txt` | Desktop dependencies |
| `buildozer.spec` | Android and iOS packaging |
