# tarsus_lair

Cross-platform control app for the **Tarsus** hexapod robot.

Built with **Kivy** + **KivyMD**. Targets desktop (Linux/macOS/Windows) and mobile (Android/iOS via Buildozer).

## Planned Features

| Feature | Status |
|:---|:---|
| Live camera stream (MJPEG / WebRTC from Vision ESP32-S3) | 🔲 Planned |
| ToF depth map visualization | 🔲 Planned |
| Joystick locomotion control (gaits, speed, direction) | 🔲 Planned |
| Servo position monitor | 🔲 Planned |
| Battery / IMU telemetry dashboard | 🔲 Planned |
| ROS 2 topic bridge (Zenoh transport) | 🔲 Planned |

## Run (Desktop)

```bash
cd software/tarsus_lair
pip install -r requirements.txt
python main.py
```

## Build for Android

```bash
pip install buildozer
buildozer android debug    # first build takes ~20 min
buildozer android deploy run
```

## Project Layout

```
tarsus_lair/
├── main.py          ← App entry point & KV layout (inline)
├── requirements.txt ← Desktop deps (kivy, kivymd)
├── buildozer.spec   ← Android / iOS packaging config
└── ui/              ← Additional KV layouts (screens added here)
```
