"""
Tarsus Lair — Cross-platform control app for the Tarsus hexapod robot.

Built with Kivy + KivyMD. Runs on:
  - Linux / macOS / Windows (desktop)
  - Android (via Buildozer)
  - iOS (via kivy-ios)

Features (planned):
  - Live camera stream viewer (MJPEG / WebRTC from Vision ESP32-S3)
  - ToF depth map visualization
  - Joystick locomotion control (gaits, speed, direction)
  - Servo position monitor
  - Battery / telemetry dashboard
  - ROS 2 topic bridge (via tarsus_ros Zenoh transport)

Run:
  pip install -r requirements.txt
  python main.py
"""

import os
os.environ.setdefault("KIVY_NO_ENV_CONFIG", "1")

from kivy.app import App
from kivy.uix.boxlayout import BoxLayout
from kivy.uix.label import Label
from kivy.uix.button import Button
from kivy.lang import Builder
from kivy.clock import Clock


KV = """
<TarsusRoot>:
    orientation: "vertical"
    padding: "16dp"
    spacing: "12dp"

    Label:
        id: status_label
        text: "🦀 Tarsus Lair"
        font_size: "28sp"
        bold: True
        size_hint_y: 0.15

    Label:
        id: telemetry_label
        text: "Connecting to robot…"
        font_size: "14sp"
        color: 0.7, 0.7, 0.7, 1
        size_hint_y: 0.1

    BoxLayout:
        id: stream_area
        size_hint_y: 0.55
        canvas.before:
            Color:
                rgba: 0.1, 0.1, 0.1, 1
            Rectangle:
                pos: self.pos
                size: self.size
        Label:
            text: "Camera / ToF Stream"
            color: 0.4, 0.4, 0.4, 1

    BoxLayout:
        orientation: "horizontal"
        size_hint_y: 0.2
        spacing: "8dp"

        Button:
            text: "▶ Connect"
            on_release: app.on_connect()
        Button:
            text: "⏹ Stop"
            on_release: app.on_stop_robot()
        Button:
            text: "⚙ Settings"
            on_release: app.on_settings()
"""

Builder.load_string(KV)


class TarsusRoot(BoxLayout):
    pass


class TarsusLairApp(App):
    title = "Tarsus Lair"

    def build(self):
        self.root_widget = TarsusRoot()
        # Poll telemetry every second (placeholder)
        Clock.schedule_interval(self._update_telemetry, 1.0)
        return self.root_widget

    def _update_telemetry(self, dt):
        """Placeholder telemetry update — replace with real ROS/Zenoh data."""
        lbl = self.root_widget.ids.get("telemetry_label")
        if lbl:
            lbl.text = "Status: Not connected | Battery: -- V | IMU: --"

    def on_connect(self):
        """TODO: Establish WebSocket / Zenoh connection to tarsus_firmware."""
        lbl = self.root_widget.ids.get("status_label")
        if lbl:
            lbl.text = "🦀 Tarsus Lair — Connecting…"

    def on_stop_robot(self):
        """TODO: Send emergency stop command."""
        pass

    def on_settings(self):
        """TODO: Open settings screen (robot IP, port, stream quality)."""
        pass


if __name__ == "__main__":
    TarsusLairApp().run()
