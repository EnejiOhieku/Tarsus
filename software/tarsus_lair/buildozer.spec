[app]
title = Tarsus Lair
package.name = tarsuslair
package.domain = com.enejiohieku.tarsus
source.dir = .
source.include_exts = py,png,kv,ttf,txt,npz,onnx
source.exclude_dirs = tests, tests_ros, p4a_recipes, bin, java
version = 0.11.0
requirements = python3,kivy==2.3.1,pyjnius,eclipse-zenoh,numpy,openssl,certifi,kivymd==2.0.0,materialyoucolor,materialshapes,asynckivy==0.6.4,asyncgui==0.6.3
icon.filename = %(source.dir)s/icon.png
android.presplash_lottie = %(source.dir)s/splash.json
android.presplash_color = #212B31
orientation = landscape
fullscreen = 1

android.add_src = java
services = Router:router_service.py:foreground
android.permissions = INTERNET, ACCESS_NETWORK_STATE, ACCESS_WIFI_STATE, CHANGE_WIFI_MULTICAST_STATE, WAKE_LOCK, FOREGROUND_SERVICE, POST_NOTIFICATIONS
android.minapi = 26
android.api = 33
android.archs = arm64-v8a
# recognises things in the camera picture, see sight.py
android.gradle_dependencies = com.microsoft.onnxruntime:onnxruntime-android:1.32.0
# that library brings every kind of processor; the rest of the app is only for this one
android.add_packaging_options = exclude 'lib/x86/**', exclude 'lib/x86_64/**', exclude 'lib/armeabi-v7a/**'
# Rust packages need python-for-android's newer recipes, and rustup on this computer
p4a.branch = develop
p4a.local_recipes = ./p4a_recipes

[buildozer]
log_level = 2
warn_on_root = 1
