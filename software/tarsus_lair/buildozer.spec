[app]
title = Tarsus Lair
package.name = tarsuslair
package.domain = com.enejiohieku.tarsus
source.dir = .
source.include_exts = py,png,kv,ttf,txt,npz
source.exclude_dirs = tests, tests_ros, p4a_recipes, bin
version = 0.6.0
requirements = python3,kivy==2.3.1,pyjnius,eclipse-zenoh,numpy,openssl,certifi
icon.filename = %(source.dir)s/icon.png
android.presplash_lottie = %(source.dir)s/splash.json
android.presplash_color = #212B31
orientation = landscape
fullscreen = 1

services = Router:router_service.py:foreground
android.permissions = INTERNET, ACCESS_NETWORK_STATE, ACCESS_WIFI_STATE, CHANGE_WIFI_MULTICAST_STATE, WAKE_LOCK, FOREGROUND_SERVICE, POST_NOTIFICATIONS
android.minapi = 26
android.api = 33
android.archs = arm64-v8a
# Rust packages need python-for-android's newer recipes, and rustup on this computer
p4a.branch = develop
p4a.local_recipes = ./p4a_recipes

[buildozer]
log_level = 2
warn_on_root = 1
