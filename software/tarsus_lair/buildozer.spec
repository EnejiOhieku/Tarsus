[app]
title = Tarsus Lair
package.name = tarsuslair
package.domain = com.enejiohieku.tarsus
source.dir = .
source.include_exts = py,png,jpg,kv,atlas,json
version = 0.1.0
requirements = python3,kivy==2.3.0,kivymd
orientation = landscape
fullscreen = 0

[buildozer]
log_level = 2
warn_on_root = 1

[android]
android.minapi = 26
android.sdk = 33
android.ndk = 25b
android.permissions = INTERNET, ACCESS_NETWORK_STATE, CAMERA
android.archs = arm64-v8a, armeabi-v7a

[ios]
ios.kivy_ios_url = https://github.com/kivy/kivy-ios
ios.kivy_ios_branch = master
ios.ios_deploy_url = https://github.com/phonegap/ios-deploy
ios.ios_deploy_branch = 1.10.0
