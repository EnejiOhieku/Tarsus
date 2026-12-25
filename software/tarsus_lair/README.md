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

**Settings > Connection** shows what it is linked with, takes an address for a router that is not found by itself, and has a switch to keep to itself.

Two robots on linked networks need different ROS domains (`net.domain` on the robot), or they answer to the same commands. The app has no button for that yet: put `"domain": 1` in its `lair.json`.

## Drive

The side bar has five places: **Drive**, **Go**, **Body** (posture and emotes), **AI** (assistant and walking network) and **Settings** (robot, camera and connection). State, battery and **Stop** are always at the top.

1. **Switch servos on**, then **Stand up**. The orange button always offers the next step.
2. Left stick walks, right stick turns. Let go and the robot stops. Keyboard: `W A S D`, `Q` and `E`, space to stop.
3. **Sit down**, then **Switch servos off**.

- **Body > Posture** shows yaw, pitch and roll from the robot's IMU, and has sliders for height, pitch and roll. They also hold while it walks. Yaw starts at zero and drifts slowly, because the robot has no compass.
- **On a phone you can steer by tilting it.** Both ways count only while your finger is down, from how you held the phone at that moment. Let go and the robot stops.
    - Drive page: switch on **Steer by tilting**, then hold the left stick. Tilt the far edge down to walk, up to walk back, and to a side to turn.
    - Body > Posture: hold **Hold and tilt**, and the body copies the phone's pitch and roll, and turns as far as you turn. The pitch and roll stay when you let go; **Level** ends them. On phones without a gyro it copies only pitch and roll.
    - Tested with a made-up phone sensor against the simulated robot, not on a phone yet.
- **AI > Walking lets the network choose how to walk**, on the phone or computer itself, without ROS or a laptop. You steer as before. The network picks speed, gait, step and posture from the depth sensor, IMU and feet. Switch it on there or on the Drive page; the Posture sliders wait while it drives.
    - Its weights come with the app. **Get the newest** downloads those on the project's `main` branch, **Choose a file** takes a `policy.npz` from the phone, and an https address or shared Google Drive link works too. On a computer you can also drop the file on the page.
    - A file is checked first: if it does not fit this robot, the old weights stay. Weights are only numbers, nothing in the file is run. Even so, bad weights can make the robot walk badly, so use files you trust and try them in the simulator first. The robot's own limits always stay on.
    - Train your own: [tarsus_rl](../tarsus_rl/README.md#train-longer-on-a-graphics-card). Tested in simulation only.
- **The Go page lets the robot go by itself**: see [below](#go-by-itself).
- **The two buttons on the camera picture, on Drive and on Go, take a photo or record a video**, without sound. On a phone they go to the gallery, album *Tarsus* (Android 10 or newer). On a computer they go to `Pictures/Tarsus`; videos become MP4 if ffmpeg is installed, otherwise AVI. A video ends after 30 minutes, when the robot is gone or when you leave the app. Saving on a phone has not been tried yet.
- **Body > Emotes** has nine short moves and a dance, once the robot stands.
- Android's **back** goes back inside the app. Twice in a row on Drive leaves it.
- **If the app froze or closed**, open **Settings > Connection** after starting it again: it shows what Android and the app noted, and shares it. Your keys are not in it. An error in the app stops the robot, but no longer closes the app.
- **Stop** is on every page. After it, press **Continue** to walk again.
- The robot also stops if you switch to another window, close the app, or lose Wi-Fi.
- The app can take control from ROS. ROS cannot take it from the app.
- The top view shows each leg where it was told to be. A foot gets brighter with its load.
- The settings pages list whatever the robot offers, so they need no update when the firmware changes.

> [!WARNING]
> Anyone on the same Wi-Fi can drive the robot. Use a network with a password that only you know.

## Go by itself

The phone or computer sees, maps, plans and steers, without internet or ROS. The robot must be standing and under your control.

| On the Go page | What it does |
|:---|:---|
| Touch the camera picture or the map | Walks to that spot, around obstacles |
| **Explore** | Visits everything it can reach and draws the map |
| **Find** | Searches for one of 80 everyday things until the camera sees it, and walks up to it |
| **Follow a person** | Stays 1.4 m behind them. The robot is slow, 10 cm a second |
| **Come back** | Returns to where the map began |
| Type a sentence | The assistant works out the steps, see below |

**Stop**, a stick or key, or leaving the app ends all of it.

- **Position** comes from the commanded speed and the gyro, corrected by matching depth with the map. In two simulated walks of a minute it was at most 9 cm off. Real feet slip, so expect worse.
- **It does not walk onto floor it has not seen**, and treats a drop as a wall. Real depth sensors miss dark, shiny and glass surfaces, so do not let it roam near stairs.
- **It sees only forward, and up to 2 m.** Something that comes from the side or behind is not noticed.
- **Recognition makes mistakes.** It was trained on photos, taken higher than 10 cm above the floor. In the simulator only the ball and the figure of a person are recognised well; other things often get a wrong name.

### The assistant

A language model on the internet chooses between the abilities above, plus looking, turning, waiting, emotes, photos and videos. It never steers the legs, and has no tool to switch servos on or change settings. It can keep facts and routines you teach it: *"Patrol means: explore, then come back and wave. Remember that."* They are saved on the device.

1. Under **AI > Assistant**, choose your provider, enter your key and press **Save and test**, then choose a model from the list. [Token Harbor](https://tokenharbor.ai) comes with a free DeepSeek model that reads pictures.
    - Others with an OpenAI-style API: DeepSeek, OpenRouter, OpenAI, Google Gemini, Groq and Mistral are in the list. For any other, type a name, press **Add** and enter its address.
    - A server in your own network works too, for example Ollama at `http://192.168.1.5:11434/v1`. It needs no key.
    - Each provider keeps its own key and model.
2. On the **Go** page, type what you want.

> [!IMPORTANT]
> Most models cost money. The provider receives your words, what the robot recognised, and camera pictures unless you switch them off. Keys are stored unencrypted in the app's own folder, and each is sent only to its provider's address.

Tested with Token Harbor's free DeepSeek models and the simulated robot: it described the parlour from a picture, found the ball, waved and came back, and learned and repeated a routine. The other providers in the list have not been tried.

## Build for Android

Needs Linux, Java, [rustup](https://rustup.rs) because Zenoh is compiled for the phone, and `autoconf automake libtool libltdl-dev cmake zip unzip`. The first build downloads several gigabytes, including Google's Android tools, whose licence you have to accept.

```bash
pip install buildozer
buildozer android debug deploy run
```

If it stops with `Aidl not found`, buildozer picked a preview of the build tools. Install a stable one with its own `sdkmanager "build-tools;36.0.0" "platforms;android-33"`, and set `android.skip_update = True` in `buildozer.spec`.

`splash.py` draws the moving logo. After changing it, run `python3 splash.py`: Android plays the `splash.json` it writes.

On the phone the router runs in a foreground service, so it stays up when the screen is off. If that service does not start, the router runs inside the app instead, and stops with it. **Settings > Connection** says which. The simplest network is the phone's own hotspot: the robot looks for a router there first.

## Test

```bash
pytest tests                      # needs mujoco, and a display: xvfb-run -a pytest tests
pytest tests_ros                  # message encoding against ROS 2, in a sourced workspace
```

## Files

| File | What it is |
|:---|:---|
| `main.py`, `screens.kv` | The app and its layout, made with [KivyMD](https://github.com/kivymd/KivyMD) |
| `pilot.py` | What the app knows and can ask. Usable from your own scripts |
| `network.py`, `brain.py`, `policy.npz` | The walking network: weights, downloads, running it. The last two are copies from `tarsus_walk` |
| `guide.py`, `places.py` | Going by itself: the tasks; position, map and paths. `tarsus_guide` runs the same files |
| `sight.py`, `sight.onnx` | Recognising things: YOLOX-Tiny by Megvii, [Apache License 2.0](sight.LICENSE.txt), unchanged |
| `agent.py` | The assistant. Add a tool with `@tool` |
| `footage.py` | Photos and videos |
| `trouble.py` | Report of errors and freezes |
| `android_parts.py`, `java/` | What only a phone needs. Nothing in Python may run on Android's own thread: it would wait for the rest of the app, and Android closes an app that does not take touches for 5 s |
| `tilt.py` | How the phone was moved: yaw, pitch and roll |
| `rosz.py`, `cdr.py`, `ros_types.py` | A ROS 2 node over Zenoh, message encoding, type hashes (generated by `tarsus_core/tools`) |
| `splash.py`, `splash.json` | The moving logo, and the same for Android (generated) |
| `router_service.py`, `p4a_recipes`, `buildozer.spec` | Android |
| `fonts` | B612, under the [Open Font License](fonts/OFL.txt) |
