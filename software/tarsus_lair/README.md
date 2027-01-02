# tarsus_lair

Control app for Tarsus, for desktop and Android. It speaks ROS 2's own protocol directly, and is its own Zenoh router, so it needs neither ROS nor a laptop.

**State: works on a computer, tested against the [simulated robot](../tarsus_sim/README.md#the-simulated-robot).** It has never met the real robot. From a phone it has steered the simulated robot, but lost the connection when the robot walked. Since version 0.10.0 that should be mended: it is tested here with a made-up bad Wi-Fi and a slowed-down app, not on a phone yet.

## Run on a computer

```bash
pip install -r requirements.txt
python3 main.py                              # is a router, and links to others on this network
python3 main.py --router 192.168.1.5:7447    # also links to this one, if it is not found by itself
```

To try it without a robot, start `python3 ../tarsus_sim/robot.py --world parlour` in a second terminal. It also prints things to ask the assistant for.

A computer gets a window with a side bar, the assistant always beside the page, and shortcuts: `Ctrl` and `1` to `9` for the pages, `Ctrl` `J` for the assistant, `F11` for the whole screen. `--touch` shows the phone's layout instead.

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

On a phone the side bar has five places: **Drive**, **Go**, **Body** (posture and emotes), **AI** (assistant, its model, and the walking network) and **Settings** (robot, camera and connection). State, gas, battery and **Stop** are always at the top.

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
- **The buttons on the camera picture, on Drive and on Go, take a photo, record a video** without sound, **and switch the light**: auto, on, off. On a phone, photos and videos go to the gallery, album *Tarsus* (Android 10 or newer), on a computer to `Pictures/Tarsus`; videos become MP4 if ffmpeg is installed, otherwise AVI. A video ends after 30 minutes, when the robot is gone or when you leave the app. Saving on a phone has not been tried yet.
- **Gas** stands beside the battery, in ppm, when the robot has its gas sensor. Red means alarm: the robot beeps too. It warms up for 1 to 4 minutes after switching on. See [Gas and inspections](#gas-and-inspections).
- **Body > Emotes** has nine short moves and a dance, once the robot stands.
- **On a phone the page ends above the keyboard**, so that you see what you write, and **Stop**. If you closed the keyboard, tap the field and it opens again. Hold a finger on a field to paste. Closing and opening was tried on an emulated Android 13 phone. The menu for pasting was seen there too, but pasting itself was only tried on a computer.
- Android's **back** goes back inside the app. Twice in a row on Drive leaves it.
- **If the app froze or closed**, open **Settings > Connection** after starting it again: it shows what Android and the app noted, and shares it. Your keys are not in it. An error in the app stops the robot, but no longer closes the app.
- **Stop** is on every page. After it, press **Continue** to walk again.
- **If the Wi-Fi stumbles, the robot stops and stays standing**, and walks on when the connection is back. After 5 s without a word it sits down and switches its servos off (`safety.lost_timeout`).
- The robot also stops when you leave or close the app. On a computer, a job of the assistant goes on while another window is in front.
- **Pictures are dropped rather than delayed** when the network or the phone is too slow. The Drive page says so if a picture is old.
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
| **Explore** | Visits everything it can reach within 4 m and draws the map. For more, send it farther and explore again |
| **Find** | Searches for one of 67 everyday things until the camera sees it, and walks up to it |
| **Follow > A person** | Stays 1.4 m behind them. The robot is slow, 10 cm a second |
| **Follow > The gas to the leak** | Goes to where the gas comes from, [see below](#gas-and-inspections) |
| **Report** | Inspects the place, makes the inspection report, or starts a new map and a new report |
| **Come back** | Returns to where the map began |
| Type a sentence | The assistant works out the steps, [see below](#the-assistant) |

**Stop**, a stick or key, or leaving the app ends all of it.

- **Position** comes from the commanded speed and the gyro, corrected by matching depth with the map. In two simulated walks of a minute it was at most 9 cm off, in a simulated inspection of 9 minutes on gravel at most 24 cm. With the plain gait (**AI walking** off) its feet got caught on a cable once, and the map was 80 cm off. Real feet slip, so expect worse.
- **It walks up and down slopes and over low steps**, and [keeps away from edges](#slopes-steps-and-edges).
- **It does not walk onto floor it has not seen**, and treats a drop as a wall. Real depth sensors miss dark, shiny and glass surfaces, so do not let it roam near stairs.
- **It sees only forward, and up to 2 m.** Something that comes from the side or behind is not noticed.
- **In a pipe** it counts the lower part of the rounded sides as floor. Switch on AI walking there: with the usual gait its feet slip, and the map with them.
- **Recognition makes mistakes.** It was trained on photos, taken higher than 10 cm above the floor. In the simulator only the ball and the figure of a person are recognised well; other things often get a wrong name.

### Slopes, steps and edges

The map follows the ground in every direction it sees, by the same rule as the robot's [obstacle stop](../tarsus_vision_firmware/README.md#obstacle-stop). Until January 2027 it measured everything from the floor under the robot, and went around every slope.

| Ahead | On the map |
|:---|:---|
| Slope up or down, up to about 15° | Floor |
| Step up or down, up to about 4 cm | Floor |
| Anything that stands higher than that above the ground at its place | Obstacle |
| Step down of more than that, close enough to see that it is one | Edge, like a wall |
| Ground that goes down out of sight | Not floor. A way may lead there if there is no better one |

- **From a distance the top of a ramp and the edge of a table look the same:** the floor ends, and lower ground comes into view behind it. The robot then walks up until the place is 29 cm ahead of its middle, turns to it and looks for about a second. If the ground goes on, it walks on. If not, the place becomes an edge on the map.
- Its front feet reach 15 cm ahead of its middle. It also does not pass such a place closer than 19 cm to the side.
- **It cannot see behind itself.** In every task it backs up at most 30 cm, and only over floor it has seen before.
- **A ditch** wider than about 8 cm shows as a gap in the floor with its far wall behind. **It does not notice narrower ones.**
- [Measured in the simulation](../tarsus_rl/README.md#the-apps-map-on-slopes-and-at-edges), only there. **Do not test it at stairs or a table edge with the real robot**: put a board on books and hold the robot.

### When it gets stuck

Nothing on the robot measures how far it has come. It looks for signs in the last 2 s, and says *stuck* only when senses of different kinds agree for a second or so, or when it was told to turn and the gyro shows none:

| Sense | Sign |
|:---|:---|
| IMU | Told to turn, and no turn. Swings aside. Jerks from side to side. Tilts more and more |
| Feet | One foot hardly carries any weight |
| Depth | The legs walk, but the ground ahead does not come nearer |
| Map | The legs walk, but its place on the map stays. Counts only if the feet or the tilt agree |

If it sees too little to tell, the answer is *unknown*, and it walks on. Only if it jerks hard for 7 s, and no ground comes nearer all that time, does that count as stuck by itself.

**To get free** it goes through this, and stops as soon as it gets on:

1. It stands level, raises the body to 95 mm and lifts its feet 50 mm high, and walks on. Its usual step is 18 mm.
2. It backs up 13 cm, turns to face the edge straight on, and tries again.
3. It backs up, moves 10 to 20 cm to the side where the obstacle is lower, and tries again.

If nothing works it stops, tells you why, and marks the place on the map. From then on it plans its ways around it.

| Who walks it | What happens |
|:---|:---|
| The robot itself: Go, Inspect, the assistant, `tarsus_guide` | It gets free by itself, and then goes on with its task |
| You, with or without AI walking | **I am stuck** appears on the picture, with the reason. It does nothing until you press **Free it** |
| **Free it**, at any time | It begins at once, even if it does not feel stuck |

- **Stop**, a stick or a key ends it at once. It backs up and steps aside only over floor it has seen, never where the ground goes down out of sight. After a false alarm it may be up to 30 cm further on than its map says. Until the map is right again it therefore allows for both, and walks ahead only over floor it sees at that moment. The joint limits, the obstacle stop and the check for drops stay on.
- Each time goes into the inspection report: where, why, and how it ended.
- **An edge in front is not stuck either.** If it cannot see the floor ahead, it gives up that way but not its task, and looks for another.
- **Held by the obstacle stop is not stuck.** That stop halts the robot before anything higher than 4 cm and slopes of more than about 15°. By itself the robot then looks for another way. It does not try to climb over.
- **Tasks use slopes and low steps too.** The app's map follows the ground by the same rule as the stop, up and down. [How, and what it does at edges](#slopes-steps-and-edges).
- **Simulated:** with the usual gait it reached its goal over pipes in 97 % of the runs, before in 7 %. On all ground together it got free in 209 of 215 attempts, in about 5 s, and never fell. 17 alarms in 780 runs were false. [All results, and how to measure it yourself](../tarsus_rl/README.md#getting-stuck). On the real robot these limits will need another look.

### Gas and inspections

The robot measures the gas at several places, compares them with what a small leak would give, and goes on to where there should be more. It ends as near to the leak as it gets, marks it on the map as *gas leak* and writes it into the report. Red spots on the map: the larger, the more gas.

> [!WARNING]
> **The robot is not made for explosive air, and its sensor cannot tell you that a place is safe.** The ppm values are estimates from a sensor that is not calibrated. Following gas, it goes no nearer above 5000 ppm, a tenth of what can explode, but nothing stops you from driving it there by hand.

- **Tested in simulation only**, with an assumed gas cloud. In 60 trials of the calculation alone, half of the answers were within 25 cm of the leak. In a pipe it cannot tell on which side the leak is, and says so: "give or take 1 m". Real air moves in less orderly ways.
- It takes 2 to 5 minutes. If it smells nothing, it explores first. If there is about the same everywhere, it says that it did not find the source.

**Report > Inspect this place** needs no internet and no language model. The robot visits what it can reach, takes a photo every metre, follows gas if there is some, comes back, and the report opens. Allow 5 to 15 minutes.

**Report > Inspect with the assistant** appears when you have [set up the assistant](#the-assistant). It is optional. The language model then coordinates: it can use the same round, goes to valves, gauges and damage for a closer look, reads signs, writes each finding with a photo and sums up. It takes longer and can be wrong, so check what it wrote.

**The report** is one HTML file with the map, the robot's way, findings, photos, the gas over time and what it recognised. It opens in any browser, needs no internet, and prints on A4. It goes to `Documents/Tarsus` on a computer and to `Download/Tarsus` on a phone. In it are the leaks it found, every photo you took since the map was begun, and the findings that the assistant wrote down. A report from the simulated robot says so at the top.

### The assistant

Tell it what you want in **AI > Assistant** on a phone, or in the panel on the right on a computer. A language model on the internet plans the job and uses the robot's abilities as tools; walking, map and depth stay on the phone or computer. **Ideas** has things to try, for each of the simulator's places.

- **Long jobs:** it writes a plan and ticks it off, shows each step, and asks you when something is unclear. Write to it while it works to change the job. After **Stop**, a lost connection or closing the app, **Go on** takes the job up again.
- **It keeps going when the network or a model fails:** it tries again, then changes to another model. By itself it only changes to free ones. Choose yours under **AI > Model > If it fails, use**.
- **39 tools:** look, scan, smell, follow gas, light, an inspection round, note a finding, make the report, map, point at something in the picture to measure and enlarge it, walk, go near, turn to, find, explore, follow, posture, emotes, photo, video, wait for something to happen, do something later or every few minutes, save places, remember, and more.
- **It measures with the depth sensor:** how far, wide and high things are, gaps it fits through, headroom, steps, holes and slopes.
- **It writes its own programs** for what repeats, counts or measures. Each is tried without moving first, and its mistakes go back to the model. Ask it to save one, and call it by name later.

```python
total = 0
for side in range(4):
    if distance_ahead() < 0.7:
        say("Something is in the way")
        break
    walk(0.6)
    photo()
    total += len(objects())
    turn(90)
return total
```

The language looks like Python, but `script.py` runs it word by word: it has no files, no internet and no imports, only [49 functions of the robot](tools.py) and arithmetic. Angles are in degrees.

**It cannot** move a single leg or joint, switch the servos on, or change settings other than the light. **Stop** ends everything at once. What it remembers, its programs and the talk are saved on the device.

1. Under **AI > Model**, choose your provider, enter your key and press **Save and test**, then choose a model from the list. [Token Harbor](https://tokenharbor.ai) comes with a free DeepSeek model that reads pictures.
    - Others with an OpenAI-style API: DeepSeek, OpenRouter, OpenAI, Google Gemini, Groq and Mistral are in the list. For any other, type a name, press **Add** and enter its address.
    - A server in your own network works too, for example Ollama at `http://192.168.1.5:11434/v1`. It needs no key.
    - Each provider keeps its own key and model.
2. Type what you want under **AI > Assistant**.

> [!IMPORTANT]
> Most models cost money. The provider receives your words, what the robot recognised, and camera pictures unless you switch them off. Keys are stored unencrypted in the app's own folder, and each is sent only to its provider's address.

**Tested** with Token Harbor's free DeepSeek model and the simulated robot. It read the gauge of the gas station (6 bar, in 2 minutes and 23 steps), and found what lies under the sofa. A model can still be wrong or slow, and free ones have limits. The other providers in the list have not been tried.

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
| `main.py`, `screens.kv`, `desk.kv` | The app, its pages, and the window on a computer, made with [KivyMD](https://github.com/kivymd/KivyMD) |
| `pilot.py` | What the app knows and can ask. Usable from your own scripts |
| `network.py`, `brain.py`, `policy.npz` | The walking network: weights, downloads, running it. The last two are copies from `tarsus_walk` |
| `guide.py`, `places.py` | Going by itself: the tasks; position, map and paths. `tarsus_guide` runs the same files |
| `free.py` | Noticing that it is stuck, and the moves to get free |
| `nose.py` | The gas sensor: readings by place, and where the gas comes from |
| `report.py` | The inspection report |
| `sight.py`, `sight.onnx` | Recognising things: YOLOX-Tiny by Megvii, [Apache License 2.0](sight.LICENSE.txt), unchanged |
| `agent.py`, `tools.py` | The assistant: the talk with the model, and what it can use. Add a tool with `@tool` |
| `script.py` | The language of its programs |
| `shapes.py` | What the depth picture says about things, gaps, headroom and ground |
| `ideas.py` | Things to ask for. `robot.py` prints them too |
| `footage.py` | Photos and videos |
| `trouble.py` | Report of errors and freezes |
| `android_parts.py`, `java/` | What only a phone needs. Nothing in Python may run on Android's own thread: it would wait for the rest of the app, and Android closes an app that does not take touches for 5 s |
| `tilt.py` | How the phone was moved: yaw, pitch and roll |
| `rosz.py`, `cdr.py`, `ros_types.py` | A ROS 2 node over Zenoh, message encoding, type hashes (generated by `tarsus_core/tools`) |
| `splash.py`, `splash.json` | The moving logo, and the same for Android (generated) |
| `router_service.py`, `p4a_recipes`, `buildozer.spec` | Android |
| `fonts` | B612, under the [Open Font License](fonts/OFL.txt) |
