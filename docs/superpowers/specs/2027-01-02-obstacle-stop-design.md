# Obstacle stop that looks at height

**Status:** approved and built 2 January 2027, in software only: it has never run with the real sensor. Results: [`tarsus_rl`](../../../software/tarsus_rl/README.md#the-obstacle-stop). Adds to [the software design](2026-12-24-software-design.md), which it changes only where it says so.

## Why

The stop that keeps the robot from walking into things looks through a fixed window in the depth picture (rows 25 to 60 %) and halts for anything nearer than 30 cm. It knows neither the robot's tilt nor the height of what it sees. So, in the simulation:

- it held the robot before ramps of 6° and more, and before most steps, although the legs can do both;
- with the body raised, as it is for getting free, it looked over edges, pipes and bars 45 to 70 mm high and walked into them. One run ended in a fault.

## Goals

- The robot walks up ramps to about 15° and over steps and pipes up to 40 mm without being held.
- It stops for everything higher, at any body height, and for bars that would hit it.
- No new falls, and it stops in front of walls, posts and boxes as before.

**Not goals:** seeing holes (only the app looks for those), and watching a wider strip. At 30 cm the strip is 21 cm wide, narrower than the robot, as before.

**It fails if** it ever trades a stop it should have made for a slope it should have climbed, or if missing data makes it less careful.

## Ways it could be built

| | For | Against |
|:---|:---|:---|
| **1. The main MCU sends tilt and body height, the vision MCU judges** (chosen) | Little data, the picture stays where it is, the tilt is measured | Both firmwares must be updated together |
| 2. The vision MCU works out the ground from the picture | The link stays as it is | A wall or a ramp can be taken for the floor. Not tried |
| 3. The vision MCU sends a height profile, the main MCU judges | One chip decides everything | Much more data and code, nothing gained |

## The rule

For each depth picture, with the tilt and height of the body:

1. Each pixel becomes a distance ahead and a height above the floor under the robot. The robot's own legs are left out as before.
2. The watched columns are cut into five strips, and each strip into pieces 2 cm long.
3. Going outwards, each strip follows the ground: the limit is the ground of the last piece seen plus the **step** (40 mm), and it rises by the **slope** from piece to piece. The ground of a piece is its lower quartile of heights. It can only count as ground below the limit, so a wall never becomes ground.
4. Before the first ground is seen, the limit begins at the floor under the robot. It rises with the slope for the part too near to see, and with the robot's own tilt if its front is up.
5. Above the limit, and no higher above the ground than the robot's top, a pixel belongs to an obstacle. The nearest distance that enough pixels agree on is sent, as before.

**Unchanged:** the 30 cm, blocking forward only, stopping when the vision MCU is silent for 0.5 s, and having to back away when something vanished at close range.

**When unsure, the old rule applies:** no tilt yet, tilt older than 0.3 s, or the new rule switched off.

## Parts

- **Core:** both rules in `tc_obstacle`. A link message `POSTURE` (tilt about X and Y, body height), so the link becomes version 3. Firmwares with different versions already refuse to walk forward. `tc_robot` says how high the body is in every mode, also while it sits.
- **Settings** on the vision MCU: `obstacle.ground` (on), `obstacle.step` (40 mm), `obstacle.slope`. Step and slope can only be made stricter, like every safety setting. `obstacle.top` and `obstacle.bottom` then matter for the old rule only.
- **Main firmware:** sends the posture at 50 Hz, from the thread that already writes to the link.
- **Vision firmware:** keeps the newest posture and its age.
- **Simulator:** the same messages over the same simulated link.

The tilt is the newest one, so up to about 0.1 s younger than the picture. The trial still worked with 0.2 s.

## How it is checked

- Core: drawn pictures of floor, ramps, edges, bars, walls and posts at several tilts and heights; wrong tilt and height; noise; a floor the sensor does not see; nothing nearer than 20 cm; 50 x 50 and 25 x 25 pixels; random pictures and postures.
- Simulator: walks up a ramp and over steps; stops for a wall, a post, a bar and a 50 mm edge, also with the body raised; falls back to the old rule without tilt.
- `software/tarsus_rl/stuck.py`, old and new rule on the same new ground.
- Both firmwares build, and the native tests pass.
- **Left for the robot:** the real sensor's noise, its blind zone, and what pixels 0 and 255 mean. Until then this has only been simulated.

## Changed while building

- **The vision MCU also says "clear".** Before, a stop ended when the sensor saw the floor or a wall farther away. The new rule reports neither, so the robot would have stayed blocked until it backed away. Now it counts as clear when nothing is in the way and every strip shows ground between 20 and 50 cm.
- **Every stop lasts at least half a second**, until the way has been clear that long. On ramps of 18 to 22°, at the limit, the robot otherwise twitched forward between two pictures.
- **Ground out of sight may have gone on rising**, for up to 10 cm. Without that the rule lost a ramp it saw from far away.
- **It looks 1.6 m ahead.** On a ramp of 12° it follows the ground for 1.3 m. If `safety.obstacle_stop` is set higher than that, it may stop too early there.

## The app's map

Asked for on 2 January 2027, after the stop was built. *Go*, *Inspect* and the other tasks plan on a map of their own, where everything more than 4 cm above the floor under the robot is an obstacle, and everything more than 5 cm below it is a hole. So they go around slopes that the stop now lets it walk, and getting free gives up before steps. The map gets the same rule:

- Each direction follows the ground outwards, in pieces of 2 cm, up and **down** by at most the slope of the stop. What the map calls height is then the height above the ground at that place. The 4 cm and the 18 cm for walking under things stay as they are. A hole is what lies more than about 4 cm lower at once, 5 cm right behind something it has to step over.
- **Going up**, ground out of sight may have gone on rising for 10 cm, as in the stop.
- **Going down**, only ground that is really seen counts. If lower ground comes into view behind a gap, it may be a slope or a hole. If a slope could explain it, the map calls it unknown, and the robot does not walk onto floor it has not seen. If not, it is a hole, as before.
- **Such a place is looked at from near.** The robot goes up to 29 cm, turns to it and looks. Near enough, a slope shows its ground and a hole does not. The body keeps 19 cm away from it to the side as well.
- **A ditch seen from afar is a gap with level ground behind it.** The old map drew floor across. A gap that is too wide for the distance now counts as such a place if the far wall of a ditch shows behind it, or ground more than about 4 cm lower. What a pipe across the way hides is no ditch: the ground behind is compared with the ground before the pipe.
- Recognising the place again also uses these heights. Otherwise the surface of a slope, which seems to sink as the robot climbs, would count as things that move.
- This is the app's code, `places.py`, also used by `tarsus_guide`. The robot's firmware does not change, and its obstacle stop has the last word.

**It must not** walk into any hole or off any edge that it avoided before. That is measured with edges and ditches of several depths, next to slopes and steps (`tarsus_rl/ways.py`).

## What is known from the trial

A throwaway version in Python, simulated, 20 pieces of ground each:

| At the goal | Usual walking, old and new | AI walking, old and new |
|:---|:---|:---|
| Slope | 60, 90 % | 80, 100 % |
| Steps | 55, 80 % | 85, 95 % |
| Hills | 85, 100 % | 100, 100 % |
| Pipes | 85, 100 % | 100, 100 % |
| Rough | 95, 95 % | 100, 100 % |

Known cost: with the usual 18 mm steps the robot walks up to an edge of 35 to 40 mm and gets stuck on it, where the old rule stopped it. Then it has to get free. And it stops 14 cm before a ramp of 26° instead of 19 cm.
