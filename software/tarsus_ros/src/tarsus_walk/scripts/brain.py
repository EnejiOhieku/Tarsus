"""What the walking network sees, and what its answers mean. Training and the ROS node both use this file, so they cannot differ.

In:  the point cloud (kept as a small height map, because the ground under the feet was seen seconds ago), the IMU, the
     foot loads, the speeds the operator wants, and the network's own last answer
Out: the settings of tarsus_msgs/BodyCommand: speed, height, roll, pitch, gait, step height, cycle and duty. Never a joint.

Frame: base_forward, +X ahead, +Y left, +Z up. Needs numpy only.
"""
import math
import numpy as np

PERIOD = 0.2                                    # s between decisions
GAITS = (1, 2, 3)                               # tripod, ripple, wave, as in BodyCommand
DUTY = {1: (.55, .10), 2: (.70, .08), 3: (.84, .04)}        # lowest that stands safely, and how much may be added
LENS = np.array([.0546, 0, .0072])              # m, the depth sensor in base_forward, from tarsus.urdf.xacro
AHEAD, SIDE = np.arange(-.20, .4401, .04), np.arange(-.20, .2001, .04)      # m, where the network looks at the map
PX, PY = (a.ravel() for a in np.meshgrid(AHEAD, SIDE, indexing='ij'))
CONTINUOUS = 8                                  # numbers in an answer, each -1..1, before the gait
SENSES = 3 + 1 + 9 + 12 + 4 + CONTINUOUS + 3
INPUTS = SENSES + len(PX)
MOST_FORWARD, MOST_SIDEWAYS, MOST_TURN = .12, .10, .8       # the firmware's default limits


def rotation(roll, pitch):
    """tilted body to level, both facing the same way"""
    a, b, c, d = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch); return np.array([[c, d * b, d * a], [0, a, -b], [-d, c * b, c * a]])


class HeightMap:
    """Heights around the robot, remembered while it walks over them. Position comes from the speeds the robot reports and the
    gyro, height from fitting each new cloud to what is already known."""
    CELL, N, KEEP = .02, 128, 1.0               # m, cells each way (it wraps around), m from the robot
    def __init__(s): s.z = np.full((s.N, s.N), np.nan, np.float32); s.x = s.y = s.yaw = s.up = 0.0

    def move(s, vx, vy, wz, dt):
        a = s.yaw + wz * dt / 2; s.x += (vx * math.cos(a) - vy * math.sin(a)) * dt; s.y += (vx * math.sin(a) + vy * math.cos(a)) * dt; s.yaw = math.remainder(s.yaw + wz * dt, 2 * math.pi)

    def _cells(s, x, y):
        """body coordinates to cells"""
        c, d = math.cos(s.yaw), math.sin(s.yaw); return np.floor((s.x + c * x - d * y) / s.CELL).astype(int), np.floor((s.y + d * x + c * y) / s.CELL).astype(int)

    def add(s, points, roll, pitch):
        """points: N x 3 in the depth sensor's optical frame, +Z ahead, +X right, +Y down"""
        i = np.arange(s.N); cx, cy = math.floor(s.x / s.CELL), math.floor(s.y / s.CELL); far = lambda c: abs((i - c + s.N // 2) % s.N - s.N // 2) * s.CELL > s.KEEP
        s.z[far(cx), :] = np.nan; s.z[:, far(cy)] = np.nan                       # forget before the map wraps onto it
        p = np.asarray(points, np.float32)
        if len(p) < 20: return
        p = (np.stack([p[:, 2], -p[:, 0], -p[:, 1]], 1) + LENS) @ rotation(roll, pitch).T; p = p[np.hypot(p[:, 0], p[:, 1]) < s.KEEP - .05]
        if len(p) < 20: return
        a, b = s._cells(p[:, 0], p[:, 1]); k, where, n = np.unique((a % s.N) * s.N + b % s.N, return_inverse=True, return_counts=True); new = np.bincount(where, p[:, 2]) / n
        old = s.z.ravel()[k]; both = np.isfinite(old)
        if both.sum() >= 15: s.up += float(np.clip(np.median(old[both] - new[both] - s.up), -.03, .03))
        new += s.up; s.z.ravel()[k] = np.where(both, .5 * old + .5 * new, new)

    def around(s, height):
        """how much higher the ground is than where the feet are expected, at PX, PY. 0 where unknown"""
        a, b = s._cells(PX, PY); z = np.stack([s.z[(a - i) % s.N, (b - j) % s.N] for i in (0, 1) for j in (0, 1)]); seen = np.isfinite(z); n = seen.sum(0)         # the four cells around each point
        return np.where(n > 0, np.clip(np.where(seen, z, 0).sum(0) / np.maximum(n, 1) - s.up + height, -.12, .12), 0)


class Senses:
    """collects the 50 Hz signals between two decisions"""
    def __init__(s): s.map = HeightMap(); s.last = np.zeros(CONTINUOUS + 3); s.last[CONTINUOUS] = 1; s.gyro, s.accel, s.feet = [], [], []; s.roll = s.pitch = s.astray = 0.0; s.turn = None; s.v = (0., 0., 0.); s.height = .066

    def imu(s, roll, pitch, gyro, accel, dt=.02): s.roll, s.pitch = roll, pitch; s.gyro.append(gyro); s.accel.append(accel); s.astray = 0.0 if s.turn is None else float(np.clip(s.astray + (s.turn - gyro[2]) * dt, -.4, .4)); s.map.move(s.v[0], s.v[1], gyro[2], dt)
    def loads(s, six): s.feet.append(six)
    def status(s, vx, vy, wz, height): s.v = (vx, vy, wz); s.height = height or .066
    def cloud(s, points): s.map.add(points, s.roll, s.pitch)

    def inputs(s, want):
        """the network's input, for the speeds the operator wants. Starts a new collection"""
        s.turn = float(want[2]) if any(abs(w) > 1e-3 for w in want) else None         # astray: how far, in rad, the robot has turned away from the heading it should have
        if s.turn is None: s.astray = 0.0
        g = np.array(s.gyro or [[0, 0, 0]], float); a = np.array(s.accel or [[0, 0, 9.81]], float); f = np.array(s.feet or [[0] * 6], float); s.gyro, s.accel, s.feet = [], [], []
        out = np.concatenate([[want[0] / MOST_FORWARD, want[1] / MOST_SIDEWAYS, want[2] / MOST_TURN, s.astray * 4], [s.roll * 8, s.pitch * 8], g.mean(0) * 2, np.sqrt((g ** 2).mean(0)) * 2, [np.std(np.linalg.norm(a, axis=1)) / 2],
                              f.mean(0), f[-1], [s.v[0] / MOST_FORWARD, s.v[1] / MOST_SIDEWAYS, s.v[2] / MOST_TURN, (s.height - .07) * 30], s.last, s.map.around(s.height) * 30])
        return np.clip(out, -5, 5).astype(np.float32)


def span(a, low, middle, high): return middle + (a * (high - middle) if a > 0 else a * (middle - low))


def settings(a, gait, want, astray=0.0):
    """an answer as BodyCommand fields. a: CONTINUOUS numbers, gait: 0..2. With no speed wanted the robot stays where it is.
    astray: turned back at 1 rad/s for each rad, so that the robot keeps its heading"""
    a = np.clip(np.asarray(a, float), -1, 1); moving = any(abs(w) > 1e-3 for w in want); k = span(a[0], .4, 1.0, 1.3); g = GAITS[gait]; low, more = DUTY[g]
    step = span(a[5], .012, .022, .035); duty = low + more * (a[7] + 1) / 2; swing = max(span(a[6], .16, .28, .38), 6 * step + .01)
    lim = lambda v, m: float(np.clip(v, -m, m))
    return dict(vx=lim(k * want[0], MOST_FORWARD), vy=lim(k * want[1], MOST_SIDEWAYS), wz=lim(k * want[2] + (.25 * a[1] + astray if moving else 0), MOST_TURN), height=float(span(a[2], .052, .068, .098)), roll=float(math.radians(8) * a[3]), pitch=float(math.radians(8) * a[4]),
                gait=g, step_height=float(step), period=float(np.clip(swing / (1 - duty), .4, 2.0)), duty=float(duty))


class Policy:
    """The trained network, without any learning library: two tanh layers"""
    def __init__(s, file):
        with np.load(file) as f: s.w = {k: f[k].astype(np.float32) for k in f.files}
        assert s.w['w0'].shape[0] == INPUTS and s.w['w2'].shape[1] == CONTINUOUS + 3, 'this network was trained for another version of brain.py'

    def raw(s, x):
        x = np.clip((x - s.w['mean']) / s.w['std'], -6, 6)
        for i in (0, 1): x = np.tanh(x @ s.w[f'w{i}'] + s.w[f'b{i}'])
        return x @ s.w['w2'] + s.w['b2']

    def __call__(s, x): y = s.raw(x); return np.clip(y[:CONTINUOUS], -1, 1), int(np.argmax(y[CONTINUOUS:]))


class Walker:
    """senses + network: call decide() every PERIOD"""
    def __init__(s, policy): s.policy, s.senses = policy, Senses()
    def decide(s, want): a, g = s.policy(s.senses.inputs(want)); s.senses.last = np.concatenate([a, np.eye(3)[g]]); return settings(a, g, want, s.senses.astray)
