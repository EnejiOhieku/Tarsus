"""The training world: the simulated robot on rough ground, seen only through the sensors the real one has.

It runs the firmware's own motion and safety code (tarsus_core), so the network learns with the real limits in place.
Every episode changes the ground, the friction, the weight, the servos, the sensors' faults and what the operator wants.
All numbers here are assumed or simulated.
"""
import math, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'tarsus_sim'), str(HERE.parent / 'tarsus_ros/src/tarsus_walk/scripts')]
from core import C, SimRobot, ffi
import mujoco, numpy as np
import brain, terrain

LEVELS = (.1, 1.2); EASY = .7                   # difficulty: from, to, and where the hard half begins
RAYS = 33                                       # each way: a third of the sensor's pixels is enough for the map
EXTRA = 6 + 1 + 1 + 6
_u = np.linspace(-1, 1, RAYS); RAY = np.stack([a.ravel() for a in np.meshgrid(_u * math.tan(math.radians(35)), _u * math.tan(math.radians(30)))] + [np.ones(RAYS ** 2)], 1)      # optical frame
_t = np.geomspace(.09, 2.28, 56)                # m along the view
KEPT = ('robot', 'tele', 'att')


class RoughRobot(SimRobot):
    """the same robot with coarser physics steps (2.5 ms, not 1), about twice as fast"""
    COARSE = True
    def step(s):
        if not s.COARSE: return super().step()
        mujoco.mj_step(s.m, s.d, 2); s.step_n += 5; x = s.d.sensordata; s.acc_sum[:] = 5 * x[s.acc:s.acc + 3]; s.gyr_sum[:] = 5 * x[s.gyr:s.gyr + 3]; s._sense()
        if s.step_n % 20 == 0: s._tick()

    def twenty(s):
        for _ in range(4 if s.COARSE else 20): s.step()


class Env:
    def __init__(s, seed=0, coarse=True, randomise=True):
        s.rng = np.random.default_rng(seed); s.r = RoughRobot(seed=seed, change=terrain.add_field); s.randomise = randomise; s.odds = None; r = s.r; r.COARSE = coarse
        terrain.fill(r.m, np.zeros((terrain.NY, terrain.NX)))
        r.m.opt.timestep = .0025 if coarse else .001; mujoco.mj_forward(r.m, r.d)
        while r.step_n < 600: r.clear(); r.twenty()
        assert r.request('arm')[0] and r.request('stand')[0]
        while r.step_n < 4600: r.clear(); r.twenty()
        assert r.mode == 'standing', r.mode
        n = mujoco.mj_stateSize(r.m, mujoco.mjtState.mjSTATE_INTEGRATION); s.state = np.zeros(n); mujoco.mj_getState(r.m, r.d, s.state, mujoco.mjtState.mjSTATE_INTEGRATION)
        s.c = {k: bytes(ffi.buffer(getattr(r, k))) for k in KEPT}; s.step0 = r.step_n; s.base = r.m.body('base_link').id
        s.nominal = {k: getattr(r.m, k).copy() for k in ('body_mass', 'body_inertia', 'geom_friction', 'actuator_forcerange')}; s.kp = r.kp.copy(); s.stall = s.nominal['actuator_forcerange'][:, 1]
        s.foot = {r.m.geom(f'foot_{l}').id for l in ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')}; s.floor = r.m.geom('floor').id; s.feet_geoms = [r.m.geom(f'foot_{l}').id for l in ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')]

    def reset(s, kind=None, level=None, want=None, seconds=16.0, seed=None):
        r, g = s.r, s.rng if seed is None else np.random.default_rng(seed); s.g = g
        cell = None if kind or s.odds is None else int(g.choice(len(s.odds), p=s.odds))
        s.kind = kind or (terrain.KINDS[cell // 2] if cell is not None else g.choice(terrain.KINDS)); s.level = level if level is not None else g.uniform(*LEVELS) if cell is None else g.uniform(*((LEVELS[0], EASY), (EASY, LEVELS[1]))[cell % 2]); s.h = terrain.make(s.kind, s.level, g); terrain.fill(r.m, s.h)
        for k, v in s.nominal.items(): getattr(r.m, k)[:] = v
        r.kp[:] = s.kp; s.late, s.noise, s.lost, s.blind = 0, .01, 0.0, False
        if s.randomise:
            m = g.uniform(.9, 1.2); r.m.body_mass[s.base] *= m; r.m.body_inertia[s.base] *= m; r.m.geom_friction[:, 0] = g.uniform(.4, 1.1)
            r.kp *= g.uniform(.75, 1.1); r.m.actuator_forcerange[:] = s.nominal['actuator_forcerange'] * g.uniform(.8, 1.0)
            r.accel_bias, r.gyro_bias = g.normal(0, .05, 3), g.normal(0, .005, 3); s.late = int(g.integers(0, 4)); s.noise, s.lost = g.uniform(.005, .02), g.uniform(0, .3); s.blind = g.random() < .04
        mujoco.mj_setState(r.m, r.d, s.state, mujoco.mjtState.mjSTATE_INTEGRATION); r.step_n = s.step0
        for k in KEPT: ffi.buffer(getattr(r, k))[:] = s.c[k]
        r._servos(0x3f); mujoco.mj_forward(r.m, r.d)
        s.fixed = want; s.left = round(seconds / brain.PERIOD); s.until = 0; s.t = 0; s.senses = brain.Senses(); s.command, s.vel, s.mean = None, np.zeros(3), np.zeros(3); s.before = np.zeros(brain.CONTINUOUS + 3); s.before[brain.CONTINUOUS] = 1; s._wish(); s._sense_frame(); s.senses.cloud(s.look())
        return s.observe()

    def _wish(s):
        """what the operator wants, changing now and then"""
        if s.fixed is not None: s.want = np.array(s.fixed, float); return
        if s.t < s.until: return
        g = s.g; s.until = s.t + int(g.integers(20, 60)); kind = g.random(); fwd = g.uniform(.04, .12)
        s.want = np.array([fwd, 0, 0] if kind < .5 else [fwd, 0, g.uniform(-.4, .4)] if kind < .75 else [g.uniform(-.1, .1), g.uniform(-.08, .08), g.uniform(-.3, .3)] if kind < .9 else [0, 0, g.uniform(-.6, .6)] if kind < .97 else [0, 0, 0])

    def _sense_frame(s):
        """20 ms of sensor data, turned from the CAD frame (+Y ahead) to base_forward as the firmware does"""
        r, t = s.r, s.r.tele; a, b = ffi.new('float *'), ffi.new('float *'); C.tc_attitude_tilt(r.att, a, b); v = r.robot.gait.v
        s.senses.status(v[1], -v[0], v[2], r.robot.gait.height); s.senses.imu(b[0], -a[0], [t.gyro[1], -t.gyro[0], t.gyro[2]], [t.accel[1], -t.accel[0], t.accel[2]]); s.senses.loads(list(t.foot))

    def look(s):
        """the point cloud: rays from the depth sensor to the ground, with its rounding and noise"""
        if s.blind: return np.zeros((0, 3))
        R = s.r.d.body('base_link').xmat.reshape(3, 3); eye = s.r.d.body('base_link').xpos + R @ [0, brain.LENS[0], brain.LENS[2]]; d = np.stack([RAY[:, 0], RAY[:, 2], -RAY[:, 1]], 1) @ R.T       # CAD: +X right, +Y ahead
        P = eye + d[:, None] * _t[None, :, None]; i = np.clip(((P[..., 0] - terrain.X[0]) / terrain.CELL + .5).astype(int), 0, terrain.NX - 1); j = np.clip(((P[..., 1] - terrain.Y[0]) / terrain.CELL + .5).astype(int), 0, terrain.NY - 1); gap = P[..., 2] - s.h[j, i]
        hit = (gap < 0).any(1) & (gap[:, 0] > 0); k = np.argmax(gap[hit] < 0, 1); n = np.arange(len(k)); g0, g1 = gap[hit][n, k - 1], gap[hit][n, k]; z = _t[k - 1] + (_t[k] - _t[k - 1]) * g0 / (g0 - g1)
        z = np.round(z * (1 + s.g.normal(0, s.noise, len(z))) / .009) * .009; keep = (s.g.random(len(z)) >= s.lost) & (z > .05); return (RAY[hit] * z[:, None])[keep]

    def observe(s): s.x = s.senses.inputs(s.want); return s.x

    def privileged(s): return np.concatenate([s.vel * 8, s.mean * 8, [s.level], [s.r.m.geom_friction[0, 0]], [min(2., s.r.d.sensordata[a]) for a in s.r.fsr]]).astype(np.float32)

    def send(s, f):
        c = ffi.new('struct tc_command *', C.tc_command_velocity(-f['vy'], f['vx'], f['wz'])); c.height, c.ry, c.rx = f.get('height', math.nan), f.get('roll', math.nan), -f.get('pitch', math.nan)
        c.gait, c.step_height, c.period, c.duty = f.get('gait', 0), f.get('step_height', math.nan), f.get('period', math.nan), f.get('duty', math.nan); s.r.command(c)

    def step(s, a=None, gait=0, fields=None):
        """0.2 s. a and gait: the network's answer; or fields: a BodyCommand of your own. Returns inputs, reward, fallen, over"""
        r = s.r; new = s.before if a is None else np.concatenate([np.clip(a, -1, 1), np.eye(3)[gait]]); f = fields if a is None else brain.settings(a, gait, s.want, s.senses.astray); old = s.command or f; s.command = f
        x0, y0 = r.position()[:2]; h0 = r.heading(); tilt = shake = touch = load = refused = 0.0
        for i in range(10):
            s.send(f if i >= s.late else old); r.clear(); r.twenty(); s._sense_frame(); v = r.d.qvel; tilt += r.tilt() ** 2; shake += v[3] ** 2 + v[4] ** 2; load += float(np.max(np.abs(r.d.actuator_force) / s.stall)); refused += r.robot.command_limited or r.robot.gait_rejected
            c = r.d.contact.geom[:r.d.ncon]; touch += any(int(p[0] if p[1] == s.floor else p[1]) not in s.foot for p in c)
        s.senses.cloud(s.look()); x1, y1 = r.position()[:2]; turned = math.remainder(r.heading() - h0, 2 * math.pi); m = h0 + turned / 2; dx, dy = (x1 - x0) / .2, (y1 - y0) / .2
        s.vel = np.array([-dx * math.sin(m) + dy * math.cos(m), -(dx * math.cos(m) + dy * math.sin(m)), turned / .2]); w = s.want
        tilt, shake, touch, load, refused = math.sqrt(tilt / 10), math.sqrt(shake / 10), touch / 10, load / 10, refused / 10; e = math.hypot(s.vel[0] - w[0], s.vel[1] - w[1])
        s.info = dict(tilt=tilt, shake=shake, touch=touch, load=load, refused=refused, error=e, along=float(s.vel[:2] @ w[:2] / (w[:2] @ w[:2])) if w[:2].any() else math.nan)
        fallen = r.mode not in ('standing', 'walking') or r.tilt() > 35
        s.mean = .8 * s.mean + .2 * s.vel; speed = math.hypot(w[0], w[1]); off = math.hypot(s.mean[0] - w[0], s.mean[1] - w[1])         # over about a second: legs always make the body surge a little
        along = float(s.mean[:2] @ w[:2]) / speed ** 2 if speed > .01 else 1 - off / .05; aside = abs(s.mean[0] * w[1] - s.mean[1] * w[0]) / speed ** 2 if speed > .01 else 0.0
        reward = 2.0 * max(-.5, min(along, 1)) - 1.0 * max(0, along - 1.1) - .5 * min(aside, 1) + .4 * math.exp(-((s.mean[2] - w[2]) / .15) ** 2) - .25 * min(tilt / 4, 3) ** 2 - .5 * min(shake, 2) - .6 * touch - .3 * load - .2 * refused \
            - .02 * float(np.sum((new[:brain.CONTINUOUS] - s.before[:brain.CONTINUOUS]) ** 2)) - .1 * float(np.any(new[brain.CONTINUOUS:] != s.before[brain.CONTINUOUS:])) - 30 * fallen
        s.before = new; s.senses.last = new; s.t += 1; s._wish(); return s.observe(), reward, fallen, s.t >= s.left
