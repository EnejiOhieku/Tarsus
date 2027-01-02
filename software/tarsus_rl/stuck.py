#!/usr/bin/env python3
"""How often does the robot get stuck, does it notice, and does it get free? With and without getting free by itself, on the same ground.

    python3 stuck.py                            30 pieces each of pipes, slope, ditches, steps and tube, and normal ground. About 10 minutes on 4 cores
    python3 stuck.py --fields 6 --kinds pipes   quicker
    python3 stuck.py --kinds slope slope~       the obstacle stop, and the one the robot had before January 2027
    python3 stuck.py --station 8                the gas station with the usual gait instead: the app's own inspection round

It runs the app's own code (../tarsus_lair/guide.py and free.py) against the simulated robot, in simulated time. The depth pictures,
the obstacle stop and every limit are those of the robot. The true position is used to judge the results, never to steer.
Everything is simulated.
"""
import argparse, collections, math, multiprocessing as mp, os, pathlib, pickle, sys
from types import SimpleNamespace as N
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np
from env import HERE, C, Env, SimRobot, brain, ffi, terrain
sys.path.insert(0, str(HERE.parent / 'tarsus_lair'))
from core import Eyes
import free, guide, nose, places

POLICY = HERE.parent / 'tarsus_ros/src/tarsus_walk/scripts/policy.npz'
HARD, NORMAL = ('pipes', 'slope', 'ditches', 'steps', 'tube'), ('flat', 'hills', 'rough')
GOAL, LONGEST = 1.3, 75.                # m ahead, s
LATE = 5                                # x 20 ms: so much later the depth pictures arrive, as over a network
STILL, GOES = .25, .60                  # share of the told way in 2.4 s: below it is stuck, above it is not


class Clock:
    now = 1000.
    def monotonic(s): return s.now


class Rays(Eyes):
    """the depth sensor on a height field, without drawing it: many times faster. 50 x 50 rays for its 100 x 100 pixels, or 50 x 100 with rows=100. It does not see the robot's own legs"""
    def __init__(s, env, rows=50): super().__init__(env.r); s.e = env; u, v = np.meshgrid(np.linspace(-1, 1, 50) * math.tan(math.radians(35)), np.linspace(-1, 1, rows) * math.tan(math.radians(30))); s.rays = np.stack([u.ravel(), np.ones(50 * rows), -v.ravel()], 1).astype(np.float32); s.t = np.geomspace(.09, 2.28, 56).astype(np.float32); s.i, s.j = np.rint(np.linspace(0, rows - 1, 100)).astype(int), np.rint(np.linspace(0, 49, 121)).astype(int)
    def _look(s, *_):
        b = s.e.r.d.body('base_link'); R = b.xmat.reshape(3, 3); eye = (b.xpos + R @ [0, places.LENS[0], places.LENS[2]]).astype(np.float32); d = s.rays @ R.T.astype(np.float32); X, Y, Z = (eye[k] + d[:, k:k + 1] * s.t for k in range(3))
        i, j = (((X - terrain.X[0]) / terrain.CELL + .5).astype(np.int32).clip(0, terrain.NX - 1), ((Y - terrain.Y[0]) / terrain.CELL + .5).astype(np.int32).clip(0, terrain.NY - 1)); gap = Z - s.h[j, i]; hit = (gap < 0).any(1) & (gap[:, 0] > 0); k = np.argmax(gap[hit] < 0, 1); n = np.arange(len(k)); g0, g1 = gap[hit][n, k - 1], gap[hit][n, k]
        z = np.full(len(s.rays), np.nan); z[hit] = s.t[k - 1] + (s.t[k] - s.t[k - 1]) * g0 / (g0 - g1); z[s.e.g.random(len(z)) < s.e.lost] = np.nan; return z.reshape(-1, 50)[s.i][:, s.j]


class Quick(guide.Guide):
    """without threads: every step is called from here, so that the same seed gives the same run"""
    def _think(s, f, *a): return f(*a); yield
    def _ahead(s, v):
        yaw = s.track.yaw
        while True: yield v, 0., max(-.3, min(.3, places.wrap(yaw - s.track.yaw)))
guide.TASKS['ahead'] = 'walk ahead'


class Robot:
    """feeds a Guide with what the robot sends, and the robot with what the Guide wants, as Pilot does"""
    def __init__(s, sim, eyes, policy, recover, late=0, unstopped=False):
        s.unstopped = unstopped; s.r, s.eyes, s.late = sim, eyes, collections.deque(maxlen=late + 1); s.clock = guide.time = nose.time = Clock(); s.g = Quick(threads=False); s.g.recover = recover; s.walker = brain.Walker(policy) if policy else None; s.fields, s.n, s.rows, s.coming = None, 0, [], collections.deque()

    def sense(s):
        r, g, t = s.r, s.g, s.r.tele; a, b = ffi.new('float *'), ffi.new('float *'); C.tc_attitude_tilt(r.att, a, b); v = r.robot.gait.v; roll, pitch = b[0], -a[0]; gyro = [t.gyro[1], -t.gyro[0], t.gyro[2]]; w = s.walker and s.walker.senses
        if s.n % 5 == 0: g.status(N(vx=v[1], vy=-v[0], wz=v[2], roll=roll, pitch=pitch, height=r.robot.gait.height, stop_reason=ffi.string(C.tc_stop_reason_text(r.robot.stop_reason)).decode(), emote='', forward_blocked=bool(r.robot.forward_blocked), obstacle_distance=t.obstacle if t.obstacle_seen else math.nan, battery_voltage=7.6), r.mode in ('standing', 'walking'))
        g.feet(list(t.foot)); q = t.quat; g.imu(N(angular_velocity=N(x=gyro[0], y=gyro[1], z=gyro[2]), orientation=N(w=q[0], x=q[2], y=-q[1], z=q[3])))
        if w: s.n % 5 == 0 and w.status(v[1], -v[0], v[2], r.robot.gait.height); w.imu(roll, pitch, gyro, [t.accel[1], -t.accel[0], t.accel[2]]); w.loads(list(t.foot))

    def tick(s):
        """20 ms"""
        g, r = s.g, s.r
        if s.n % 10 == 0:
            f = r.depth(s.eyes.packet()); s.coming.append((s.n + LATE, f[1], f[0], f[2]))
            if s.unstopped: r.tele.obstacle_seen = False
            if s.n % 50 == 0: g.gas(N(state=r.gas.state, ppm=r.gas.ppm))
            if s.walker: u, v = np.meshgrid(*[np.arange(f[1])] * 2); z = np.frombuffer(f[2], np.uint8).reshape(f[0], f[1]) * .009; ok = (z > 0) & (z < 2.2); x = (u - 49.5) / 50 * math.tan(math.radians(35)) * z; y = (v - 49.5) / 50 * math.tan(math.radians(30)) * z; ok &= (z > .12) | (abs(x) < .1 * z); s.walker.senses.cloud(np.stack([x, y, z], -1)[ok])
        while s.coming and s.coming[0][0] <= s.n: g.depth(*s.coming.popleft()[1:], .02 * LATE)
        if s.n % 5 == 0: g._step()
        want, how = g.want or (0., 0., 0.), g.how
        if how: s.fields = dict(dict(vx=want[0], vy=want[1], wz=want[2], roll=0., pitch=0.), **how)
        elif s.walker:
            if s.n % 10 == 0: s.fields = s.walker.decide(want)
        else: s.fields = dict(vx=want[0], vy=want[1], wz=want[2])
        s.late.append(s.fields); f = s.late[0] or s.fields
        if f: c = ffi.new('struct tc_command *', C.tc_command_velocity(-f['vy'], f['vx'], f['wz'])); c.height, c.ry, c.rx = f.get('height', math.nan), f.get('roll', math.nan), -f.get('pitch', math.nan); c.gait, c.step_height, c.period, c.duty = f.get('gait', 0), f.get('step_height', math.nan), f.get('period', math.nan), f.get('duty', math.nan); r.command(c)
        (r.twenty if hasattr(r, 'twenty') else lambda: [r.step() for _ in range(20)])(); s.n += 1; s.clock.now += .02; s.sense(); p = r.position(); v = r.robot.gait.v; w = g.watcher
        s.rows.append((s.clock.now, p[1], -p[0], r.heading(), v[1], -v[0], v[2], bool(g.rescue) or g.task == 'free', w.state, dict(w.signs), bool(r.robot.forward_blocked)))


def judge(rows):
    """what really happened, by the true position. Returns the attempts to get free; the moments when it was told to move: when, share of the told way, busy getting free, what it thought, its signs; and the times it was really stuck, in s"""
    T = np.array([r[:7] for r in rows]); busy = np.array([r[7] for r in rows]); n = 120; looks = []; yaw = T[:, 3]; way = np.cumsum(np.stack([T[:, 4] * np.cos(yaw) - T[:, 5] * np.sin(yaw), T[:, 4] * np.sin(yaw) + T[:, 5] * np.cos(yaw)], 1), 0) * .02; turned = np.cumsum(T[:, 6]) * .02; true = np.unwrap(yaw)
    for i in range(n, len(T), 20):
        X = way[i] - way[i - n]; D = np.hypot(*X); turn = turned[i] - turned[i - n]
        if D >= .07: looks.append((i, float((T[i, 1:3] - T[i - n, 1:3]) @ X / D ** 2), bool(busy[i]), rows[i][8], rows[i][9]))
        elif abs(turn) >= .6: looks.append((i, float((true[i] - true[i - n]) / turn), bool(busy[i]), rows[i][8], rows[i][9]))
    began = []
    for i in (i for i in range(1, len(busy)) if busy[i] and not busy[i - 1]):
        share = next((l[1] for l in reversed(looks) if l[0] <= i), math.nan); end = next((k for k in range(i, len(busy)) if not busy[k]), None); off = np.hypot(*(T[i:(end or len(T)) + 500, 1:3] - T[i, 1:3]).T).max() > .25
        if end or off: began.append(dict(at=i, share=share, took=T[(end or len(T)) - 1, 0] - T[i, 0], freed=bool(off)))          # else the run was over first
    times, run = [], 0
    for k, l in enumerate((*looks, (0, 9., 0, 0, 0))):
        if l[1] < STILL and not l[2]: run += 1
        else:
            if run >= 3: times.append(1.6 + .4 * run)
            run = 0
    return began, looks, times


def anew(r, seed):
    """nothing left over from the run before"""
    r.seen_ms = r.posture_ms = None; r.rng, r.rng2 = np.random.default_rng(seed), np.random.default_rng(seed + 1); r.charge, r.volts = 1., math.nan; r.acc_sum[:] = r.gyr_sum[:] = 0; r.a010, r.link = ffi.new('struct tc_a010 *'), ffi.new('struct tc_link_decoder *'); r.a010.buf = r._buf


_env = {}
def trial(job):
    """straight ahead, GOAL metres. A * after the kind: the obstacle stop sees nothing, to know what the legs can do. A ~: it stops for anything near, as it did at first"""
    who, kind, level, seed, recover = job; e = _env.get('env') or _env.setdefault('env', Env(0, True)); e.reset(kind.rstrip('*~'), level, (guide.SPEED, 0, 0), 14, seed); r = e.r; anew(r, seed); r.vision.obstacle.ground = not kind.endswith('~')
    eyes = _env.get('eyes') or _env.setdefault('eyes', Rays(e)); eyes.h = e.h.astype(np.float32); s = Robot(r, eyes, brain.Policy(POLICY) if who == 'network' else None, recover, e.late, kind.endswith('*')); y0 = r.position()[1]; fell = False; gave = ''; held = 0
    while s.clock.now < 1000 + LONGEST and held < 300:
        if s.n == 10: s.g.start('ahead', guide.SPEED)
        s.tick(); fell = r.mode not in ('standing', 'walking') or r.tilt() > 35; held = held + 1 if r.robot.forward_blocked else 0
        if fell or r.position()[1] - y0 > GOAL: break
        if s.n > 12 and not s.g.job: gave = s.g.result; break
    rescues, looks, times = judge(s.rows); return dict(job=job, way=float(r.position()[1] - y0) / GOAL, seconds=s.clock.now - 1000, fell=bool(fell), gave=gave, held=held >= 300, stuck=times, rescues=rescues, looks=looks, notes=[(n['title'], n['details']) for n in s.g.notes.items])


def station(job):
    """the app's own inspection round in the gas station or another of the simulator's places, with the usual gait and no camera"""
    seed, recover, minutes, *world = job; r = SimRobot(*(world or ['pipeline']), seed=seed); r.stand_up(); s = Robot(r, Eyes(r), None, recover); fell = False
    while s.clock.now < 1000 + 60 * minutes + 400:
        if s.n == 10: s.g.start('inspect', float(minutes))
        s.tick(); fell = r.mode not in ('standing', 'walking') or r.tilt() > 35
        if fell or s.n > 12 and not s.g.job: break
    rescues, looks, times = judge(s.rows); x, y = r.position()[:2]; return dict(job=('usual', 'station', 0, seed, recover), seconds=s.clock.now - 1000, fell=bool(fell), result=s.g.result, stuck=times, rescues=rescues, looks=looks, home=float(np.hypot(x, y)), floor=float(s.g.map.floor.sum() * places.CELL ** 2), notes=[(n['title'], n['details'], n['x'], n['y']) for n in s.g.notes.items], off=float(np.hypot(s.g.pose[0] - y, s.g.pose[1] + x)))


def by_hand(job):
    """a person holds the stick forward for 30 s, and the app only watches. Returns when it was really stuck, and when it said so"""
    kind, level, seed = job; import robot; r = robot.rough(kind, level, seed); r.stand_up(); s = Robot(r, Eyes(r), None, True); P, since, said = [], None, None
    while s.clock.now < 1030:
        if s.n > 10: s.g.want = guide.SPEED, 0., 0.
        s.tick(); P.append(r.position()[:2].copy())
        if r.robot.forward_blocked: P.clear()           # held by the obstacle stop, that is something else
        if since is None and len(P) > 200 and np.hypot(*(P[-1] - P[-150])) < .05: since = s.clock.now - 1003
        if s.g.stuck and not said: said = s.clock.now - 1000
    return job, since, said


SIGNS = (('told to turn, no turn', lambda g: g['no_turn']), ('jerks', lambda g: g['jerks']), ('a foot in the air', lambda g: g['lifted']), ('swings aside', lambda g: g['aside']), ('tilts more and more', lambda g: g['tips']), ('ground does not come nearer', lambda g: g['ground'] == 'still'), ('map: it does not move', lambda g: g['match'] == 'still'), ('map, and feet or tilt agree', lambda g: g['match'] == 'still' and (g['lifted'] or g['tips'])))
def signs(R):
    """each sign alone, and all together, in the runs without getting free"""
    L = [l for r in R if not r['job'][4] for l in r['looks'] if l[4]]; bad, good = [l for l in L if l[1] < STILL], [l for l in L if l[1] > GOES]; pc = lambda f, a: f'{100 * np.mean([bool(f(l)) for l in a]):5.1f} %' if a else '   -  '
    print(f'\nsigns, in {len(bad)} moments when it was really stuck and {len(good)} when it got on       noticed   false'); [print(f'  {n:30} {pc(lambda l: f(l[4]), bad)} {pc(lambda l: f(l[4]), good)}') for n, f in SIGNS]
    for n, w in (('all together: stuck', 'stuck'), ('all together: unknown', 'unknown'), ('all together: moving', 'moving')): print(f'  {n:30} {pc(lambda l: l[3] == w, bad)} {pc(lambda l: l[3] == w, good)}')


def table(R, rows):
    pc = lambda v: f'{100 * np.mean(v):4.0f} %' if len(v) else '     -'
    print(f'{"":22}really stuck   at the goal     held by the     fell         tried to get free   took    false   gave up   s to the goal'); print(f'{"":22}               before after    obstacle stop   before after       and did                                before after')
    for name, pick in rows:
        a = [r for r in R if pick(r['job'])]; b, c = [r for r in a if not r['job'][4]], [r for r in a if r['job'][4]]; q = [x for r in c for x in r['rescues']]; true = [x for x in q if not x['share'] > GOES]; both = [(r['seconds'], t['seconds']) for r, t in zip(b, c) if t['way'] >= 1]
        print(f'{name:22}{pc([bool(r["stuck"]) for r in b])}        {pc([r["way"] >= 1 for r in b])} {pc([r["way"] >= 1 for r in c])}   {pc([r["held"] for r in b])} {pc([r["held"] for r in c])}   {sum(r["fell"] for r in b):3} {sum(r["fell"] for r in c):3} of {len(b):3}   {len(true):4}  {pc([x["freed"] for x in true])}   {np.median([x["took"] for x in true]) if true else 0:5.1f} s   {len(q) - len(true):3}      {sum(bool(r["gave"]) for r in c):3}      {np.mean([x for x, _ in both]) if both else 0:4.0f} {np.mean([x for _, x in both]) if both else 0:4.0f}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('--fields', type=int, default=30, help='pieces of each kind'); p.add_argument('--kinds', nargs='+', default=[*HARD, *(k + '*' for k in HARD), *NORMAL], help='as in terrain.py. With a * the obstacle stop is off, with a ~ it stops for anything near'); p.add_argument('--who', nargs='+', default=['network', 'usual'], choices=('network', 'usual')); p.add_argument('--seed', type=int, default=950_000)
    p.add_argument('--hand', action='store_true', help='instead: a person steers, and the app only says that it is stuck'); p.add_argument('--station', type=int, help='so many rounds in the gas station instead'); p.add_argument('--world', default='pipeline', help='another place than the gas station for --station: parlour, warehouse, ...'); p.add_argument('--minutes', type=float, default=3, help='of looking around in each of them'); p.add_argument('--save', help='a file for everything'); o = p.parse_args(); kinds = [*HARD, 'bank', *NORMAL]
    with mp.get_context('spawn').Pool() as pool:
        if o.hand: R = pool.map(by_hand, [(k, l, o.seed + n) for k, l in (('pipes', .6), ('pipes', .8), ('pipes', .9), ('hills', .8), ('flat', .1)) for n in range(o.fields)], 1)
        elif o.station: R = pool.map(station, [(o.seed + n, rec, o.minutes, o.world) for n in range(o.station) for rec in (False, True)], 1)
        else: R = pool.map(trial, [(w, k, (.6, .9, 1.1)[n % 3], o.seed + 1000 * (kinds.index(k.rstrip('*~')) if k.rstrip('*~') in kinds else 50) + n, rec) for w in o.who for k in o.kinds for n in range(o.fields) for rec in (False, True)], 2)
    if o.save: pickle.dump(R, open(o.save, 'wb'))
    print('Everything here is simulated.\n')
    if o.hand:
        bad, good = [r for r in R if r[1] is not None], [r for r in R if r[1] is None]; took = [max(0, r[2] - r[1]) for r in bad if r[2]]; print(f'steered by hand: really stuck {len(bad)} times, noticed {len(took)}, half of them within {np.median(took):.1f} s and 90 % within {np.percentile(took, 90):.1f} s. Of {len(good)} others it said so in {sum(bool(r[2]) for r in good)}'); return
    if o.station:
        for rec in (False, True):
            a = [r for r in R if r['job'][4] == rec]; q = [x for r in a for x in r['rescues']]; true = [x for x in q if not x['share'] > GOES]; n = len(a)
            print(('with' if rec else 'without') + f' getting free: {n} rounds of {np.mean([r["seconds"] for r in a]):.0f} s, really stuck {sum(len(r["stuck"]) for r in a)} times for {sum(map(sum, (r["stuck"] for r in a))):.0f} s together, fell {sum(r["fell"] for r in a)}, came home {sum(r["home"] < .5 and not r["fell"] for r in a)}, saw {np.mean([r["floor"] for r in a]):.1f} m2, map off by {np.mean([r["off"] for r in a]):.2f} m' + (f'. Tried {len(true)} times, free {sum(x["freed"] for x in true)}, {np.median([x["took"] for x in true]) if true else 0:.0f} s each, false alarms {len(q) - len(true)}' if rec else ''))
    else: [(print('\n' + {'network': 'AI walking', 'usual': 'Usual gait'}[w]), table(R, [(k, lambda j, k=k: j[:2] == (w, k)) for k in o.kinds] + [('hard ground together', lambda j: j[0] == w and j[1] in HARD), ('the same, stop off *', lambda j: j[0] == w and j[1].endswith('*')), ('the same, old stop ~', lambda j: j[0] == w and j[1].endswith('~') and j[1][:-1] in HARD), ('normal together', lambda j: j[0] == w and j[1] in NORMAL)])) for w in o.who]
    signs(R)


if __name__ == '__main__': main()
