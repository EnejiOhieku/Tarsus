#!/usr/bin/env python3
"""Walk the Tarsus MuJoCo model with the tripod gait.

python3 walk.py                       checks: IK, walking, sidestep, turning, stopping, top speed
python3 walk.py --view                watch a tour; or give a command: --vy 0.08 --vx 0 --wz 0   (m/s, m/s, rad/s)
python3 walk.py --gif walk.gif        record it
"""
import argparse, math, sys
from concurrent.futures import ProcessPoolExecutor
import mujoco, numpy as np
from gait import LEGS, L3, FOOT_R, HIPS, TripodGait, Unreachable, leg_ik
from stand import Sim, by_segment, check, pct, realtime

SERVO_DT = 0.02     # hobby servos take a new target every 20 ms
TOUR = [(2, 0, 0, 0), (4, 0, .08, 0), (1, 0, 0, 0), (4, .08, 0, 0), (1, 0, 0, 0), (4, 0, 0, .8), (1, 0, 0, 0), (4, .03, .06, -.4), (1, 0, 0, 0)]


class Walker:
    def __init__(w, sim=None, **gait):
        w.s, w.g = sim or Sim(), TripodGait(**gait); s = w.s
        s.place(np.array(w.g.update(0)), w.g.height + 0.001); s.run(0.5)
        w.legs = {b.id: n[-2:] for b in map(s.m.body, range(s.m.nbody)) for n in [b.name] if n[-3:-2] == '_' and n[-2:] in LEGS}

    def yaw(w): R = w.s.d.body('base_link').xmat; return math.atan2(R[3], R[0])

    def go(w, seconds, vx=0, vy=0, wz=0, frame=None):
        """drive with a body-frame command; returns what happened"""
        s, d = w.s, w.s.d; n = round(SERVO_DT / s.m.opt.timestep); r = dict(tilt=0.0, loaded=np.zeros(18), sat=np.zeros(18), bad=set(), zmin=9.0, zmax=0.0)
        sq, load, k = np.zeros(18), None, 0
        for _ in range(round(seconds / SERVO_DT)):
            d.ctrl[:] = w.g.update(SERVO_DT, vx, vy, wz); down = np.repeat([w.g.on_floor(l) for l in LEGS], 3)
            for _ in range(n):
                mujoco.mj_step(s.m, d)
                if frame: frame()
                load = np.abs(d.actuator_force) / s.stall; sq += load ** 2; k += 1; r['loaded'] = np.maximum(r['loaded'], load * down); r['sat'] += load > 0.98
            feet, other = s.contacts(); r['bad'] |= other; r['tilt'] = max(r['tilt'], s.tilt())
            r['zmin'], r['zmax'] = min(r['zmin'], d.qpos[2]), max(r['zmax'], d.qpos[2])
        r['rms'] = np.sqrt(sq / k); r['sat'] /= k; return r

    def measure(w, vx=0, vy=0, wz=0, cycles=6, settle=2.0):
        """steady-state speed in the body frame over whole gait cycles"""
        w.go(settle, vx, vy, wz); d = w.s.d; T = round(cycles * w.g.period / SERVO_DT) * SERVO_DT
        travel, turned, last, y0 = np.zeros(2), 0.0, d.qpos[:2].copy(), w.yaw(); steps = []
        total = None
        for _ in range(round(T / SERVO_DT)):
            r = w.go(SERVO_DT, vx, vy, wz); a = w.yaw(); m = y0 + math.remainder(a - y0, 2 * math.pi) / 2; dp = d.qpos[:2] - last
            travel += [math.cos(m) * dp[0] + math.sin(m) * dp[1], -math.sin(m) * dp[0] + math.cos(m) * dp[1]]
            turned += math.remainder(a - y0, 2 * math.pi); last, y0 = d.qpos[:2].copy(), a; steps.append(r)
        out = dict(v=np.array([*travel, turned]) / T, tilt=max(r['tilt'] for r in steps), bad=set().union(*(r['bad'] for r in steps)),
                   loaded=np.max([r['loaded'] for r in steps], 0), sat=np.mean([r['sat'] for r in steps], 0), rms=np.sqrt(np.mean([r['rms'] ** 2 for r in steps], 0)),
                   bob=max(r['zmax'] for r in steps) - min(r['zmin'] for r in steps), height=np.mean([r['zmin'] for r in steps]))
        return out


def reachable(**k):
    """the largest command each way that keeps every target inside the joint limits, over a full cycle"""
    best = {}
    for name, axis, step in (('vy', 1, .005), ('vx', 0, .005), ('wz', 2, .05)):
        v = 0.0
        while v < 10:
            g = TripodGait(**k); g.v[axis] = v + step; g.stepping = 1
            try:
                for i in range(100): g.phase = i / 100; [leg_ik(l, *g.foot(l)) for l in LEGS]
            except Unreachable: break
            v += step
        best[name] = round(v, 3)
    return best


def trial(period, command, cycles):
    try: return Walker(period=period).measure(*command, cycles=cycles)
    except Unreachable: return None


def main():
    with ProcessPoolExecutor(4) as pool: return checks(pool)


def checks(pool):
    moves = [('forward', (0, .08, 0)), ('backward', (0, -.08, 0)), ('right', (.08, 0, 0)), ('turn left', (0, 0, .8)), ('curve', (.03, .06, -.4))]
    moves = [(name, c, pool.submit(trial, 0.8, c, 6)) for name, c in moves]
    speeds = [(period, v, pool.submit(trial, period, (0, v, 0), 5)) for period in (0.8, 0.6, 0.5, 0.4) for v in (.08, .12, .16, .20)]

    # IK against the MuJoCo model's own kinematics
    s = Sim(); rng = np.random.default_rng(1); err = n = 0
    for _ in range(4000):
        leg = LEGS[rng.integers(6)]; q = np.radians([rng.uniform(-30, 30), rng.uniform(-60, 80), rng.uniform(-60, 80)])
        if q[1] + q[2] < math.radians(-60): continue
        s.d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]; s.d.qpos[7:] = 0; i = LEGS.index(leg) * 3; s.d.qpos[7 + i:10 + i] = q; mujoco.mj_kinematics(s.m, s.d)
        p = s.d.geom(f'foot_{leg}').xpos
        if math.hypot(p[0] - HIPS[leg][0], p[1] - HIPS[leg][1]) < 0.03 or (p[:2] - HIPS[leg][:2]) @ [math.cos(HIPS[leg][2] + q[0]), math.sin(HIPS[leg][2] + q[0])] < 0.03: continue  # foot tucked under the coxa
        err = max(err, np.abs(np.array(leg_ik(leg, *p)) - q).max()); n += 1
    check(err < 1e-5, f'IK recovers the joint angles of {n} random leg poses (worst {err:.1e} rad)')
    print('      kinematic limits at the default gait:', reachable())

    for name, c, job in moves:
        r = job.result(); want = np.array(c); scale = np.array([.08, .08, .8]); e = np.abs((r['v'] - want) / scale).max()
        ok = e < 0.15 and r['tilt'] < 5 and not r['bad'] and r['loaded'].max() < 0.9 and r['sat'].max() < 0.1
        check(ok, f'{name:9s} wanted {want}, got {np.round(r["v"], 3)}, tilt {r["tilt"]:.1f} deg, bob {1e3 * r["bob"]:.1f} mm {sorted(r["bad"])[:2] or ""}')
        print(f'      rms {pct(r["rms"])} | peak on the floor {pct(r["loaded"])} | time at stall {pct(r["sat"])}')

    w = Walker(); w.go(3, 0, .08); w.go(1.5); p = w.s.d.qpos[:2].copy(); w.go(1); moved = np.linalg.norm(w.s.d.qpos[:2] - p)
    check(moved < 1e-3 and len(w.s.contacts()[0]) == 6, f'stops with all six feet down (creep {1e3 * moved:.2f} mm in 1 s)')

    print('\nForward speed limit (worst joint. rms: share of stall torque; at stall: share of time)\nperiod  wanted   got      tilt   rms   at stall')
    for period, v, job in speeds:
        r = job.result()
        if r is None: print(f'{period:.1f} s   {v:.2f}     stride too long')
        else: print(f'{period:.1f} s   {v:.2f}     {r["v"][1]:.3f}   {r["tilt"]:4.1f}   {100 * r["rms"].max():3.0f}%   {100 * r["sat"].max():3.0f}%{"   touches " + str(sorted(r["bad"])[0]) if r["bad"] else ""}')
    print('\nAll checks passed' if not check.bad else f'\n{check.bad} check(s) FAILED'); return check.bad


def view(cmd):
    import mujoco.viewer
    from stand import Closed
    w = Walker()
    with mujoco.viewer.launch_passive(w.s.m, w.s.d, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, 0.04], 0.75, 215, -28
        sync = realtime(w.s, v)
        def draw(): v.cam.lookat[:2] += 0.002 * (w.s.d.qpos[:2] - v.cam.lookat[:2]); sync()     # the camera trails the robot
        try:
            while True:
                for t, *c in ([(1, *cmd)] if cmd else TOUR): w.go(t, *c, frame=draw)
        except Closed: pass


def gif(path, cmd):
    from PIL import Image
    w = Walker(); r = mujoco.Renderer(w.s.m, 300, 480); cam = mujoco.MjvCamera(); cam.lookat[:] = [0, 0, .04]; cam.distance, cam.azimuth, cam.elevation = .7, 215, -28
    opt = mujoco.MjvOption(); opt.geomgroup[3] = 0; im, last = [], [w.s.d.time]
    def frame():
        if w.s.d.time - last[0] < 0.08: return
        last[0] = w.s.d.time; cam.lookat[:2] = w.s.d.qpos[:2]; r.update_scene(w.s.d, cam, opt); im.append(Image.fromarray(r.render()).quantize(64))
    for t, *c in ([(5, *cmd)] if cmd else [(4, 0, .08, 0), (3, .08, 0, 0), (3, 0, 0, .8), (1, 0, 0, 0)]): w.go(t, *c, frame=frame)
    im[0].save(path, save_all=True, append_images=im[1:], duration=80, loop=0)


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--view', action='store_true'); p.add_argument('--gif')
    for k in ('vx', 'vy', 'wz'): p.add_argument('--' + k, type=float, default=0.0)
    a = p.parse_args(); cmd = (a.vx, a.vy, a.wz) if any((a.vx, a.vy, a.wz)) else None
    if a.view: view(cmd)
    elif a.gif: gif(a.gif, cmd)
    else: sys.exit(main())
