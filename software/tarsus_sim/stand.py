#!/usr/bin/env python3
"""Standing tests for the Tarsus MuJoCo model.

python3 stand.py                run every check and print servo load as a share of stall torque
python3 stand.py --view         watch it stand (add --tripod to lift three legs)
python3 stand.py --render DIR   save pictures of the poses
"""
import argparse, json, math, pathlib, sys, time, zipfile
import mujoco, numpy as np

HERE = pathlib.Path(__file__).resolve().parent
LEGS = ['rf', 'rm', 'rr', 'lf', 'lm', 'lr']
SEGMENTS = ['coxa', 'femur', 'tibia']
TRIPOD = ['rf', 'rr', 'lm']     # stays down; the other three lift
MIN_FEMUR_PLUS_TIBIA = math.radians(-60)    # CAD limit, not enforced by the model


def pose(femur, tibia=None, lift=(), lift_by=25):
    """18 joint targets in rad from degrees; the shin stays vertical unless tibia is given"""
    out = []
    for leg in LEGS:
        f = femur + (lift_by if leg in lift else 0); t = -femur if tibia is None else tibia
        out += [0, math.radians(f), math.radians(t)]
        assert out[-1] + out[-2] >= MIN_FEMUR_PLUS_TIBIA - 1e-9, 'foot would hit the coxa'
    return np.array(out)


class Sim:
    def __init__(s, mass_scale=1.0):
        s.m = mujoco.MjModel.from_xml_path(str(HERE / 'tarsus.xml')); s.d = mujoco.MjData(s.m)
        if mass_scale != 1:
            s.m.body_mass *= mass_scale; s.m.body_inertia *= mass_scale; mujoco.mj_setConst(s.m, s.d)
        s.stall = s.m.actuator_forcerange[:, 1]; s.weight = s.m.body_subtreemass[0] * 9.81
        s.foot = [s.m.geom(f'foot_{l}').id for l in LEGS]

    def place(s, q, height):
        mujoco.mj_resetData(s.m, s.d); s.d.qpos[:7] = [0, 0, height, 1, 0, 0, 0]; s.d.qpos[7:] = q; s.d.ctrl[:] = q
        mujoco.mj_forward(s.m, s.d)

    def run(s, seconds, target=None, ramp=0.0, callback=None):
        """returns the peak and the last-0.3 s mean of |servo torque| / stall"""
        start = s.d.ctrl.copy(); n = round(seconds / s.m.opt.timestep); tail = round(0.3 / s.m.opt.timestep)
        peak, mean = np.zeros(s.m.nu), np.zeros(s.m.nu)
        for i in range(n):
            if target is not None:
                k = min(1, i * s.m.opt.timestep / ramp) if ramp else 1; s.d.ctrl[:] = start + k * (target - start)
            mujoco.mj_step(s.m, s.d); load = np.abs(s.d.actuator_force) / s.stall
            peak = np.maximum(peak, load); mean += load / tail if i >= n - tail else 0
            if callback: callback()
        return peak, mean

    def tilt(s): return math.degrees(math.acos(min(1, s.d.body('base_link').xmat[8])))

    def contacts(s):
        """feet on the floor, and any other touching pair"""
        feet, other = set(), set()
        for c in s.d.contact[:s.d.ncon]:
            g = set(map(int, c.geom)); f = g & set(s.foot)
            names = sorted(s.m.body(s.m.geom_bodyid[x]).name for x in g)
            if f and s.m.geom('floor').id in g: feet.add(s.m.geom(next(iter(f))).name[5:])
            else: other.add(tuple(names))
        return feet, other


def by_segment(load): return {seg: float(load[i::3].max()) for i, seg in enumerate(SEGMENTS)}
def pct(load): return '  '.join(f'{k} {100 * v:3.0f}%' for k, v in by_segment(load).items())


def check(ok, text):
    print(('PASS  ' if ok else 'FAIL  ') + text); check.bad += not ok
check.bad = 0


def main():
    s = Sim(); z35 = 0.0981 - 0.055 * math.sin(math.radians(35))

    # 1. zero-pose geometry against the CAD assembly itself
    doc = json.loads(zipfile.ZipFile(HERE.parents[1] / 'cad/spider_assembly.sc').read('document.json'))
    cad = {o['name'].split(':')[0]: np.array(o['transform'], float) for o in doc['occurrences']}
    s.place(np.zeros(18), 0); err = 0
    for a, b in {'fr': 'rf', 'mr': 'rm', 'rr': 'rr', 'fl': 'lf', 'ml': 'lm', 'rl': 'lr'}.items():
        for part in ('coxa', 'femur', 'tibia', 'foot'):
            T, x = cad[f'{a}_{part}'], s.d.body(f'{part}_{b}')
            err = max(err, np.abs(x.xpos * 1e3 - T[3, :3]).max(), np.abs(x.xmat.reshape(3, 3).T - T[:3, :3]).max())
    check(err < 0.01, f'24 leg frames match the CAD assembly (worst {err:.4f} mm)')

    # 2. joint signs
    s.place(np.zeros(18), 0); p0 = s.d.body('tibia_rm').xpos.copy(), s.d.body('foot_rm').xpos.copy()
    q = np.zeros(18); q[4] = 0.3; s.place(q, 0); up = s.d.body('tibia_rm').xpos[2] > p0[0][2]
    q = np.zeros(18); q[5] = 0.3; s.place(q, 0); out = s.d.body('foot_rm').xpos[0] > p0[1][0]
    check(up and out, 'positive femur raises the knee, positive tibia swings the foot outward')

    # 3. no self-contact where the CAD says the legs are clear
    s.place(np.zeros(18), 1); hit = set(); rng = np.random.default_rng(0)
    for _ in range(3000):
        c = rng.uniform(-30, 30, 6); f = rng.uniform(0, 60, 6); t = np.maximum(rng.uniform(-60, 45, 6), -60 - f)
        s.d.qpos[7:] = np.radians(np.stack([c, f, t], 1).ravel()); mujoco.mj_forward(s.m, s.d); hit |= s.contacts()[1]
    check(not hit, f'3000 random poses (coxa +/-30, femur 0..60, tibia -60..45) without self-contact {sorted(hit)[:4] or ""}')

    # 4. drop and stand on six legs
    s.place(pose(35), z35 + 0.005); peak, load = s.run(2.5); feet, other = s.contacts()
    fz = sum(s.d.sensor(f'fsr_{l}').data[0] for l in LEGS)
    check(len(feet) == 6 and not other and s.tilt() < 2, f'stands on six feet after a 5 mm drop, tilt {s.tilt():.2f} deg')
    check(abs(fz / s.weight - 1) < 0.02, f'foot sensors sum to {fz:.2f} N, weight {s.weight:.2f} N')
    sag = 1e3 * (z35 - s.d.qpos[2]); v = np.abs(s.d.qvel).max()
    check(sag < 5 and v < 0.01, f'body sags {sag:.1f} mm and is still (max speed {v:.4f})')
    print(f'      six-leg load      {pct(load)}   (landing peak {pct(peak)})')

    # 5. tripod
    down = [l for l in LEGS if l not in TRIPOD]
    peak, load = s.run(2.5, pose(35, lift=down), 0.3); feet, other = s.contacts()
    check(feet == set(TRIPOD) and not other and s.tilt() < 5, f'stands on a tripod {sorted(feet)}, tilt {s.tilt():.2f} deg')
    check(max(load) < 0.75, f'tripod load below 75% of stall: {pct(load)}')

    # 6. stand up from the belly
    s.place(pose(75, -45), 0.0375); s.run(0.5); peak, load = s.run(2.5, pose(35), 1.0); feet, other = s.contacts()
    check(len(feet) == 6 and not other and abs(s.d.qpos[2] - z35) < 0.006, f'stands up from its belly in 1 s, height {1e3 * s.d.qpos[2]:.0f} mm')
    print(f'      stand-up peak     {pct(peak)}')

    # 7. how load depends on stance and on the assumed mass
    print('\nTripod servo load, share of stall torque\nmass    femur   belly clearance   load')
    for scale in (1.0, 1.2):
        for f in (15, 25, 35, 45):
            s = Sim(scale); z = 0.0981 - 0.055 * math.sin(math.radians(f)); s.place(pose(f), z + 0.001); s.run(0.5)
            _, load = s.run(1.2, pose(f, lift=down), 0.3); ok = s.contacts()[0] == set(TRIPOD) and s.tilt() < 8
            print(f'{s.weight / 9.81 * 1e3:4.0f} g   {f:2d} deg   {1e3 * s.d.qpos[2] - 36.2:4.0f} mm          {pct(load)}{"" if ok else "   FELL"}')
    print('\nAll checks passed' if not check.bad else f'\n{check.bad} check(s) FAILED'); return check.bad


def render(folder):
    from PIL import Image
    s = Sim(); s.m.vis.global_.offwidth, s.m.vis.global_.offheight = 1280, 800; r = mujoco.Renderer(s.m, 800, 1280)
    cam = mujoco.MjvCamera(); cam.lookat[:] = [0, 0, 0.04]; cam.distance, cam.azimuth, cam.elevation = 0.55, 215, -30
    opt = mujoco.MjvOption(); down = [l for l in LEGS if l not in TRIPOD]; folder = pathlib.Path(folder); folder.mkdir(parents=True, exist_ok=True)
    for name, lift, g3 in (('stand', (), 0), ('tripod', down, 0), ('collision', (), 1), ('lid_off', (), 0), ('shell_off', (), 0), ('ov2640', (), 0)):
        s.place(pose(35), 0.07); s.run(1); s.run(1, pose(35, lift=lift), 0.3)
        opt.geomgroup[0] = name not in ('collision', 'shell_off'); opt.geomgroup[1] = name not in ('collision', 'lid_off', 'shell_off')
        s.m.geom('floor').group = 2 + g3; opt.geomgroup[2], opt.geomgroup[3] = 1 - g3, g3
        r.update_scene(s.d, name if name == 'ov2640' else cam, opt); Image.fromarray(r.render()).save(folder / f'{name}.png')


class Closed(Exception): pass


def realtime(s, v, fps=60):
    """step callback that draws at fps and keeps simulated time in step with the clock"""
    t0, last = time.time() - s.d.time, [-1.0]
    def tick():
        if s.d.time - last[0] >= 1 / fps:
            if not v.is_running(): raise Closed
            last[0] = s.d.time; v.sync(); time.sleep(max(0, t0 + s.d.time - time.time()))
    return tick


def view(tripod):
    """stand up, optionally lift each tripod in turn, sit down, repeat until the window is closed"""
    import mujoco.viewer
    s = Sim(); sit, up = pose(75, -45), pose(35); s.place(sit, 0.0375)
    with mujoco.viewer.launch_passive(s.m, s.d, show_left_ui=False, show_right_ui=False) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, 0.04], 0.6, 215, -25
        tick = realtime(s, v)
        try:
            while True:
                s.run(1, callback=tick); s.run(2, up, 1.0, tick)
                for lift in ([l for l in LEGS if l not in TRIPOD], TRIPOD) if tripod else ():
                    s.run(1.2, pose(35, lift=lift), 0.3, tick); s.run(0.8, up, 0.3, tick)
                s.run(1.5, sit, 1.0, tick)
        except Closed: pass


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--view', action='store_true'); p.add_argument('--tripod', action='store_true'); p.add_argument('--render')
    a = p.parse_args()
    if a.view: view(a.tripod)
    elif a.render: render(a.render)
    else: sys.exit(main())
