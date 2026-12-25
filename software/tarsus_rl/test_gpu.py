"""The world for many robots (gpu_env.py) against the one for a single robot. Needs mujoco-warp and torch, but no graphics card."""
import json, math
import numpy as np, pytest
torch = pytest.importorskip('torch'); pytest.importorskip('mujoco_warp')
import gpu_env as G
from env import Env, RAY, brain, terrain


def test_senses_are_those_of_the_robot():
    n = 4; rng = np.random.default_rng(3); many, single = G.Senses(n, torch.device('cpu')), [brain.Senses() for _ in range(n)]; T = lambda a: torch.tensor(np.array(a), dtype=torch.float32)
    H = [terrain.make(k, 1., rng) for k in ('rough', 'steps', 'stones', 'hills')]; pos = np.zeros((n, 3))
    for k in range(25):
        want = rng.uniform(-.1, .1, (n, 3)) * (rng.random((n, 1)) < .9); v = np.stack([rng.uniform(0, .1, n), rng.uniform(-.05, .05, n), rng.uniform(-.5, .5, n)], 1); h = rng.uniform(.05, .09, n); xs = []
        for _ in range(10):
            roll, pitch, gyro, acc, load = rng.uniform(-.1, .1, n), rng.uniform(-.1, .1, n), rng.normal(0, .3, (n, 3)), rng.normal(0, 1, (n, 3)) + [0, 0, 9.8], rng.random((n, 6)); many.v, many.height = T(v), T(h); many.imu(T(roll), T(pitch), T(gyro), T(acc)); many.feet.append(T(load))
            for i, s in enumerate(single): s.status(*v[i], h[i]); s.imu(roll[i], pitch[i], gyro[i], acc[i]); s.loads(load[i]); pos[i] = s.map.x, s.map.y, s.map.yaw
        z = rng.uniform(.1, .8, (n, len(RAY))); z = np.round(z / .009) * .009; good = rng.random(z.shape) < (.9 if k % 7 else .01); cloud = RAY[None] * z[..., None]; many.cloud(T(cloud), torch.tensor(good)); x = many.inputs(T(want)).numpy()
        for i, s in enumerate(single): s.cloud(cloud[i][good[i]]); y = s.inputs(want[i]); assert np.allclose(x[i][:brain.SENSES], y[:brain.SENSES], atol=2e-3), (k, i); d = abs(x[i] - y)[brain.SENSES:]; assert np.mean(d < .1) > .93 and np.median(d) < .03, (k, i, d.max())        # a cell's edge may fall either way in 32 bits
        a, g = rng.normal(0, 1, (n, 8)), rng.integers(0, 3, n); f, gait = G.settings(T(a), torch.tensor(g), T(want), many.astray); many.last = torch.cat([T(a), torch.eye(3)[g]], 1)
        for i, s in enumerate(single):
            e = brain.settings(a[i], g[i], want[i], s.astray); assert f[i].numpy() == pytest.approx([e[q] for q in ('vx', 'vy', 'wz', 'height', 'roll', 'pitch', 'step_height', 'period', 'duty')], abs=1e-3) and gait[i] == e['gait']; s.last = np.concatenate([a[i], np.eye(3)[g[i]]])


def test_ray_cast_sees_the_same_ground():
    e = Env(0, randomise=False); e.reset('steps', 1., seed=5); m = G.Many(2, 'cpu'); m.reset(); m.noise[:] = 0; m.lost[:] = 0; m.blind[:] = 0; e.noise = e.lost = 0
    for i in range(2): m.H[m._where(int(m.piece[i]))] = torch.tensor(np.clip(e.h / terrain.TOP + .5, 0, 1), dtype=torch.float32)
    p, good = m.look(); q = e.look()
    for i in range(2): r = p[i][good[i]].numpy(); assert abs(len(r) - len(q)) < 25 and abs(np.median(r[:, 2]) - np.median(q[:, 2])) < .01


def test_walks_as_well_as_a_single_one():
    """the same fixed settings in both worlds: distance, tilt, shaking and reward must agree. Different physics solver, 32 bits"""
    f = json.loads((G.HERE / 'fixed.json').read_text()); a = torch.tensor([f[:8]]); m = G.Many(28, 'cpu', 1); m.judge = True; m.reset(); a, g = a.repeat(28, 1), torch.full((28,), f[8]); many = []
    m.observe()
    for _ in range(50): x, r, fell, over, _ = m.step(a, g); many.append([r.mean(), m.info['tilt'].mean(), m.info['shake'].mean(), m.info['load'].mean(), m.info['touch'].mean(), m.info['along'].mean()]); assert x.shape == (28, brain.INPUTS) and x.isfinite().all()
    e, one = Env(0), []
    for i, (k, l) in enumerate(G.VALID):
        e.reset(k, l, (.09, 0, 0), 14, 600_000 + i)
        for _ in range(50):
            _, r, fell, _ = e.step(f[:8], f[8]); one.append([r, *(e.info[q] for q in ('tilt', 'shake', 'load', 'touch', 'along'))])
            if fell: break
    A, B = np.mean(many, 0), np.mean(one, 0); print('\n     reward tilt shake load touch along\nmany', A.round(3), '\none ', B.round(3)); assert A == pytest.approx(B, rel=.15, abs=.08)


def test_a_wider_network_starts_with_the_same_answers():
    import train_gpu as t
    f = G.HERE.parent / 'tarsus_ros/src/tarsus_walk/scripts/policy.npz'; small = brain.Policy(f); body = t.network(brain.INPUTS, (256, 128), 11); t.widen(body, small.w); x = np.random.default_rng(0).normal(0, 1, (50, brain.INPUTS)).astype(np.float32)
    assert np.allclose(body(torch.tensor(np.clip((x - small.w['mean']) / small.w['std'], -6, 6))).detach().numpy(), np.stack([small.raw(q) for q in x]), atol=2e-4)
