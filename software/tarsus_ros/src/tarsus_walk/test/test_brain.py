import math, pathlib, sys
import numpy as np, pytest
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
import brain


def cloud(ground, x, y, yaw, body, roll=0., pitch=0.):
    """what the depth sensor sees of ground(x, y), optical frame"""
    u, v = np.meshgrid(np.linspace(-.7, .7, 60), np.linspace(-.577, .577, 60)); ray = np.stack([u.ravel(), v.ravel(), np.ones(3600)], 1); d = np.stack([ray[:, 2], -ray[:, 0], -ray[:, 1]], 1) @ brain.rotation(roll, pitch).T
    c, s = math.cos(yaw), math.sin(yaw); lens = brain.rotation(roll, pitch) @ brain.LENS; t = np.geomspace(.08, 2.2, 300); bx, by = lens[0] + d[:, :1] * t, lens[1] + d[:, 1:2] * t; z = body + lens[2] + d[:, 2:] * t
    below = z < ground(x + c * bx - s * by, y + s * bx + c * by); hit = below.any(1); return ray[hit] * t[np.argmax(below[hit], 1)][:, None]


def test_map_remembers_a_step_until_it_is_under_the_robot():
    ground = lambda x, y: .02 * (x > .5); m = brain.HeightMap(); x = 0.0
    for _ in range(34): m.add(cloud(ground, x, 0, 0, .066 + 1e-3), 0, 0); [m.move(.1, 0, 0, .02) for _ in range(7)]; x += .014
    a = m.around(.066).reshape(len(brain.AHEAD), -1)[:, len(brain.SIDE) // 2]; at = x + brain.AHEAD; known = a != 0
    assert abs(a[at < .44]).max() < .006 and a[(at > .56) & known] == pytest.approx(.02, abs=.007) and (at[known] > .56).sum() > 4 and brain.AHEAD[known].min() < 0


@pytest.mark.parametrize('roll,pitch', [(.12, 0), (0, .12), (-.08, -.1)])
def test_leaning_does_not_bend_the_ground(roll, pitch):
    m = brain.HeightMap(); m.add(cloud(lambda x, y: 0 * x, 0, 0, 0, .07, roll, pitch), roll, pitch); a = m.around(.07); assert (a != 0).sum() > 40 and abs(a).max() < .008


def test_turning_keeps_things_in_place():
    """a bump ahead on the left is ahead on the right after turning left past it"""
    ground = lambda x, y: .03 * (np.hypot(x - .34, y - .12) < .07); m = brain.HeightMap(); m.add(cloud(ground, 0, 0, 0, .066), 0, 0); a = m.around(.066); assert np.mean(brain.PY[a > .015]) > .05
    [m.move(0, 0, .7, .02) for _ in range(50)]; a = m.around(.066); assert np.mean(brain.PY[a > .015]) < -.05


def test_answers_are_always_settings_the_robot_accepts():
    rng = np.random.default_rng(0)
    for _ in range(2000):
        f = brain.settings(rng.normal(0, 2, 8), int(rng.integers(3)), rng.uniform(-1, 1, 3) * [.2, .2, 1.5]); assert .4 <= f['period'] <= 2 and .119 <= (1 - f['duty']) * f['period'] <= .401 and .5 <= f['duty'] < .95
        assert .05 <= f['height'] <= .1 and .01 <= f['step_height'] <= .035 and abs(f['roll']) < .15 and abs(f['vx']) <= .12 and abs(f['wz']) <= .8 and f['gait'] in (1, 2, 3)
    f = brain.settings(np.ones(8), 0, (0, 0, 0)); assert f['vx'] == f['vy'] == f['wz'] == 0       # it never starts walking by itself


def test_it_turns_back_to_its_heading():
    s = brain.Senses(); s.inputs((.09, 0, 0)); [s.imu(0, 0, [0, 0, .3], [0, 0, 9.8]) for _ in range(40)]; assert s.astray == pytest.approx(-.24, abs=.01) and brain.settings(np.zeros(8), 0, (.09, 0, 0), s.astray)['wz'] == pytest.approx(s.astray)
    s.inputs((.09, 0, .3)); [s.imu(0, 0, [0, 0, .3], [0, 0, 9.8]) for _ in range(40)]; assert s.astray == pytest.approx(-.24, abs=.01); s.inputs((0, 0, 0)); s.imu(0, 0, [0, 0, .3], [0, 0, 9.8]); assert s.astray == 0         # a wanted turn is not astray, and a robot told to stop forgets


def test_the_shipped_network():
    f = pathlib.Path(brain.__file__).with_name('policy.npz'); w = brain.Walker(brain.Policy(f)); rng = np.random.default_rng(1)
    for _ in range(50):
        for _ in range(10): w.senses.imu(*rng.normal(0, .05, 2), rng.normal(0, .2, 3), [0, 0, 9.8]); w.senses.loads(rng.uniform(0, 1, 6))
        w.senses.status(.09, 0, 0, .07); d = w.decide((.09, 0, 0)); assert all(math.isfinite(v) for v in d.values()) and d['vx'] > .03
