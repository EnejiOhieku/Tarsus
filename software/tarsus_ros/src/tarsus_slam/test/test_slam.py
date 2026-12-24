import importlib.machinery, importlib.util, math, pathlib
import numpy as np, pytest


def load(name):
    f = str(pathlib.Path(__file__).resolve().parents[1] / 'scripts' / name); l = importlib.machinery.SourceFileLoader(name, f); m = importlib.util.module_from_spec(importlib.util.spec_from_loader(name, l)); l.exec_module(m); return m
odo, scan = load('odometry'), load('scan')
K = (50 / math.tan(math.radians(35)), 50 / math.tan(math.radians(30)), 49.5, 49.5); HALF = math.radians(35); H = .066


def view(roll=0, pitch=0, wall=1.0, wall_height=1.0):
    """depth image of a floor and a wall across the way, for a tilted robot"""
    v, u = np.mgrid[:100, :100]; ray = np.stack([np.ones((100, 100)), -(u - K[2]) / K[0], -(v - K[3]) / K[1]], -1)
    a, b, c, d = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch); R = np.array([[c, d * b, d * a], [0, a, -b], [-d, c * b, c * a]]); o = R @ scan.LENS + [-scan.LENS[0], 0, H]; w = ray @ R.T
    with np.errstate(divide='ignore', invalid='ignore'): floor = np.where(w[..., 2] < 0, -o[2] / w[..., 2], np.inf); hit = (wall - o[0]) / w[..., 0]
    hit = np.where(o[2] + hit * w[..., 2] < wall_height, hit, np.inf); z = np.minimum(floor, hit); return np.where(z < 2.28, z, np.nan).astype(np.float32)


def run(z, roll=0, pitch=0): return scan.make_scan(z, K, roll, pitch, H, .04, .20, 2.0, HALF)


@pytest.mark.parametrize('roll,pitch', [(0, 0), (.1, 0), (0, .1), (0, -.1), (-.08, .08)])
def test_wall_stays_a_straight_wall_when_the_robot_leans(roll, pitch):
    r = run(view(roll, pitch), roll, pitch); a = np.linspace(-HALF, HALF, scan.RAYS); assert np.isfinite(r).sum() > 80 and np.nanmax(np.abs(r * np.cos(a) - 1.0)) < .02


def test_floor_is_not_a_wall():
    for pitch in (0, .15): r = run(view(0, pitch, wall=9), 0, pitch); assert np.isnan(r).all()


def test_a_low_step_is_not_a_wall(): r = run(view(wall_height=.03)); assert np.isnan(r).all()


def test_own_legs_and_dark_columns():
    z = view(); z[20:60, 5:30] = .08; r = run(z); a = np.linspace(-HALF, HALF, scan.RAYS); assert np.nanmin(r * np.cos(a)) > .95
    z = view(); z[:, 40:60] = np.nan; r = run(z); assert np.isnan(r[41:48]).all() and np.isfinite(r[:30]).all()


def test_left_is_left():
    z = view(wall=9); z[30:49, 5:20] = .5; r = run(z); assert (r[70:] < .9).any() and not (r[:40] < .9).any()         # image left is the positive angle


def test_track_a_square_with_gyro_drift():
    t = odo.Track(); now = 0.0; bias = .01
    def go(seconds, v, w=0.0):
        nonlocal now
        t.v = (v, 0.0, w)
        for _ in range(round(seconds * 50)): now += .02; t.gyro(now, w + bias)
    go(15, 0); assert t.bias == pytest.approx(bias, rel=.05) and t.yaw == 0
    for _ in range(4): go(5, .1); go(math.pi / 2 / .5, 0.0, .5)
    assert math.hypot(t.x, t.y) < .02 and abs(t.yaw) < .03
    x = t.x; t.v = (.1, 0., 0.); t.gyro(now + 10, 0); assert t.x == x                                                # a gap in the messages is not walked


def test_quaternion():
    x, y, z, w = odo.quaternion(.1, .2, .3); assert math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) == pytest.approx(.3) and math.asin(2 * (w * y - z * x)) == pytest.approx(.2) and math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) == pytest.approx(.1)
    assert odo.multiply(odo.quaternion(0, 0, .5), odo.quaternion(0, 0, .25)) == pytest.approx(odo.quaternion(0, 0, .75))


@pytest.mark.parametrize('wall', [.5, 1.0, 1.8, 1.93, 2.0, 2.1])
def test_noise_does_not_pull_walls_closer(wall):
    rng = np.random.default_rng(1); a = np.linspace(-HALF, HALF, scan.RAYS); e = []
    for _ in range(20): z = view(wall=wall); z = z * (1 + rng.normal(0, .015, z.shape)).astype(np.float32); r = run(np.where(z < 2.28, z, np.nan)); hit = r < 2.0; e.extend((r * np.cos(a) - wall)[hit])
    assert len(e) < 100 or abs(np.mean(e)) < .015                           # a few rays may show a wall at the edge of the range, but not one that seems nearer
