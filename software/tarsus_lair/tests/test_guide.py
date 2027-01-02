"""Map, planning and seeing, without a robot"""
import math, threading, time
from types import SimpleNamespace as N
import numpy as np, pytest
import guide, places, sight
from places import FOV, LENS, Map, Track, leaned

H = .066
def look(at, walls, roll=0., pitch=0., hole=None):
    """the A010's bytes for upright boards ((x0, y0), (x1, y1)) 20 cm high on level floor, seen from at"""
    v, u = np.mgrid[:100, :100]; ray = np.stack([np.ones((100, 100)), -(u - 49.5) / 50 * math.tan(FOV[0] / 2), -(v - 49.5) / 50 * math.tan(FOV[1] / 2)], -1) @ leaned(roll, pitch).T; o = leaned(roll, pitch) @ LENS + [0, 0, H]; c, q = math.cos(at[2]), math.sin(at[2])
    d = np.stack([c * ray[..., 0] - q * ray[..., 1], q * ray[..., 0] + c * ray[..., 1], ray[..., 2]], -1); o = np.array([at[0] + c * o[0] - q * o[1], at[1] + q * o[0] + c * o[1], o[2]])
    with np.errstate(all='ignore'):
        z = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
        if hole is not None: z = np.where(o[0] + z * d[..., 0] > hole, (-.3 - o[2]) / d[..., 2], z)
        for a, b in walls:
            e = np.subtract(b, a); k = d[..., 0] * e[1] - d[..., 1] * e[0]; w = np.subtract(a, o[:2]); t = (w[0] * e[1] - w[1] * e[0]) / k; l = (w[0] * d[..., 1] - w[1] * d[..., 0]) / k; top = o[2] + t * d[..., 2]; z = np.where((t > 0) & (l >= 0) & (l <= 1) & (top < .2) & (top > 0), np.minimum(z, t), z)
    return np.clip(np.nan_to_num(z * 1000 / 9, posinf=255), 1, 255).round().astype(np.uint8).tobytes()


BOX = [((-1, -1.2), (2, -1.2)), ((2, -1.2), (2, 1.2)), ((2, 1.2), (-1, 1.2)), ((-1, 1.2), (-1, -1.2)), ((1, -1.2), (1, .3))]       # a room with a partition
def seen(m, at, track=None, times=3, **k):
    for _ in range(times): m.see(places.points(100, 100, look(at, k.get('walls', BOX), hole=k.get('hole')), 9, 0, 0, H), track or at)
def room():
    m = Map()
    for x, y in ((0, 0), (.6, .7), (1.5, .7), (1.5, -.5)):
        for k in range(12): seen(m, (x, y, places.wrap(k * math.pi / 6)), times=1)
    return m


@pytest.mark.parametrize('roll,pitch', [(0, 0), (.1, 0), (0, .12), (-.08, -.08)])
def test_floor_stays_floor_when_leaning(roll, pitch):
    p = places.points(100, 100, look((0, 0, 0), [((1, -3), (1, 3))], roll, pitch), 9, roll, pitch, H); near, far = Map.rays(p); a = np.linspace(-places.HALF, places.HALF, places.RAYS); assert np.isfinite(near).sum() > 75 and np.nanmax(abs(near * np.cos(a) - 1)) < .03
    p = places.points(100, 100, look((0, 0, 0), [], roll, pitch), 9, roll, pitch, H); near, far = Map.rays(p); assert np.isnan(near).all()

def test_left_is_left(): near, _ = Map.rays(places.points(100, 100, look((0, 0, 0), [((.8, .2), (.8, .6))]), 9, 0, 0, H)); assert np.isfinite(near[60:]).any() and np.isnan(near[:50]).all()

def test_notices_that_its_feet_slip():
    """the legs walk for 5 s at 12 cm/s against something too low to see, and the robot stays where it is"""
    m = room(); at = (.2, .3, .4); seen(m, at)
    for k in range(25): d = .024 * (k + 1); seen(m, at, track=(at[0] + d * math.cos(at[2]), at[1] + d * math.sin(at[2]), at[2]), times=1)
    x, y, a = m.pose((at[0] + d * math.cos(at[2]), at[1] + d * math.sin(at[2]), at[2])); print(x, y, a); assert math.hypot(x - at[0], y - at[1]) < .12 and abs(a - at[2]) < .03


def test_the_border_of_the_view_does_not_hold_it_back():
    """with its lean known only to 2 degrees, the floor at the far end of the view seems to rise, always equally far ahead, as if the robot stood still"""
    m = Map(); see = lambda at: m.see(places.points(100, 100, look(at, [], pitch=.03), 9, 0, 0, H), at); [see((0, 0, 0)) for _ in range(12)]
    for k in range(100): at = (.012 * k, 0, 0); see(at); assert math.dist(m.pose(at)[:2], at[:2]) < .03, k


def test_something_coming_in_from_the_side_does_not_move_it():
    m = Map(); walls = [((.5, 1.2), (1.5, 1.2))]; seen(m, (0, 0, 0), walls=walls, times=12)
    for k in range(120): at = (0, 0, .025 * k); seen(m, at, walls=walls, times=1); x, y, a = m.pose(at); assert math.hypot(x, y) < .03 and abs(a - at[2]) < .03, k


def test_a_hole_is_a_wall():
    m = Map(); seen(m, (0, 0, 0), walls=[], hole=.31, times=5); i, j = m.cell(.31, 0); assert m.wall[i - 1:i + 2, j].any() and not m.wall[i + 3:, j].any()
    m = Map(); seen(m, (0, 0, 0), walls=[], hole=.8, times=5); assert m.unseen([(.6, 0), (.75, 0), (.95, 0)], (.65, 0, 0)) == (.95, 0) and m.unseen([(.5, 0)], (.2, 0, 0)) is None

def test_path_goes_around():
    m = room(); p = m.path((.4, -.6, 0), 1.6, -.6); assert p and max(y for x, y in p if .9 < x < 1.1) > .3 and not m.blocked(p); assert m.path((.4, -.6, 0), 3.5, 0) is None
    d = [math.hypot(x - 1, max(0, y - .3)) for x, y in p]; assert min(d) >= places.BODY - .06

def test_matching_corrects_the_position():
    m = room(); true = (0, 0, 0); wrong = (.05, -.04, .04)
    for k in range(40): a = math.sin(k / 6); seen(m, (0, 0, a), (wrong[0], wrong[1], a + wrong[2]), times=1)
    x, y, a = m.pose((wrong[0], wrong[1], wrong[2])); assert math.hypot(x, y) < .03 and abs(a) < .02

def test_edges_lead_to_the_unknown():
    m = Map(); [seen(m, (0, 0, k * .5), times=2) for k in range(13)]; e = m.edges((0, 0, 0)); assert e and all(m.sure[m.cell(*p[-1])] < 0 for *_, p in e)
    assert not [q for q in room().edges((0, 0, 0)) if abs(q[1]) > 2.1 or abs(q[2]) > 1.3]

def test_track_and_drift():
    t = Track(); now = 0.
    def go(sec, v, w=0.):
        nonlocal now; t.v = (v, 0., w)
        for _ in range(round(sec * 50)): now += .02; t.gyro(now, w + .01)
    go(15, 0)
    for _ in range(4): go(5, .1); go(math.pi, 0., .5)
    assert math.hypot(t.x, t.y) < .02 and abs(t.yaw) < .03; x = t.x; t.v = (.1, 0, 0); t.gyro(now + 9, 0); assert t.x == x

def test_counts_turns_the_robot_does_not_report():
    """its feet move before it reports a speed and after, and it can slide while it stands"""
    t = Track(); h = now = 0.
    def go(sec, told, real):
        nonlocal now, h; t.v = (0., 0., told)
        for _ in range(round(sec * 50)): now += .02; h += real * .02; t.gyro(now, real, places.wrap(h))
    go(3, 0., 0.)
    for _ in range(10): go(.1, 0., .8); go(1, .8, .8); go(.1, 0., .8); go(.3, 0., .02); go(2, 0., 0.)
    assert abs(places.wrap(t.yaw - h)) < .02 and abs(t.bias) < .001


def test_steer(): f, l, t = places.steer([(0, 0), (.1, 0), (.5, 0)], (0, 0, 0)); assert f == pytest.approx(.1) and t == 0; f, _, t = places.steer([(0, 0), (0, .3)], (0, 0, 0)); assert f == 0 and t > .5


# seeing
def test_places_in_the_picture():
    for roll, pitch in ((0, 0), (.1, -.05)):
        p = np.array([[1., .3, 0.], [.6, -.2, 0.]]); u, v, z = sight.shares(p, roll, pitch, H); assert [sight.floor_at(a, b, roll, pitch, H) for a, b in zip(u, v)] == [pytest.approx(q[:2], abs=1e-6) for q in p]
    assert sight.floor_at(.5, .3, 0, 0, H) is None
    x, y, how = sight.place((.4, .4, .6, .99), None, 0, 0, H); assert how == 'direction' and x > .99 and abs(y) < 1e-6

def test_words(): assert [sight.known(w) for w in ('the Couch', 'chairs', 'a football', 'people', 'unicorn')] == ['sofa', 'chair', 'ball', 'person', None]

@pytest.fixture(scope='module')
def ball():
    """the simulated parlour's ball, as the robot's camera shows it"""
    from core import Eyes, SimRobot
    s = SimRobot('parlour'); s.run(.2); import mujoco; a = math.radians(45); q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, np.array([0, 0, 1.]), a); s.d.qpos[3:7] = q; s.d.qpos[2] = .08; mujoco.mj_forward(s.m, s.d); return Eyes(s).jpeg()

def test_recognises_the_ball(ball):
    pytest.importorskip('onnxruntime'); r = [d for d in sight.Detector().see(ball) if d[0] == 'ball']; assert r and .3 < (r[0][2][0] + r[0][2][2]) / 2 < .7 and r[0][2][2] - r[0][2][0] < .4


def test_kivy_unpacks_the_same_picture(ball): a, b = sight.pixels(ball), sight.kivy_pixels(ball); assert a.shape == b.shape == (480, 640, 3) and abs(a.astype(int) - b).max() < 6


def test_a_thing_with_two_names():
    g = guide.Guide(lambda: None)
    for name, n in (('orange', 9), ('ball', 4)): [g._remember(name, .5, 1., .2) for _ in range(n)]
    assert [t['name'] for t in g.known()] == ['orange'] and [t['name'] for t in g.known('ball')] == ['ball']; g.close()


# tasks, with a made-up robot that does exactly what it is told
class World:
    def __init__(s, walls, person=None):
        s.at, s.walls, s.person = [0., 0., 0.], walls, person; s.g = guide.Guide(lambda: s); s.stop = threading.Event(); s.t = threading.Thread(target=s.live, daemon=True); s.t.start(); time.sleep(.5)
    def see(s, jpeg):
        if not s.person: return []
        x, y = places.behind(s.at, *s.person); u, v, z = sight.shares(np.array([[x, y, .1]]), 0, 0, H); return [('person', .9, (float(u[0]) - .1, .1, float(u[0]) + .1, 1.))] if z[0] > .1 and 0 < u[0] < 1 else []
    def live(s):
        n = 0
        while not s.stop.wait(.02):
            w = s.g.want or (0., 0., 0.); s.at[2] = places.wrap(s.at[2] + w[2] * .02); s.at[0] += w[0] * math.cos(s.at[2]) * .02; s.at[1] += w[0] * math.sin(s.at[2]) * .02; n += 1
            s.g.status(N(vx=w[0], vy=0., wz=w[2], roll=0., pitch=0., height=H, stop_reason='', emote='', forward_blocked=False, obstacle_distance=math.nan), True); s.g.imu(N(angular_velocity=N(z=w[2])))
            if n % 5 == 0: s.g.depth(100, 100, look(s.at, s.walls + ([((s.person[0], s.person[1] - .1), (s.person[0], s.person[1] + .1)), ((s.person[0] - .1, s.person[1]), (s.person[0] + .1, s.person[1]))] if s.person else []))); s.g.picture(b'')
    def close(s): s.stop.set(); s.t.join(); s.g.close()

def test_go_and_home():
    w = World([((.8, -.3), (.8, .3))]); g = w.g
    try: assert g.wait(g.start('go', 1.4, 0.), 60) == 'Arrived' and math.hypot(w.at[0] - 1.4, w.at[1]) < .25; n = g.start('home'); time.sleep(.5); g.cancel(); assert g.want is None and g.wait(n) == 'Stopped'
    finally: w.close()

def test_follow():
    w = World([], [1.9, .5]); g = w.g
    try:
        g.start('follow'); time.sleep(8); assert 1.2 < math.hypot(w.person[0] - w.at[0], w.person[1] - w.at[1]) < 1.65 and g.doing == 'Following the person'
        w.person = None; time.sleep(3); assert g.doing.startswith('Looking'); t = time.time()
        while g.job and time.time() < t + 15: time.sleep(.1)
        assert g.result == 'It lost the person'
    finally: w.close()

def test_a_gap_in_the_link_only_makes_it_wait():
    w = World([]); g = w.g
    try:
        n = g.start('go', 1.2, 0.); time.sleep(1.5); real = g.status; g.status = lambda *a: None; time.sleep(2.5); assert g.want == (0., 0., 0.) and g.doing.endswith(guide.WAITS); x = w.at[0]; time.sleep(1); assert w.at[0] == x
        g.status = real; time.sleep(.6); assert g.want[0] > 0 and not g.doing.endswith(guide.WAITS); assert g.wait(n, 40) == 'Arrived'
        n = g.start('go', 0., 0.); time.sleep(1); g.status = lambda m, up: real(N(**{**vars(m), 'stop_reason': guide.LOST}), up); time.sleep(1); assert g.want == (0., 0., 0.)          # the robot itself says so
        g.status = lambda m, up: real(N(**{**vars(m), 'stop_reason': 'stopped by the operator'}), up); assert g.wait(n, 2) == 'stopped by the operator'          # and this one is meant
    finally: w.close()

def test_stops_without_senses(monkeypatch):
    monkeypatch.setattr(guide, 'PATIENCE', 1.5); w = World([]); g = w.g
    try: n = g.start('go', 1.5, 0.); time.sleep(.5); assert g.want; w.stop.set(); time.sleep(1.4); assert g.want == (0., 0., 0.); assert 'blind' in (r := g.wait(n, 5)) or 'not connected' in r; assert g.want is None; g.start('explore'); assert g.job is None and g.result
    finally: w.close()
