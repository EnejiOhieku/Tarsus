"""The obstacle stop: what counts as ground and what stands in the way. Pictures are drawn by following each ray, so all of this is calculated, not measured."""
import functools, math, random
import numpy as np, pytest
from tarsus_core import C, ffi

UNIT, FAR, AT = 9, 2.3, .30                     # mm per pixel step; m the sensor sees; m from the sensor to the thing in the way
LENS = np.array([0, .0546, .0072])              # right, forward, up from the middle of the robot


@functools.lru_cache(None)
def _seen(solid, height, front_up, right_down, n):
    """how far each ray goes, and the height above the floor where it ends. Only the columns the stop looks at"""
    u = ((np.arange(n) + .5 - n / 2) / (n / 2)).astype(np.float32); X, Y = np.meshgrid(u[n // 5:n - n // 5] * math.tan(math.radians(35)), u * math.tan(math.radians(30))); t = np.arange(.02, FAR, .004, np.float32)
    a, b = math.radians(front_up), math.radians(right_down); across = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]]); up = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    ray = np.stack([X, np.ones_like(X), -Y], -1) @ (up @ across).T; x, y, z = (ray[..., i, None] * t + o for i, o in enumerate(up @ across @ LENS + [0, -LENS[1], height])); hit = solid(x, y, z); first = hit.argmax(2)
    far, low = np.full((n, n), 9.), np.zeros((n, n)); far[:, n // 5:n - n // 5] = np.where(hit.any(2), t[first], 9.); low[:, n // 5:n - n // 5] = np.take_along_axis(z, first[..., None], 2)[..., 0]; return far, low


def picture(solid, height=.066, front_up=0., right_down=0., n=100, noise=0., blind=0., floor_seen=True):
    """solid(x, y, z) says where something is; y = 0 is at the sensor, z = 0 the floor"""
    far, z = _seen(solid, height, front_up, right_down, n); far = far * (1 + np.random.default_rng(1).normal(0, noise, far.shape)) if noise else far
    px = np.where(far < 254 * UNIT / 1000, np.clip(np.round(far * 1000 / UNIT), 1, 254), 255); px[far < blind] = 0
    if not floor_seen: px[z < .012] = 0
    return px.astype(np.uint8)


def config(**k):
    """as the vision firmware starts with, or with changes"""
    c, b, t = ffi.new('struct tc_vision_config *'), ffi.new('struct tc_vision_config *'), ffi.new('struct tc_param_table *'); C.tc_vision_config_init(t, c, b); return ffi.new('struct tc_obstacle_config *', {**{a: getattr(c.obstacle, a) for a, _ in ffi.typeof(c.obstacle).fields}, **k})


def look(px, height=.066, front_up=0., right_down=0., known=True, c=None):
    keep = ffi.new('uint8_t[]', px.tobytes()); f = ffi.new('struct tc_a010_frame *', dict(pixels=keep, rows=px.shape[0], cols=px.shape[1]))
    return C.tc_obstacle_find(c or config(), f, UNIT, ffi.new('struct tc_posture *', dict(known=known, rx=math.radians(front_up), ry=math.radians(right_down), height=height)))


def old(px, c):
    keep = ffi.new('uint8_t[]', px.tobytes()); return C.tc_obstacle_nearest(c, ffi.new('struct tc_a010_frame *', dict(pixels=keep, rows=px.shape[0], cols=px.shape[1])), UNIT)


def away(o): return o.mm / 1000 if o.seen else math.inf
def find(*a, **k): return away(look(*a, **k))


def floor(x, y, z): return z < 0
def box(near, low, high, half=9., deep=9.): return lambda x, y, z: (z < 0) | ((y > near) & (y < near + deep) & (z > low) & (z < high) & (abs(x) < half))
def ramp(deg, foot=.15): return lambda x, y, z: z < np.maximum(0, (y - foot) * math.tan(math.radians(deg)))
def stairs(high, deep, foot=.15): return lambda x, y, z: z < high * np.clip(np.floor((y - foot) / deep) + 1, 0, 9)
def pipe(thick, near): return lambda x, y, z: (z < 0) | (np.hypot(y - near - thick / 2, z - thick / 2) < thick / 2)


FREE = dict(floor=floor, edge_20=box(AT, 0, .020), edge_35=box(AT, 0, .035), pipe_35=pipe(.035, AT), stairs_25=stairs(.025, .18), stairs_35=stairs(.035, .18), **{f'ramp_{d}': ramp(d) for d in (4, 8, 12, 15)}, down_10=lambda x, y, z: z < -np.maximum(0, y - .15) * math.tan(math.radians(10)), above_250=box(AT, .25, .27, deep=.02))
BLOCKED = dict(wall=box(AT, 0, .5), edge_50=box(AT, 0, .050), edge_80=box(AT, 0, .080), pipe_60=pipe(.060, AT), post=box(AT, 0, .4, half=.005, deep=.01), stairs_60=stairs(.060, .18, AT), shoe=box(AT, 0, .08, half=.05), **{f'bar_{h}': box(AT, h / 1000, h / 1000 + .016, deep=.016) for h in (60, 80, 100, 130, 170)})


@pytest.mark.parametrize('height', [.05, .066, .095])
@pytest.mark.parametrize('name', FREE)
def test_walks_on(name, height): assert find(picture(FREE[name], height), height) > .6


@pytest.mark.parametrize('height', [.05, .066, .095])
@pytest.mark.parametrize('name', BLOCKED)
def test_stops(name, height): assert find(picture(BLOCKED[name], height), height) == pytest.approx(AT, abs=.02)


def test_steep_ground_is_an_obstacle():
    assert find(picture(ramp(30, .2))) < .40 and find(picture(ramp(40, .2))) < .32


def test_it_follows_the_ground_from_where_it_stands():
    """on a ramp of 12 degrees: the floor under the robot is the ramp, and so is its tilt"""
    up = lambda x, y, z: z < (y + LENS[1]) * math.tan(math.radians(12)); wall = lambda x, y, z: up(x, y, z) | (y > AT); height = .066 / math.cos(math.radians(12))
    assert find(picture(up, height, 12), height, 12) > 1.3 and find(picture(wall, height, 12), height, 12) == pytest.approx(AT, abs=.03)


def test_it_follows_the_ground_as_far_as_the_stop_can_be_set():
    assert find(picture(ramp(12, .8))) > 1.5 and find(picture(box(1.3, 0, .10))) == pytest.approx(1.3, abs=.03) and find(picture(stairs(.03, .25))) > 1.5


WRONG = dict(front_up=dict(tell=dict(front_up=3)), front_down=dict(tell=dict(front_up=-3)), right_down=dict(tell=dict(right_down=4)), too_high=dict(off=.015), too_low=dict(off=-.015), noise=dict(noise=.03), no_floor=dict(floor_seen=False), blind=dict(blind=.2))


@pytest.mark.parametrize('wrong', WRONG)
@pytest.mark.parametrize('name', ['wall', 'edge_50', 'pipe_60', 'post', 'bar_60', 'bar_130', 'shoe'])
@pytest.mark.parametrize('height', [.066, .095])
def test_it_still_stops_when_something_is_wrong(name, wrong, height):
    w = dict(WRONG[wrong]); tell, off = w.pop('tell', {}), w.pop('off', 0); assert find(picture(BLOCKED[name], height, **w), height + off, **tell) == pytest.approx(AT, abs=.04)


@pytest.mark.parametrize('wrong', ['front_down', 'right_down', 'too_low', 'noise', 'no_floor', 'blind'])
@pytest.mark.parametrize('name', ['floor', 'ramp_8', 'ramp_12', 'stairs_25'])
def test_it_still_walks_on_when_something_is_wrong(name, wrong):
    w = dict(WRONG[wrong]); tell, off = w.pop('tell', {}), w.pop('off', 0); assert find(picture(FREE[name], **w), .066 + off, **tell) > .5


@pytest.mark.parametrize('n', [50, 25])
def test_fewer_pixels(n):
    for name in ('floor', 'ramp_8', 'ramp_12', 'stairs_25', 'edge_20'): assert find(picture(FREE[name], n=n)) > .5, name
    for name in ('wall', 'edge_80', 'bar_100', 'shoe'): assert find(picture(BLOCKED[name], n=n)) == pytest.approx(AT, abs=.03), name


def test_clear_only_when_the_ground_is_seen_right_across():
    """the robot may then walk on after something went away. Not when it may just be too near to see"""
    for name, solid in FREE.items():
        for h in (.066, .095): o = look(picture(solid, h), h); assert o.clear or away(o) > .6, (name, h)          # or something far away is seen, which tells as much
    for name, solid in BLOCKED.items(): assert not look(picture(solid)).clear, name
    near = box(.12, 0, .4, half=.03, deep=.05); wide = box(.12, 0, .4); gone = np.full((100, 100), 255, np.uint8)
    for px in (picture(near, blind=.2), picture(wide, blind=.2), gone, gone * 0, picture(lambda x, y, z: z < np.where(y < .15, 0, -.5))): o = look(px); assert not o.seen and not o.clear
    assert not old(picture(floor), config()).clear and not look(picture(floor), known=False).clear


def test_own_legs_are_left_out():
    px = picture(floor); px[30:50, 25:37] = 9; assert find(px) > .6
    px = picture(floor); px[30:50, 45:55] = 9; assert find(px) == pytest.approx(.081)


def test_the_old_rule_when_unsure():
    """nothing known about the posture, nonsense about it, or switched off"""
    c = config()
    for px in (picture(ramp(12)), picture(BLOCKED['wall']), picture(BLOCKED['edge_50'], .095), picture(floor)):
        want = away(old(px, c)); assert find(px, known=False) == want and find(px, c=config(ground=False)) == want
        for bad in (dict(front_up=math.nan), dict(right_down=math.nan), dict(front_up=60), dict(right_down=-60), dict(height=math.nan), dict(height=math.inf), dict(height=.5), dict(height=-.1)): assert find(px, **bad) == want, bad
    assert away(old(picture(ramp(12)), c)) < .35 and away(old(picture(BLOCKED['edge_50'], .095), c)) > .35           # what the new rule is for


def nearest(px): return old(np.array(px, np.uint8).reshape(100, 100), config()).mm if old(np.array(px, np.uint8).reshape(100, 100), config()).seen else None


def test_the_old_rule():
    px = [200] * 10000; assert nearest(px) == pytest.approx(1800, abs=70) and nearest([0] * 10000) is None and nearest([255] * 10000) is None
    for k in range(11): px[40 * 100 + 40 + k] = 30
    assert nearest(px) > 1700                       # too few pixels: noise
    px[40 * 100 + 52] = 31; assert 200 < nearest(px) <= 270
    assert nearest([200] * 7000 + [20] * 3000) > 1700                   # the floor, below the region
    leg, box = np.full((2, 100, 100), 255); leg[30:50, 25:37] = 9; box[30:50, 45:55] = 9; assert nearest(leg) is None and nearest(box) == 81


def test_random_pictures_and_shapes():
    rng = random.Random(4)
    for k in range(300):
        rows, cols = rng.choice([(100, 100), (50, 50), (25, 25), (1, 1), (255, 39), (39, 255), (3, 200), (1, 255), (200, 50)]); px = np.frombuffer(rng.randbytes(rows * cols), np.uint8).reshape(rows, cols); a = sorted(rng.sample(range(0, 101), 4))
        c = config(top=a[0], bottom=a[2], left=rng.choice([0, a[1]]), right=rng.choice([100, a[3]]), min_pixels=rng.randint(1, 200), step=rng.uniform(.02, .04), slope=rng.uniform(.05, .3))
        o = look(px, rng.uniform(0, .2), rng.uniform(-45, 45), rng.uniform(-45, 45), c=c); assert o.mm <= 2286 and not (o.seen and o.clear) and o.seen == (o.mm > 0)


def test_the_settings():
    """step and slope can only be made stricter"""
    px = picture(box(AT, 0, .035)); assert find(px) > .6 and find(px, c=config(step=.025)) == pytest.approx(AT, abs=.02); assert find(picture(ramp(12)), c=config(slope=math.radians(5))) < .5
