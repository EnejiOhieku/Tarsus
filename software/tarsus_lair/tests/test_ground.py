"""The map follows the ground: slopes and low steps are floor, edges and holes never are"""
import math
import numpy as np, pytest
import places, shapes
from places import BODY, FOV, LENS, Map, leaned

H = .066; T = np.geomspace(.05, 2.4, 130)
V, U = np.mgrid[:100, :100]; RAY = np.stack([np.ones((100, 100)), -(U - 49.5) / 50 * math.tan(FOV[0] / 2), -(V - 49.5) / 50 * math.tan(FOV[1] / 2)], -1).reshape(-1, 3)
tan = lambda a: math.tan(math.radians(a))

def view(f, at=(0., 0., 0.), roll=0., pitch=0., height=H):
    """points as the robot has them, over ground of the height f(x, y) on the map"""
    R = leaned(roll, pitch); o = R @ LENS + [0, 0, height + float(f(np.array(at[0]), np.array(at[1])))]; d = RAY @ R.T; x, y = o[0] + d[:, :1] * T, o[1] + d[:, 1:2] * T; X, Y = places.ahead(at, x, y)
    gap = o[2] + d[:, 2:] * T - f(X, Y); k = (gap < 0).argmax(1); n = np.arange(len(k)); a, b = gap[n, k - 1], gap[n, k]; z = np.where(k > 0, T[k - 1] + (T[k] - T[k - 1]) * a / np.where(k > 0, a - b, 1.), 9.); return places.points(100, 100, np.clip(z * 1000 / 9, 1, 255).round().astype(np.uint8).tobytes(), 9, roll, pitch, height)

def ramp(degrees, far=.4, top=.25): return lambda x, y: np.clip((x - far) * tan(abs(degrees)), 0, top) * np.sign(degrees)
def edge(far, deep): return lambda x, y: np.where(x > far, -deep, 0.)
def both(f, g): return lambda x, y: f(x, y) + g(x, y)
def wall(x0, high=.2): return lambda x, y: np.where(abs(x - x0) < .02, high, 0.)
mid = slice(30, 60)


@pytest.mark.parametrize('degrees', [6, 10, 14])
def test_a_ramp_up_is_floor(degrees):
    for x in (0., .2, .35): near, clear = Map.rays(view(ramp(degrees), (x, 0, 0))); assert np.isnan(near[mid]).all() and clear[mid].min() > .9, (x, near[mid])
def test_standing_on_a_slope():
    for a in (-13, -8, 8, 13): near, clear = Map.rays(view(lambda x, y: x * tan(a), pitch=-math.radians(a)), 0., -math.radians(a)); assert np.isnan(near).all() and clear[mid].min() > .6, a
    for a in (-10, 10): near, clear = Map.rays(view(lambda x, y: y * tan(a), roll=math.radians(a)), math.radians(a), 0.); assert np.isnan(near).all() and clear[8:-8].min() > .6, a
def test_too_steep_is_a_wall():
    for a in (25, 35, 60): near, _ = Map.rays(view(ramp(a))); assert np.isfinite(near[mid]).all() and .38 < np.nanmin(near[mid]) < .75, (a, near[mid])
def test_something_on_a_slope_is_seen_there():
    near, _ = Map.rays(view(both(ramp(10), wall(.9)))); assert abs(np.nanmedian(near[mid]) - .9) < .05
    p = view(both(ramp(10), wall(.9))); o = shapes.objects(p); assert len(o) == 1 and abs(o[0]['away'] - .88) < .05 and abs(o[0]['height'] - .2) < .05, o; assert shapes.distance(p, 0) == pytest.approx(.88, abs=.05)
    near, _ = Map.rays(view(both(ramp(-10, .2), wall(.55)), (.3, 0, 0), pitch=math.radians(10)), 0., math.radians(10)); assert abs(np.nanmedian(near[mid]) - .25) < .05
def test_low_steps_are_floor_and_high_ones_are_not():
    stairs = lambda h: lambda x, y: np.clip(np.floor((x - .4) / .25) + 1, 0, 5) * h
    for at in (0., .25): near, clear = Map.rays(view(stairs(.03), (at, 0, 0))); assert np.isnan(near[mid]).all() and clear[mid].min() > .4, at
    for x in (.05, .12, .3): near, clear = Map.rays(view(stairs(-.028), (x, 0, 0))); assert np.isnan(near[mid]).all() and clear[mid].min() > .55, (x, clear[mid])
    near, _ = Map.rays(view(stairs(.06))); assert abs(np.nanmedian(near[mid]) - .4) < .05


def test_the_shadow_behind_a_pipe_is_no_ditch():
    """a pipe across the way hides the floor behind it"""
    rough = np.random.default_rng(1).uniform(-.006, .006, (200, 200)); bumps = lambda x, y: rough[(np.asarray(x) / .04).astype(int) % 200, (np.asarray(y) / .04).astype(int) % 200]
    for r in (.012, .019):
        pipe = lambda x, y: np.where(abs(x - .5) < r, r + np.sqrt(np.maximum(0, r * r - (x - .5) ** 2)), 0.)
        for f in (pipe, both(pipe, bumps)):
            for x in (0., .1, .2, .28, .31, .34):
                for height in (H, .095): h, past = places.above(view(f, (x, 0., 0.), height=height)); assert not ((past == 1) | (past == 2)).any(), (r, x, height)


@pytest.mark.parametrize('deep', [.06, .08, .12, .30])
def test_nothing_behind_an_edge_is_ever_floor(deep):
    for far in np.arange(.22, 1.2, .07):
        for lean in (-.03, 0., .03) if far < .7 else (0.,):         # it is known to two degrees only
            p = view(edge(far, deep)); p = (p - [0, 0, H]) @ leaned(0., lean).T + [0, 0, H]; near, clear = Map.rays(p, 0., lean); a = np.linspace(-places.HALF, places.HALF, places.RAYS); assert (clear * np.cos(a)).max() < far + .03, (far, lean)
            if far < .28: assert np.nanmax(abs(near[mid] * np.cos(a[mid]) - far)) < .05 and np.isfinite(near[mid]).all(), (far, lean, near[mid])
def test_an_edge_right_after_a_ramp_or_a_lip():
    """on the last of what it climbed, the drop counts from there and not from the floor before"""
    for deep in (.06, .08, .12):
        for lip in (0., .015, .03):
            for x in (.28, .32, .36):       # the edge is at .6, the lip 6 cm wide before it
                near, clear = Map.rays(view(lambda X, y: np.where(X > .6, -deep, np.where(X > .54, lip, 0.)), (x, 0., 0.))); assert clear[mid].max() < .6 - x + .04, (deep, lip, x, clear[mid].max())
                near, clear = Map.rays(view(lambda X, y: np.where(X > .6, .1 - deep, np.minimum(X * tan(10), .1)) + lip * (abs(X - .57) < .03), (x, 0., 0.))); assert clear[mid].max() < .6 - x + .04, (deep, lip, x, clear[mid].max())
def test_an_edge_on_a_ramp():
    for far in (.24, .28): near, clear = Map.rays(view(lambda x, y: np.where(x > far, x * tan(10) - .1, x * tan(10)), pitch=-math.radians(10)), 0., -math.radians(10)); assert clear[mid].max() < far + .05, (far, clear[mid])


def walk(f, goal=1.5, side=0., pitch=lambda x: 0.):
    """straight on with the map, as Guide._go does it: stops where the way is blocked or was not seen. Returns where"""
    m = Map(); way = [(.05 * k, side) for k in range(60)]
    for k in range(int(goal / .03)):
        at = (.03 * k, side, 0.); t = pitch(at[0]); m.see(view(f, at, 0., t), at, 0., t); rest = [p for p in way if p[0] > at[0] - .03]
        if k > 2 and (m.unseen(rest, at) or m.blocked(rest)): return at[0]
    return goal
@pytest.mark.parametrize('degrees', [-13, -9, 9, 13])
def test_walks_over_ramps(degrees):
    f = ramp(degrees, .6, .15); assert walk(f, pitch=lambda x: -math.atan(float(f(np.array(x + .1), 0) - f(np.array(x - .1), 0)) / .2)) == 1.5
@pytest.mark.parametrize('deep', [.06, .08, .12, .30])
def test_stops_before_edges(deep):
    for far in (.63, .7): x = walk(edge(far, deep)); assert BODY < far - x, (far, x)
    for wide in (.12, .25): x = walk(lambda x, y: np.where(abs(x - .8) < wide / 2, -deep, 0.)); assert BODY < .8 - wide / 2 - x, (wide, x)
def test_keeps_its_feet_off_an_edge_beside_it():
    for deep in (.06, .12, .30): assert walk(lambda x, y: np.where((y > .12) & (x > .6), -deep, 0.)) < .5, deep
    assert walk(lambda x, y: np.where(abs(y) > .35, -.1, 0.)) == 1.5
def test_getting_free_does_not_step_where_the_ground_goes_down():
    """on the map there can be floor from before, seen from too far away"""
    m = Map(); at = (.4, 0., 0.); [m.see(view(lambda x, y: 0 * x, at), at, 0., 0.) for _ in range(9)]; assert m.open(at, 0., .3) > .25; f = edge(.73, .08)
    for _ in range(2): m.see(view(f, at), at, 0., 0.)
    assert m.open(at, 0., .3) < .18
def test_an_edge_it_could_not_make_sure_of_is_gone_around():
    f = lambda x, y: np.where((x > .7) & (y < .3), -.08, 0.); m = Map()
    for k in range(20): at = (.02 * k, 0., 0.); m.see(view(f, at), at, 0., 0.)
    m.shut((.7, 0.), (.38, 0., 0.)); q = m.path((.38, 0., 0.), 1.2, 0.); assert q and min(y for x, y in q if .66 < x < .74) > .3 + BODY - .03, q


def test_says_what_the_ground_is_like():
    up = shapes.ground(view(ramp(10, .3))); assert 5 < up['slope'] < 12 and up['step'] is None and up['hole'] is None, up
    step = shapes.ground(view(lambda x, y: np.where(x > .5, .03, 0.))); assert step['step'] == pytest.approx(.5, abs=.05), step
    gone = shapes.ground(view(edge(.5, .1))); assert gone['hole'] is None and gone['down'] == pytest.approx(.5, abs=.06), gone; near = shapes.ground(view(edge(.25, .1))); assert near['hole'] == pytest.approx(.25, abs=.05) and near['down'] is None, near
    t = shapes.tell(view(edge(.5, .1)), *Map.rays(view(edge(.5, .1)))); assert 'out of sight' in t, t
