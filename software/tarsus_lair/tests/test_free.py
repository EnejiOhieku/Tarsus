"""Noticing that it is stuck, and getting free, with a made-up robot and a made-up clock. How well it works on the simulated robot: ../tarsus_rl/stuck.py"""
import math
from types import SimpleNamespace as N
import numpy as np, pytest
import free, guide, nose, places
from test_guide import H, look

BUMPS = np.random.default_rng(3).uniform(0, .025, (200, 200))          # m, on a grid of 5 cm: too low for an obstacle, high enough to see


class Robot:
    """holds: what the robot is caught by. A function of (how it walks, the direction it is told to go in the world, its place), True while it cannot get on"""
    def __init__(s, monkeypatch, holds=lambda how, a, at: False, bumpy=True, recover=True):
        s.now = 100.; monkeypatch.setattr(guide, 'time', s); monkeypatch.setattr(nose, 'time', s); s.g = guide.Guide(lambda: None, threads=False); s.g.recover = recover; s.g._think = s.think; s.at, s.holds, s.bumpy, s.n, s.hand, s.blocked, s.did = [0., 0., 0.], holds, bumpy, 0, (0., 0., 0.), False, []; s.run(.5)
    def monotonic(s): return s.now
    def think(s, f, *a): return f(*a); yield
    def depth(s):
        if not s.bumpy: s.g.depth(100, 100, look(s.at, [])); return
        x, y = np.meshgrid(np.arange(.13, 1.2, .015), np.arange(-.5, .5, .015)); X, Y = places.ahead(s.at, x, y); i, j = np.floor(X / .05).astype(int) % 200, np.floor(Y / .05).astype(int) % 200; s.g.heard['depth'] = s.now; s.g._ground(np.stack([x.ravel(), y.ravel(), BUMPS[i, j].ravel()], 1))
    def run(s, seconds, until=lambda: False):
        for _ in range(round(seconds * 50)):
            g = s.g; f, l, t = g.want or s.hand; how = g.how if g.want else None; moving = bool(f or l or t); a = s.at[2] + math.atan2(l, f); stuck = moving and s.holds(how, a if f or l else None, s.at); jerk = .5 * math.sin(s.n * .6) if stuck else .05 * math.sin(s.n * .3) * moving; s.n += 1; s.now += .02
            if g.want: s.did.append((f, l, t, how))
            k = 0. if stuck else 1.; s.at[2] = places.wrap(s.at[2] + k * t * .02); c, q = math.cos(s.at[2]), math.sin(s.at[2]); s.at[0] += k * (c * f - q * l) * .02; s.at[1] += k * (q * f + c * l) * .02
            if s.n % 5 == 0: g.status(N(vx=f, vy=l, wz=t, roll=0., pitch=0., height=H, stop_reason='', emote='', forward_blocked=s.blocked, obstacle_distance=.2 if s.blocked else math.nan), True)
            g.feet([0. if stuck and how is None else .4] + [.4 * (s.n // 15 % 2)] * 5 if moving else [.4] * 6); g.imu(N(angular_velocity=N(z=k * t + jerk)))
            if s.n % 10 == 0: s.depth()
            if s.n % 5 == 0: g._step()
            if until(): return True
        return until()
high = lambda how: bool(how) and how.get('step_height', 0) > .04
low_pipe = lambda how, a, at: .5 < at[0] < .6 and a is not None and math.cos(a) > 0 and not high(how)
for_good = lambda how, a, at: at[0] > .5 and a is not None and math.cos(a) > .3
titles = lambda g: [n['title'] for n in g.notes.items]


# noticing
def test_walks_on_ordinary_ground_without_a_word(monkeypatch):
    for bumpy in (True, False): r = Robot(monkeypatch, bumpy=bumpy); r.hand = (.1, 0., .1); assert not r.run(20, lambda: r.g.stuck or r.g.watcher.state == 'stuck') and r.g.watcher.state == 'moving'; r.hand = (0., 0., 0.); r.run(3); assert r.g.watcher.state == ''

def test_no_turn_is_stuck_after_about_two_seconds(monkeypatch):
    r = Robot(monkeypatch, lambda how, a, at: True, bumpy=False); r.hand = (0., 0., .6); start = r.now; assert r.run(5, lambda: r.g.stuck) and 1.8 < r.now - start < 3.3 and 'gyro' in r.g.stuck

def test_too_little_in_view_is_unknown_and_not_stuck(monkeypatch):
    """it jerks, but all its feet carry and the floor is bare"""
    r = Robot(monkeypatch, lambda how, a, at: True, bumpy=False); feet = r.g.feet; r.g.feet = lambda load: feet([.4 * (r.n // 15 % 2)] * 6); r.hand = (.1, 0., 0.); assert not r.run(8, lambda: r.g.stuck) and r.g.watcher.state == 'unknown'
    r = Robot(monkeypatch, lambda how, a, at: True); feet2 = r.g.feet; r.g.feet = lambda load: feet2([.4 * (r.n // 15 % 2)] * 6); r.hand = (.1, 0., 0.); assert r.run(8, lambda: r.g.stuck) and 'ground' in r.g.stuck           # the same with something to see

@pytest.mark.parametrize('swing, state', [(.55, 'unknown'), (.85, 'stuck')])
def test_jerking_hard_for_long_is_stuck_even_if_nothing_else_tells(swing, state):
    """rad/s. No depth, and every foot carries now and then. At first it does not know"""
    w = free.Watch(); said = []
    for k in range(600): w.status((.1, 0., 0.), 0., 0.); w.feet([.4 * (k // 15 % 2)] * 6); w.gyro(k * .02, swing * math.sin(k * .6)); said.append(w.look(k * .02))
    assert said[250] == 'unknown' and said[-1] == state and (state == 'unknown' or 'jerks' in w.why)

def test_a_gap_in_the_messages_is_no_sign():
    w = free.Watch()
    for k in range(400): w.status((0., 0., .6), 0., 0.); k % 100 > 60 or w.gyro(k * .02, 0.); assert w.look(k * .02) != 'stuck'

def test_ground_that_comes_nearer():
    bump = lambda x, y: BUMPS[np.floor(x / .05).astype(int) % 200, np.floor(y / .05).astype(int) % 200]; x, y = (v.ravel() for v in np.meshgrid(np.arange(.1, 1.2, .012), np.arange(-.5, .5, .012))); a = np.stack([x, y, bump(x, y)], 1)
    fits = lambda moved: places.relief(a, np.stack([x, y, bump(x + moved, y)], 1), (.15, 0.), 0.); assert int(np.nanargmin(fits(.15))) == 8 and int(np.nanargmin(fits(0.))) == 0


# the map
def test_goes_only_where_the_floor_was_seen():
    m = places.Map(); assert m.open((0, 0, 0), math.pi, .15) == 0
    for k in range(9): m.stand((.05 * k, 0, 0))
    assert m.open((.4, 0, 0), math.pi, .13) == pytest.approx(.13) and m.open((.4, 0, 0), math.pi / 2, .2) == 0 and m.open((.4, 0, 0), 0., .2) == 0
    i, j = m.cell(.4, .3); m.sure[i - 4:i + 5, j - 6:j + 8] = -1; assert m.open((.4, 0, 0), math.pi / 2, .2) == pytest.approx(.2); m.sure[i - 4:i + 5, j + 1:] = 2; assert m.open((.4, 0, 0), math.pi / 2, .2) < .15

def test_a_marked_place_stays_and_ways_go_around_it():
    m = places.Map(); i, j = m.cell(.5, 0); m.sure[i - 20:i + 20, j - 20:j + 20] = -2; straight = m.path((0, 0, 0), 1., 0.); assert max(abs(y) for _, y in straight) < .1; m.shun((.3, 0, 0), .22)
    for _ in range(30): m.see(places.points(100, 100, look((0, 0, 0), []), 9, 0, 0, H), (0, 0, 0))           # it looks like floor
    assert m.wall[m.cell(.52, 0)]; around = m.path((0, 0, 0), 1., 0.); assert around and max(abs(y) for _, y in around) > .3

@pytest.mark.parametrize('degrees', [-25, 0, 20])
def test_sees_how_a_low_edge_lies(degrees):
    x, y = (v.ravel() for v in np.meshgrid(np.arange(.1, .8, .008), np.arange(-.4, .4, .008))); a = math.radians(degrees); up = x * math.cos(a) + y * math.sin(a) > .3; d, turn = places.rise(np.stack([x, y, .03 * up + np.random.default_rng(1).normal(0, .002, len(x))], 1)); assert d == pytest.approx(.3 / math.cos(a), abs=.03) and math.degrees(turn) == pytest.approx(degrees, abs=4)

def test_no_edge_on_plain_floor(): x, y = (v.ravel() for v in np.meshgrid(np.arange(.1, .8, .008), np.arange(-.4, .4, .008))); assert places.rise(np.stack([x, y, 0 * x], 1)) is None


# getting free
def test_by_itself_it_gets_free_and_goes_on(monkeypatch):
    r = Robot(monkeypatch, low_pipe); g = r.g; g.start('go', 1.2, 0.); assert r.run(40, lambda: not g.job) and g.result == 'Arrived' and abs(r.at[0] - 1.2) < .2 and any(high(h) for *_, h in r.did) and titles(g) == ['Was stuck, got free'] and not g.map.avoid.any()
    assert all(set(h) <= {'gait', 'period', 'duty', 'step_height', 'height'} for *_, h in r.did if h) and max(abs(f) for f, *_ in r.did) <= .1           # body commands only

def test_without_it_it_stays_there(monkeypatch): r = Robot(monkeypatch, low_pipe, recover=False); r.g.start('go', 1.2, 0.); assert not r.run(20, lambda: not r.g.job) and r.at[0] < .6

def test_gives_up_says_why_and_marks_the_place(monkeypatch):
    r = Robot(monkeypatch, for_good); g = r.g; g.start('go', 1.4, 0.); assert r.run(90, lambda: not g.job) and g.result.startswith('It is stuck at x 0.') and 'marked' in g.result and not g.ok and titles(g) == ['Stuck'] and g.notes.items[0]['grade'] == 'urgent'
    i, j = np.nonzero(g.map.avoid); x = [g.map.middle(a, b)[0] for a, b in zip(i, j)]; assert len(x) and .5 < np.mean(x) < .9 and g.want is None and g.how is None and r.did[-1][0] >= 0
    back = sum(-f * .02 for f, *_ in r.did if f < 0); aside = sum(abs(l) * .02 for _, l, *_ in r.did); assert .2 < back < .35 and aside > .1             # 10 to 15 cm, twice, and once to the side

def test_by_hand_it_only_says_so_until_the_button(monkeypatch):
    r = Robot(monkeypatch, low_pipe); g = r.g; r.hand = (.1, 0., 0.); assert r.run(12, lambda: g.stuck) and g.want is None and titles(g) == ['Stuck while steered by hand']; r.run(3); assert r.at[0] < .6 and g.want is None; r.hand = (0., 0., 0.); r.run(2); assert g.stuck            # he has let go to press the button
    n = g.get_free(); assert g.job and g.job_n == n; r.run(.3); assert g.want is not None and not g.stuck; assert r.run(20, lambda: not g.job) and g.ok and 'free again' in g.result and r.at[0] > .6 and titles(g)[-1] == 'Was stuck, got free'

def test_the_button_works_inside_a_task_which_goes_on(monkeypatch):
    r = Robot(monkeypatch); g = r.g; n = g.start('go', 1.2, 0.); r.run(3); assert g.get_free() == n and g.rescue; r.run(1); assert g.how; assert r.run(40, lambda: not g.job) and g.result == 'Arrived'

def test_stop_ends_it_at_once(monkeypatch):
    r = Robot(monkeypatch, for_good); g = r.g; g.start('go', 1.4, 0.); assert r.run(30, lambda: g.rescue); r.run(2); g.cancel('You took over'); assert g.want is None and g.how is None and g.rescue is None and g.job is None; r.run(1); assert g.want is None and g.result == 'You took over'

def test_does_not_back_up_over_unseen_floor(monkeypatch):
    """held from the very start: nothing behind it was ever seen"""
    r = Robot(monkeypatch, lambda how, a, at: a is not None); g = r.g; g.start('free'); assert r.run(60, lambda: not g.job) and 'stuck' in g.result and not any(f < 0 for f, *_ in r.did)

def test_steps_aside_only_where_there_is_floor_also_if_it_was_not_held(monkeypatch):
    """it takes itself for held and puts itself back on the map. If that is wrong, an edge is nearer than the map says"""
    r = Robot(monkeypatch, bumpy=False); g = r.g; g.map.sure[:] = -2; i, j = g.map.cell(0., .32); g.map.sure[:, j:] = 0; assert g.open(math.pi / 2, .1) >= .1
    g.want = None; r.hand = (0., .1, 0.); monkeypatch.setattr(g.watcher, 'look', lambda now, match: setattr(g.watcher, 'looked', now) or 'stuck'); r.run(1.); assert abs(g.pose[1]) < .03 and g.doubt[1] > .06 and r.at[1] > .08
    assert g.map.open(g.pose, math.pi / 2, .1) >= .1 and g.open(math.pi / 2, .1) < .06; assert g.open(-math.pi / 2, .1) >= .1

def test_walks_away_from_something_it_stands_too_close_to(monkeypatch):
    """every way out counts as blocked at first. Once it planned again and again and never took a step"""
    r = Robot(monkeypatch, bumpy=False); g, plans = r.g, []; monkeypatch.setattr(g, '_think', lambda f, *a: (plans.append(1), len(plans) < 60 or pytest.fail('it only plans'), (yield from r.think(f, *a)))[2])
    for x in np.arange(-.2, .21, .05): g.map.sure[g.map.cell(x, .06)] = g.map.sure[g.map.cell(x, -.06)] = 3.5
    assert g.map.blocked(g.map.path(g.pose, 1., 0.)); g.start('go', 1., 0.); r.run(25, lambda: not g.job); assert g.ok and abs(r.at[0] - 1) < .15 and len(plans) < 30, (g.result, r.at, len(plans))

def test_sideways_onto_unseen_floor_becomes_ahead(monkeypatch):
    r = Robot(monkeypatch); g = r.g; r.hand = (0., .08, 0.); r.run(.4); r.hand = (0., 0., 0.); assert g.toward[1] > 0; g.start('free'); assert r.run(20, lambda: not g.job) and g.ok and r.at[0] > .3 and all(l == 0 for _, l, *_ in r.did)

def test_the_obstacle_stop_still_counts(monkeypatch):
    r = Robot(monkeypatch); r.blocked = True; g = r.g; g.start('free'); assert r.run(30, lambda: not g.job) and 'too high' in g.result and not g.ok and g.map.wall.any()

def test_something_in_the_way_is_gone_around(monkeypatch):
    """it gets caught at 0.5 m, and then the obstacle stop sees something: the task goes on, another way"""
    r = Robot(monkeypatch, lambda how, a, at: .5 < at[0] < .6 and abs(at[1]) < .15 and a is not None and math.cos(a) > 0); g = r.g; g.start('go', 1.3, 0.); assert r.run(30, lambda: g.rescue)
    r.blocked = True; r.run(20, lambda: not g.rescue); r.blocked = False; assert g.job and g.map.wall.any() and not g.map.avoid.any() and titles(g) == ['Was stuck, something in the way']; assert r.run(60, lambda: not g.job) and g.result == 'Arrived', g.result

def test_an_edge_still_counts(monkeypatch):
    """the floor ends half a metre ahead"""
    r = Robot(monkeypatch, bumpy=False); r.depth = lambda: r.g.depth(100, 100, look(r.at, [], hole=.55)); r.run(1); g = r.g; g.start('free'); r.run(40, lambda: not g.job); assert r.at[0] < .40, r.at

def test_an_edge_in_front_does_not_end_the_task(monkeypatch):
    """it takes itself for stuck in front of an edge. No step forward can prove the opposite there, but it can go another way"""
    r = Robot(monkeypatch, bumpy=False); r.depth = lambda: r.g.depth(100, 100, look(r.at, [], hole=.55)); r.run(1); g = r.g; g.start('go', 1.5, 0.); r.run(.6); g.get_free(); assert g.rescue and r.run(40, lambda: not g.rescue)
    assert g.job and not g.map.avoid.any() and titles(g) == ['Was stuck, something in the way'] and 'floor' in g.notes.items[-1]['details'] and r.at[0] < .40

def test_taken_for_held_it_trusts_only_what_it_sees_now(monkeypatch):
    """in a smooth pipe nothing shows that it gets on, so its place on the map stays. If it does get on, the floor it remembers is behind it"""
    g = Robot(monkeypatch, bumpy=False).g; path = [(.05 * i, 0.) for i in range(30)]; g.map.sure[:] = -2; g.map.clear[:] = .25; assert g._hole(path, (0., 0., 0.)) is None
    g.held = 0., 0.; assert g._hole(path, (0., 0., 0.)) == pytest.approx((.3, 0.)); g.map.clear[:] = .8; assert g._hole(path, (0., 0., 0.)) is None
    g.held = None; g.doubt = .16, 0.; assert g._hole(path, (0., 0., 0.)) is None; g.map.clear[:] = .25; assert g._hole(path, (0., 0., 0.))           # and as long as the map may still be wrong by that

def test_backs_up_only_over_floor_it_has_seen(monkeypatch):
    """also when something stands in its way, and also if it was not held when it seemed to be"""
    r = Robot(monkeypatch, bumpy=False); g = r.g; g.map.sure[:] = -2; i, _ = g.map.cell(-.32, 0.); g.map.sure[:i] = 0; g.map.trod[:] = False
    for doubt, far in (((0., 0.), (.09, .15)), ((-.10, 0.), (-.01, .02))):
        g.doubt = doubt; at = r.at[0]; g.job = g._back(.3); g.task = 'go'; r.run(5, lambda: not g.job); assert far[0] < at - r.at[0] < far[1], (doubt, r.at)
    g.start('move', -.2, 0.); r.run(5, lambda: not g.job); assert not g.ok and 'behind' in g.result

def test_the_same_place_again_goes_on_with_the_next_way(monkeypatch):
    r = Robot(monkeypatch); g = r.g; g.start('go', 2., 0.); r.run(2); g.get_free(); r.run(20, lambda: not g.rescue); assert g.freed[2] == 1; g.freed = (*g.pose[:2], 1, g.clock()); g.get_free(); first = len(r.did); r.run(1.5); assert any(f < 0 for f, *_ in r.did[first:])           # this time it backs up first

def test_a_late_picture_gets_the_tilt_and_the_place_of_its_own_moment(monkeypatch):
    """it rocks and turns while it is stuck: 2 degrees too much are 2 cm at half a metre"""
    r = Robot(monkeypatch, bumpy=False); g = r.g; seen = []; monkeypatch.setattr(g, '_ground', lambda cloud, late=0., *lean: seen.append(cloud[:, 2].mean())); lean = lambda a: N(w=math.cos(a / 2), x=0., y=math.sin(a / 2), z=0.)
    flat = look([0., 0., 0.], [])
    for k in range(10): r.now += .02; g.imu(N(angular_velocity=N(z=0.), orientation=lean(0. if k < 5 else .05)))
    g.depth(100, 100, flat, .11); g.depth(100, 100, flat); assert abs(seen[0]) < .004 and abs(seen[1]) > .01
    w = free.Watch(); w.status((.1, 0., 0.), 0., 0.); [w.gyro(k * .02, 0.) for k in range(50)]; w.cloud(.5, np.zeros((5, 3))); assert w.clouds[-1][2][0] == pytest.approx(.05, abs=.003) and w.at[0] == pytest.approx(.098, abs=.003)
