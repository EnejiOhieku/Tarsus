"""The C motion core against gait.py, and its safety properties under random commands."""
import math, random
import pytest
import gait
from tarsus_core import C, ffi

DT = 0.02
PRESETS = [C.TC_GAIT_TRIPOD, C.TC_GAIT_RIPPLE, C.TC_GAIT_WAVE]


def motion(vx=0, vy=0, wz=0, height=.066, rx=0, ry=0, step=.018, gait_id=C.TC_GAIT_TRIPOD):
    m = ffi.new('struct tc_motion *'); m.vx, m.vy, m.wz, m.height, m.rx, m.ry, m.step_height = vx, vy, wz, height, rx, ry, step
    m.gait = C.tc_gait_presets[gait_id]; return m


def new(m=None):
    g = ffi.new('struct tc_gait *'); c = ffi.new('struct tc_gait_config *', dict(reach=.075, accel=.25, turn_accel=3, stop_accel=.5))
    assert C.tc_gait_reset(g, c, m or motion()); return g


def deg(a, b): return max(abs(math.degrees(x - y)) for x, y in zip(a, b))


def test_ik_matches_python():
    rng, ok = random.Random(1), 0
    q, f = ffi.new('float[3]'), ffi.new('float[3]')
    for _ in range(20000):
        i = rng.randrange(6); leg = gait.LEGS[i]; hx, hy, a = gait.HIPS[leg]
        r, t = rng.uniform(.03, .16), a + rng.uniform(-.7, .7); p = hx + r * math.cos(t), hy + r * math.sin(t), rng.uniform(-.12, .05)
        try: want = gait.leg_ik(leg, *p)
        except gait.Unreachable: want = None
        got = list(q) if C.tc_leg_ik(i, p, q) else None
        if (want is None) != (got is None):     # only allowed within rounding of a limit
            z = want or got; lim = [abs(z[k] - e) for k in range(3) for e in gait.LIMITS[k]] + [abs(z[1] + z[2] - gait.MIN_FEMUR_PLUS_TIBIA)]
            assert min(lim) < 1e-3; continue
        if want:
            ok += 1; assert deg(want, got) < .01
            C.tc_leg_fk(i, q, f); assert max(abs(a - b) for a, b in zip(f, p)) < 1e-5
    assert ok > 3000


@pytest.mark.parametrize('v', [(0, .08, 0), (0, -.08, 0), (.08, 0, 0), (.05, .06, 0), (0, 0, .8)])
def test_steady_tripod_matches_python(v):
    g, m, ref = new(), motion(*v), gait.TripodGait()
    ref.v = list(v); ref.stepping = 1.0
    for _ in range(400): C.tc_gait_tick(g, DT, m, False, True)
    down = air = 0
    for _ in range(80):
        C.tc_gait_tick(g, DT, m, False, True); ref.phase = g.phase
        for i, leg in enumerate(gait.LEGS):
            e = deg(g.q[3 * i:3 * i + 3], gait.leg_ik(leg, *ref.foot(leg)))
            if g.foot[i].swing: air = max(air, e)
            else: down = max(down, e)
    assert down < .01 and air < (.01 if not v[2] else 2), (down, air)    # turning: feet take a slightly different path through the air


def test_presets_pass_and_bad_gaits_fail():
    for p in PRESETS: assert C.tc_gait_check(ffi.addressof(C.tc_gait_presets, p), .075)
    def d(period=.8, duty=.6, phase=(0, .5, 0, .5, 0, .5)): return ffi.new('struct tc_gait_def *', dict(period=period, duty=duty, phase=phase))
    assert C.tc_gait_check(d(), .075)
    assert not C.tc_gait_check(d(phase=[0] * 6), .075)                          # all feet in the air together
    assert not C.tc_gait_check(d(phase=(0, 0, 0, .5, .5, .5)), .075)            # one side only
    assert not C.tc_gait_check(d(phase=(0, 1 / 3, 2 / 3, 0, 1 / 3, 2 / 3), duty=.5), .075)
    for bad in (dict(period=0), dict(period=math.nan), dict(period=9), dict(duty=.3), dict(duty=1), dict(phase=(0, math.nan, 0, 0, 0, 0)), dict(phase=(0, 1.5, 0, 0, 0, 0)), dict(period=2, duty=.55)):
        assert not C.tc_gait_check(d(**bad), .075)


def random_gait(rng):
    d = ffi.new('struct tc_gait_def *')
    while True:
        d.period, d.duty, d.phase = rng.uniform(.4, 2), rng.uniform(.5, .95), [rng.random() for _ in range(6)]
        if C.tc_gait_check(d, .075): return d


@pytest.mark.parametrize('seed', range(24))
def test_random_commands_stay_safe(seed):
    """what a bad policy might send: new speeds, poses and gaits at any moment"""
    rng = random.Random(seed); g = new(); m = motion(); last = None; swing_ticks = [0] * 6; errors = 0
    for k in range(6000):
        if k % rng.choice([3, 10, 40, 150]) == 0:
            m.vx, m.vy, m.wz = rng.uniform(-.2, .2), rng.uniform(-.2, .2), rng.uniform(-1.3, 1.3)
            m.height, m.rx, m.ry, m.step_height = rng.uniform(.05, .1), rng.uniform(-.25, .25), rng.uniform(-.25, .25), rng.uniform(.01, .035)
            m.gait = rng.choice([C.tc_gait_presets[p] for p in PRESETS] + [random_gait(rng)[0]] * 2)
        C.tc_gait_tick(g, DT, m, False, True)
        assert C.tc_gait_feet_down(g) >= 3
        for i in range(6): assert C.tc_leg_ok(g.q[3 * i:3 * i + 3])
        xy = ffi.new('float[6][2]', [(f.x, f.y) for f in g.foot]); down = sum((not f.swing) << i for i, f in enumerate(g.foot))
        assert C.tc_support_margin(xy, down) > 0
        now = [(f.x, f.y, f.lift) for f in g.foot]
        if last: assert max(math.dist(a, b) for a, b in zip(now, last)) < 1.2 * DT, f'foot jumped at tick {k}'
        last = now
    assert g.ik_errors < 300, g.ik_errors


@pytest.mark.parametrize('preset', PRESETS)
def test_reaches_asked_speed_and_stops_in_time(preset):
    g, m = new(), motion(vy=.08, gait_id=preset)
    for _ in range(250): C.tc_gait_tick(g, DT, m, False, True)
    assert g.v[1] == pytest.approx(.08, abs=.006) and g.ik_errors == 0
    for start in range(40):
        h = ffi.new('struct tc_gait *', g[0]); m.vy = .08
        for _ in range(start): C.tc_gait_tick(h, DT, m, False, True)
        m.vy = 0; n = 0
        while not C.tc_gait_still(h): C.tc_gait_tick(h, DT, m, True, False); n += 1; assert n * DT < .7


def test_unreachable_speed_is_reduced_not_refused():
    g, m = new(), motion(vx=1, vy=1)
    for _ in range(300): C.tc_gait_tick(g, DT, m, False, True)
    assert g.limited and g.ik_errors == 0 and g.v[0] == pytest.approx(g.v[1]) and .05 < g.v[0] < .15


def test_feet_return_to_neutral_when_standing():
    g, m = new(), motion(vy=.1)
    for _ in range(203): C.tc_gait_tick(g, DT, m, False, True)
    m.vy = 0
    for _ in range(200): C.tc_gait_tick(g, DT, m, False, True)
    assert C.tc_gait_still(g) and not g.active
    want = [a for leg in gait.LEGS for a in gait.leg_ik(leg, *gait.TripodGait().neutral(leg))]
    assert deg(g.q, want) < 2
