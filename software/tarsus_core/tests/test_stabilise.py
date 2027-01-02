import math, random
import pytest
from tarsus_core import C, ffi

G = 9.81


def up_in_body(rx, ry): return -math.cos(rx) * math.sin(ry), math.sin(rx), math.cos(rx) * math.cos(ry)


def tilt(a): x, y = ffi.new('float *'), ffi.new('float *'); C.tc_attitude_tilt(a, x, y); return x[0], y[0]


@pytest.mark.parametrize('rx,ry', [(0, 0), (.2, 0), (0, .3), (-.3, .25), (.5, -.5)])
def test_first_sample_gives_tilt(rx, ry):
    a = ffi.new('struct tc_attitude *'); C.tc_attitude_update(a, .005, (0, 0, 0), [G * u for u in up_in_body(rx, ry)])
    assert tilt(a) == pytest.approx((rx, ry), abs=1e-5)


def test_gyro_signs_and_bias():
    a = ffi.new('struct tc_attitude *'); C.tc_attitude_update(a, .005, (0, 0, 0), (0, 0, G))
    for k in range(40): C.tc_attitude_update(a, .005, (1, 0, 0), (0, 0, 0))         # free fall: gyro only
    assert tilt(a) == pytest.approx((.2, 0), abs=1e-3)
    a = ffi.new('struct tc_attitude *'); C.tc_attitude_update(a, .005, (0, 0, 0), (0, 0, G))
    for k in range(40): C.tc_attitude_update(a, .005, (0, 1, 0), (0, 0, 0))
    assert tilt(a) == pytest.approx((0, .2), abs=1e-3)
    rng = random.Random(0); a = ffi.new('struct tc_attitude *')
    for k in range(200 * 90): C.tc_attitude_update(a, .005, [.03 + rng.gauss(0, .01), -.02 + rng.gauss(0, .01), .01], [rng.gauss(0, .3), rng.gauss(0, .3), G + rng.gauss(0, .3)])
    assert max(map(abs, tilt(a))) < math.radians(.5)


def test_learns_at_rest_how_far_the_gyro_is_off_in_heading():
    """gravity does not show it. Left alone, 0.02 rad/s would be 69 degrees in a minute"""
    yaw = lambda a: 2 * math.atan2(a.q[3], a.q[0]); rng = random.Random(1); a = ffi.new('struct tc_attitude *'); noisy = lambda x, y, z: [x + rng.gauss(0, .003), y + rng.gauss(0, .003), .02 + z + rng.gauss(0, .003)]
    for k in range(200 * 4): C.tc_attitude_update(a, .005, noisy(0, 0, 0), (0, 0, G))
    assert abs(a.bias[2] - .02) < .001
    h = yaw(a)
    for k in range(200 * 20): C.tc_attitude_update(a, .005, noisy(.3 * math.sin(k / 8 + 1), .3 * math.sin(k / 8 + 1), .05), (0, 0, G))      # walks and turns slowly: that is no error of the gyro
    assert abs(a.bias[2] - .02) < .001 and abs(yaw(a) - h - 1.) < .03


def test_rejects_garbage():
    a = ffi.new('struct tc_attitude *'); C.tc_attitude_update(a, .005, (0, 0, 0), (0, 0, G))
    C.tc_attitude_update(a, .005, (math.nan, 0, 0), (0, 0, G)); C.tc_attitude_update(a, .005, (0, 0, 0), (0, math.inf, G))
    assert tilt(a) == (0, 0)


def run(c, slope, seconds, hold=False, want=0):
    l = ffi.new('struct tc_level *'); body = slope; out = []
    for _ in range(int(seconds / .02)):
        C.tc_level_update(l, c, .02, want, 0, body, 0, hold); body += (slope + l.rx - body) * .3; out.append(body)     # legs follow with a lag
    return l, out


def test_levels_a_slope_and_stays_calm():
    c = ffi.new('struct tc_level_config *', (True, .3, 2, math.radians(8)))
    l, body = run(c, math.radians(5), 4)
    assert abs(body[-1]) < math.radians(.1) and min(body) > -math.radians(1)
    l, body = run(c, math.radians(5), 4, want=math.radians(3)); assert body[-1] == pytest.approx(math.radians(3), abs=.002)


def test_correction_is_limited_and_releases():
    c = ffi.new('struct tc_level_config *', (True, .3, 2, math.radians(8)))
    l, _ = run(c, math.radians(20), 5); assert l.rx == pytest.approx(-math.radians(8)) and abs(l.irx) <= math.radians(8.001)
    c.enabled = False
    for _ in range(60): C.tc_level_update(l, c, .02, 0, 0, .3, 0, False)
    assert l.rx == 0


def test_mount_from_two_readings():
    m, flat = ffi.new('float[3][3]'), up_in_body(0, 0)
    turn = lambda v: (v[1], -v[0], v[2])                # a sensor turned a quarter on the board
    lift = up_in_body(math.radians(30), 0)
    assert C.tc_imu_mount([G * x for x in turn(flat)], [G * x for x in turn(lift)], m)
    for v in ((1, 0, 0), (0, 1, 0), (.2, -.4, .9)): s = turn(v); assert [sum(m[i][k] * s[k] for k in range(3)) for i in range(3)] == pytest.approx(v, abs=1e-6)
    assert not C.tc_imu_mount([0, 0, G], [0, 0, G], m) and not C.tc_imu_mount([0, 0, 1], [0, .5, .8], m)
