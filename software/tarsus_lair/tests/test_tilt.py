import math, sys
import numpy as np, pytest
sys.path.insert(0, __file__.rsplit('/', 2)[0])
import tilt


def spin(axis, deg):
    a = np.asarray(axis, float) / np.linalg.norm(axis); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); t = math.radians(deg); return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def held(turned, lean, compass):
    """a phone lying with the picture's right edge to the person's right, then raised towards them by lean degrees. The person faces compass"""
    flat = np.array([tilt.RIGHT[turned], np.cross([0, 0, 1], tilt.RIGHT[turned]), [0, 0, 1]], float)          # phone axes to: right, away, up
    return spin([0, 0, 1], compass) @ spin([1, 0, 0], lean) @ flat


@pytest.mark.parametrize('turned', [1, 3])
@pytest.mark.parametrize('lean', [0, 35, 80])
@pytest.mark.parametrize('compass', [0, 130, -75])
def test_each_direction(turned, lean, compass):
    R = held(turned, lean, compass); away, right = spin([0, 0, 1], compass) @ [0, 1, 0], spin([0, 0, 1], compass) @ [1, 0, 0]; got = lambda M: tilt.moved(R.tolist(), (M @ R).tolist(), tilt.RIGHT[turned])
    assert got(spin(right, 20)) == pytest.approx((0, 20, 0), abs=1e-6)            # far edge up
    assert got(spin(away, 12)) == pytest.approx((0, 0, 12), abs=1e-6)              # right edge down
    assert got(spin([0, 0, 1], 50)) == pytest.approx((50, 0, 0), abs=1e-6)          # turned left
    assert got(spin([0, 0, 1], 170) @ spin(right, -15)) == pytest.approx((170, -15, 0), abs=1e-6)
    assert (spin(right, 20) @ away)[2] > 0 and (spin(away, 12) @ right)[2] < 0       # the words match the world


def test_quaternion_and_gravity():
    R = np.array(tilt.from_quaternion(0, 0, math.sin(.3), math.cos(.3))); assert np.allclose(R, spin([0, 0, 1], math.degrees(.6)))
    for turned in (1, 3):
        A, B = held(turned, 30, 0), spin([1, 0, 0], 18) @ held(turned, 30, 0); g = lambda M: tilt.from_gravity(list(M[2] * 9.81), tilt.RIGHT[turned]); assert tilt.moved(g(A), g(B), tilt.RIGHT[turned]) == pytest.approx((0, 18, 0), abs=1e-6)
        C = spin([0, 1, 0], 10) @ held(turned, 30, 0); y, p, r = tilt.moved(g(A), g(C), tilt.RIGHT[turned]); assert r == pytest.approx(10, abs=.5) and abs(p) < 1


def test_stick(): assert [tilt.stick(d) for d in (0, 3.9, -3.9, 25, -60)] == [0, 0, 0, 1, -1] and .4 < tilt.stick(14.5) < .6
