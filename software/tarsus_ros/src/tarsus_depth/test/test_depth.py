import importlib.machinery, importlib.util, math, pathlib
import numpy as np, pytest
f = str(pathlib.Path(__file__).resolve().parents[1] / 'scripts/depth'); l = importlib.machinery.SourceFileLoader('depth', f); depth = importlib.util.module_from_spec(importlib.util.spec_from_loader('depth', l)); l.exec_module(depth)


def test_metres():
    z = depth.metres(bytes([0, 100, 255, 1]), 2, 2, 9); assert np.isnan(z[0, 0]) and np.isnan(z[1, 0]) and z[0, 1] == pytest.approx(.9) and z[1, 1] == pytest.approx(.009)


def test_points_of_a_wall():
    """a wall 1 m ahead is as wide as the field of view says"""
    p = depth.points(np.full((100, 100), 1.0, np.float32), *depth.lens(100, 100, 70, 60)); w, h, d = np.ptp(p, 0)
    assert d == 0 and w == pytest.approx(2 * math.tan(math.radians(35)), rel=.02) and h == pytest.approx(2 * math.tan(math.radians(30)), rel=.02) and len(p) == 10000
