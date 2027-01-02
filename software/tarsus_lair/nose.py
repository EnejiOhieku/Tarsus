"""The gas sensor at the front of the robot: its readings on the map, and where the gas seems to come from. No user interface, no
network and no walking here; guide.py does the walking.

The numbers are estimates in ppm of methane from a sensor that is not calibrated, slow, and fooled by other gases. They show where
there is more and where there is less. They can never show that a place is safe.
"""
import math, time
import numpy as np
from places import ahead

NO_SENSOR, WARMING, CLEAR, ALARM = range(4)
AT = .066, -.026                    # m: where the sensor sits, forward and left of the robot's middle
FAINT = 80.                         # ppm: below this it is not sure that there is any
TOO_MUCH = 5000.                    # ppm, a tenth of what can explode. The robot is not built for such air, so it looks for gas no further than this
SPOT = .10                          # m: readings this close together become one on the map
SILENT = 2.5                        # s without a message
MORE = .1                          # about 15 %: it goes on looking only for a place that should have so much more than the best one
PEAK = .35                          # about 40 % more than it is at half of the other places
AROUND = 1.5                        # m: and, once it has been at six places, only so near the best one
NEAR = 1.2                          # m: about so near the strongest reading it expects the source



def about(ppm):
    """two figures. More would look like a measurement"""
    return f'{round(ppm, 2 - len(str(int(ppm)))) if ppm >= 100 else round(ppm, -1):.0f}'


class Air:
    """the newest reading, and all of them by place"""
    def __init__(s): s.m, s.heard, s.spots, s.past, s.most = None, -9., {}, [], None

    def reading(s, m, pose):
        """m: tarsus_msgs/Gas. pose: where the robot is on the map, or None while that is not known"""
        s.m, s.heard = m, time.monotonic()
        if not s.ready: return
        p = float(m.ppm); s.past.append((s.heard, p)); del s.past[:-7200]
        if pose is None: return
        x, y = ahead(pose, *AT); k = round(x / SPOT), round(y / SPOT); old = s.spots.get(k); s.spots[k] = (x, y, p) if not old else (x, y, old[2] + .4 * (p - old[2]))
        if s.most is None or p > s.most[2]: s.most = x, y, p

    @property
    def here(s): return s.m is not None and time.monotonic() - s.heard < SILENT and s.m.state != NO_SENSOR
    @property
    def ready(s): return s.here and s.m.state != WARMING and math.isfinite(s.m.ppm)
    @property
    def alarm(s): return s.here and s.m.state == ALARM
    @property
    def ppm(s): return float(s.m.ppm) if s.ready else None
    def missing(s):
        """why there is no reading, or ''"""
        return '' if s.ready else 'The gas sensor is still warming up. That takes 1 to 4 minutes after switching on' if s.here else 'There is no gas sensor on this robot, or it does not answer'

    def lately(s, seconds):
        """(mean, change in 1/s of its logarithm) of the last seconds, or None"""
        now = time.monotonic(); r = [(t - now, math.log(max(p, 10.))) for t, p in s.past[-60:] if now - t <= seconds]
        if len(r) < 4: return None
        t, v = np.array(r).T; return math.exp(v.mean()), float(np.polyfit(t, v, 1)[0])


class Hunt:
    """Where does it come from? It measures at a few places and compares them with what a small source would give: less with distance,
    and more on one side if there is wind. From that it knows where the next measurement tells most."""
    REACH, STEP = 3., .1            # m: how far from the strongest place it considers, and how finely
    def __init__(s): s.at = []

    def add(s, x, y, ppm): s.at.append((x, y, math.log(max(ppm, 10.))))
    @property
    def best(s): return max(s.at, key=lambda p: p[2])
    @property
    def peak(s):
        """one place has clearly more than the others"""
        return len(s.at) > 2 and s.best[2] - float(np.median([p[2] for p in s.at])) > PEAK

    def _fit(s):
        """every place it could come from, with its chance and the four numbers that explain the measurements best"""
        p = np.array(s.at[-24:]); cx, cy, _ = s.best; a = np.arange(-s.REACH, s.REACH + 1e-6, s.STEP); X, Y = (v.ravel() for v in np.meshgrid(cx + a, cy + a, indexing='ij'))
        F = s._shape(X[:, None], Y[:, None], p[:, 0], p[:, 1]); w = 1 / .3 ** 2                                        # a third up or down is normal: gas comes in puffs
        usual, loose = np.array([7., 1., 0., 0.]), np.diag(1 / np.array([2., .4, .5, .5]) ** 2)                        # about 1000 ppm at 1 m; half at twice the distance; no wind
        A = w * np.einsum('gni,gnj->gij', F, F) + loose; b = w * np.einsum('gni,n->gi', F, p[:, 2]) + loose @ usual; c = np.linalg.solve(A, b[..., None])[..., 0]; off = c - usual
        cost = w * ((np.einsum('gni,gi->gn', F, c) - p[:, 2]) ** 2).sum(1) + np.einsum('gi,ij,gj->g', off, loose, off) + np.linalg.slogdet(A)[1] + ((X - cx) ** 2 + (Y - cy) ** 2) / NEAR ** 2; k = np.exp(-.5 * (cost - cost.min())); return X, Y, k / k.sum(), c
    @staticmethod
    def _shape(X, Y, x, y): dx, dy = x - X, y - Y; r = np.sqrt(dx * dx + dy * dy + .15 ** 2); return np.stack([np.ones_like(r), -np.log(r), dx, dy], -1)

    def source(s):
        """(x, y, how far off that may be), in metres"""
        X, Y, k, _ = s._fit(); x, y = float((k * X).sum()), float((k * Y).sum()); return x, y, math.sqrt(float((k * ((X - x) ** 2 + (Y - y) ** 2)).sum()))

    def _seen_that_side(s, x, y):
        """it has measured on this side of the best place, half a metre away, and found less"""
        bx, by, _ = s.best; u, v = x - bx, y - by; return any((d := math.hypot(p[0] - bx, p[1] - by)) > .4 and (p[0] - bx) * u + (p[1] - by) * v > .6 * d * math.hypot(u, v) for p in s.at)

    def next(s, at, way=lambda x, y: 0.):
        """where to measure next: where there should be much gas, and not where it has been. way(x, y): the effort to get there, or None
        if it cannot. None when nowhere it can reach there should be more than it has found already"""
        X, Y, k, c = s._fit(); keep = np.argsort(k)[-150:]; X, Y, k, c = X[keep], Y[keep], k[keep] / k[keep].sum(), c[keep]; gx, gy = float((k * X).sum()), float((k * Y).sum())
        out = [(at[0] + r * math.cos(a), at[1] + r * math.sin(a)) for r in (.35, .6, .9, 1.3) for a in np.arange(0, 2 * math.pi, math.pi / 8)] + [(gx + r * math.cos(a), gy + r * math.sin(a)) for r in (0., .35) for a in np.arange(0, 2 * math.pi, math.pi / 4)]; top = None
        for x, y in out:
            new = min(math.hypot(x - p[0], y - p[1]) for p in s.at)
            far = way(x, y) if new >= .2 else None
            if far is None: continue
            f = s._shape(X, Y, x, y); v = (f * c).sum(1); m = float(k @ v); unsure = math.sqrt(float(k @ (v - m) ** 2)); worth = m + .8 * unsure + .8 * min(new, .8) - .1 * max(far, math.hypot(x - at[0], y - at[1]))
            if len(s.at) > 6 and (m + 1.5 * unsure < s.best[2] + MORE and s._seen_that_side(x, y) or math.hypot(x - s.best[0], y - s.best[1]) > AROUND): continue
            if top is None or worth > top[0]: top = worth, x, y
        return top and top[1:]
