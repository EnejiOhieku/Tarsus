"""Gas in the simulated air, and the MQ-4 sensor that smells it. Everything here is ASSUMED: it behaves like a small leak, no real one was measured.

A leak gives a steady cloud that thins out with distance, drifts with the wind and comes in puffs. Walls do not stop it.
"""
import math
import numpy as np
from tarsus_core import C

# world: where the gas comes out (m), ppm it gives at 1 m without wind, wind (m/s, in world axes). In the pipe the cloud is as wide as the pipe
LEAKS = {'pipeline': ((-1.2, 2.16, .17), 1100., (.10, -.16)), 'pipe': ((.46, 2.15, .75), 1500., (0., -.10))}
SPREAD = .12                     # m2/s: how fast air movements spread it
AIR_KOHM = 150.                  # the sensor in clean air
NOISE = .006                     # V
RISE, FALL = 3., 14.             # s: a real one is quick to notice gas and slow to forget it
COLD, WARM_UP = .88, 16.         # a cold sensor conducts too well; s


def cloud(at, source, strength, wind=(0., 0.)):
    """ppm on average at a place: the steady cloud of a point source in moving air"""
    d = np.asarray(at, float) - source; r = float(np.linalg.norm(d)); u = math.hypot(*wind); along = (d[0] * wind[0] + d[1] * wind[1]) / u if u else 0.
    return strength / (r + .08) * math.exp(-u / (2 * SPREAD) * max(0., r - along))


class Air:
    """leaks: [(place, strength, wind)]"""
    def __init__(s, leaks, rng): s.leaks, s.rng, s.puff = list(leaks), rng, 0.
    def ppm(s, at, dt):
        s.puff += -s.puff * dt / 1.5 + .45 * math.sqrt(2 * dt / 1.5) * s.rng.standard_normal()           # it swells and fades within seconds
        return sum(cloud(at, *l) for l in s.leaks) * math.exp(s.puff - .1)


class MQ4:
    """its output voltage, with the load resistor of the main board"""
    def __init__(s, rng): s.rng, s.age, s.ratio = rng, 0., 1.
    def volts(s, ppm, dt):
        want = C.tc_gas_ratio(float(ppm)); s.age += dt; s.ratio *= (want / s.ratio) ** min(1., dt / (RISE if want < s.ratio else FALL)); ohm = AIR_KOHM * s.ratio * (1 - COLD * math.exp(-s.age / WARM_UP))
        return min(5., max(0., 5 * 25 / (25 + ohm) + NOISE * s.rng.standard_normal()))
