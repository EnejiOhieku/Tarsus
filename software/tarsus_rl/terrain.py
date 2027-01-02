"""Rough ground for the simulated robot: a height field, made new from a kind, a difficulty and a seed.

    h = make('steps', .6, np.random.default_rng(1))        metres, [y, x] on GRID, flat around the start

Sizes are chosen for this robot: it lifts a foot 35 mm at most, and its belly hangs 14 to 64 mm above the ground.
"""
import math
import mujoco, numpy as np

CELL = 0.01                                     # m
X, Y = (-1.6, 1.6), (-1.0, 3.8)                 # m, the field; the robot starts at 0, 0 and looks along +Y
NX, NY = round((X[1] - X[0]) / CELL) + 1, round((Y[1] - Y[0]) / CELL) + 1
GX, GY = np.meshgrid(np.linspace(*X, NX), np.linspace(*Y, NY))
TOP = 1.0                                       # m, the largest height difference a field can hold
KINDS = ('hills', 'rough', 'stones', 'steps', 'slope', 'ditches', 'rubble', 'pipes', 'tube')        # to train on. There are also 'flat' and 'bank'


def _noise(rng, size):
    """smooth noise with bumps about size metres wide, within about -1..1"""
    ny, nx = math.ceil((Y[1] - Y[0]) / size) + 3, math.ceil((X[1] - X[0]) / size) + 3; g = rng.uniform(-1, 1, (ny, nx)); u, v = (GX - X[0]) / size, (GY - Y[0]) / size
    i, j = u.astype(int), v.astype(int); a, b = u - i, v - j; a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)
    return (g[j, i] * (1 - a) + g[j, i + 1] * a) * (1 - b) + (g[j + 1, i] * (1 - a) + g[j + 1, i + 1] * a) * b


def make(kind, level, rng):
    """level 0 is flat, 1 is about what the legs can just do"""
    h = np.zeros((NY, NX))
    if kind == 'hills': h = .05 * level * _noise(rng, rng.uniform(.35, .6))
    elif kind == 'rough': h = .022 * level * _noise(rng, rng.uniform(.06, .12)) + .015 * level * _noise(rng, .3)
    elif kind == 'stones':                      # flat blocks lying around
        for _ in range(round(60 + 90 * level)):
            x, y, a, b, t = rng.uniform(*X), rng.uniform(*Y), rng.uniform(.03, .10), rng.uniform(.03, .10), rng.uniform(0, math.pi); u, v = (GX - x) * math.cos(t) + (GY - y) * math.sin(t), -(GX - x) * math.sin(t) + (GY - y) * math.cos(t)
            inside = (abs(u) < a) & (abs(v) < b); h[inside] = np.maximum(h[inside], rng.uniform(.3, 1) * .032 * level)
    elif kind == 'steps':                       # stairs up, a landing, stairs down, a little askew
        run, t = rng.uniform(.16, .30), rng.uniform(-.25, .25); s = GY * math.cos(t) + GX * math.sin(t) - .35; n = np.floor(s / run) + 1; up = rng.integers(3, 7); h = .028 * level * np.clip(np.where(n <= up, n, 2 * up + 2 - n), 0, up) * rng.choice([1, 1, -1])
    elif kind == 'slope':                       # up, down or across, and it begins gently
        a, t = math.radians(14) * level, rng.choice([0, 0, math.pi, math.pi / 2, -math.pi / 2]) + rng.uniform(-.4, .4); u = GY * math.cos(t) + GX * math.sin(t); foot = np.maximum(0, u - .3) + np.minimum(0, u + .3) if abs(math.sin(t)) < .5 else u * np.clip((np.hypot(GX, GY) - .24) / .66, 0, 1)
        h = np.clip(math.tan(a) * foot, -.45, .45) + .006 * level * _noise(rng, .1)
    elif kind == 'bank':                        # a slope behind a short steep bank, up to 9 cm high. This was 'slope' until January 2027, by mistake
        a, t = math.radians(14) * level, rng.choice([0, 0, math.pi, math.pi / 2, -math.pi / 2]) + rng.uniform(-.4, .4); h = math.tan(a) * np.maximum(0, GY * math.cos(t) + GX * math.sin(t) + .1) if abs(math.sin(t)) < .5 else math.tan(a) * (GY * math.cos(t) + GX * math.sin(t))
        h = np.clip(h, -.45, .45) + .006 * level * _noise(rng, .1)
    elif kind == 'ditches':
        for y in np.arange(.35, Y[1], rng.uniform(.22, .4)): w, t = rng.uniform(.02, .055) * (.4 + .6 * level), rng.uniform(-.3, .3); h[abs((GY - y) * math.cos(t) + GX * math.sin(t)) < w / 2] = -.035 * level
    elif kind == 'rubble': h = .6 * make('stones', level, rng) + .6 * make('rough', level, rng) + .5 * make('hills', level, rng)
    elif kind == 'pipes':                       # pipes and cables across the way
        for y in np.arange(.40, Y[1], rng.uniform(.22, .5)):
            r, t = rng.uniform(.006, .021) * (.3 + .7 * level), rng.uniform(-.5, .5); d = abs((GY - y) * math.cos(t) + GX * math.sin(t)); on = d < r; h[on] = np.maximum(h[on], (r + np.sqrt(np.maximum(0, r * r - d * d)))[on])
        h += .4 * make('rough', level * rng.uniform(0, 1), rng)
    elif kind == 'tube':                        # inside a pipe: the way is a trough with weld seams and dirt. Narrow is hard
        R, t, x0 = .75 - .25 * level * rng.uniform(.5, 1), rng.uniform(-.06, .06), rng.uniform(-.05, .05) * level; u = (GX - x0) * math.cos(t) - GY * math.sin(t); v = GX * math.sin(t) + GY * math.cos(t); u = np.clip(abs(u), 0, .8 * R); h = R - np.sqrt(R * R - u * u)
        for y in np.arange(rng.uniform(.3, .8), Y[1], rng.uniform(.4, 1.2)): h[abs(v - y) < .009] += .007 * level
        h += .006 * level * np.maximum(0, _noise(rng, .05)) + .004 * level * _noise(rng, .15)
    elif kind != 'flat': raise ValueError(kind)
    k = np.clip((np.hypot(GX, GY) - .24) / .10, 0, 1); start = h[round(-Y[0] / CELL), round(-X[0] / CELL)]       # the robot stands up on level ground
    return (h - start) * k


def height(h, x, y):
    """between the grid points; outside the field it goes on level"""
    u, v = np.clip((np.asarray(x) - X[0]) / CELL, 0, NX - 1.001), np.clip((np.asarray(y) - Y[0]) / CELL, 0, NY - 1.001); i, j = u.astype(int), v.astype(int); a, b = u - i, v - j
    return (h[j, i] * (1 - a) + h[j, i + 1] * a) * (1 - b) + (h[j + 1, i] * (1 - a) + h[j + 1, i + 1] * a) * b


def add_field(spec):
    """puts a height field in place of the floor"""
    f = spec.geom('floor'); spec.add_hfield(name='ground', nrow=NY, ncol=NX, userdata=np.zeros(NX * NY), size=[(X[1] - X[0]) / 2, (Y[1] - Y[0]) / 2, TOP, .1])
    f.type = mujoco.mjtGeom.mjGEOM_HFIELD; f.hfieldname = 'ground'; f.pos = [sum(X) / 2, sum(Y) / 2, -TOP / 2]


def fill(model, h):
    """call before mj_forward. Needs a new upload where the model is drawn"""
    model.hfield_data[:] = np.clip(h / TOP + .5, 0, 1).ravel()
