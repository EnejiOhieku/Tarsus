"""Places to walk around in, at real size: the robot is 30 cm wide and starts at 0, 0 looking along +Y. For robot.py --world.

pipeline      a gas station: big pipes, numbered valves, a gauge to read, a leak, a tank, low pipes to climb, gravel
pipe          inside a gas pipe of 107 cm, with weld seams, metre marks, rust, a crack, a puddle and a bend
construction  soil heaps, a trench with planks over it, bricks, steel bars, scaffolding, a site office, a mixer, cones
parlour       sofa to walk under, rug, coffee table, television, toys, and a kitchen through the doorway
warehouse     numbered racks, pallets, boxes, a ramp, a forklift, drums, a loading door, a charging place
garden        uneven grass, stepping stones, a hose, logs, pots, a pond, a shed, a tree, a bench, vegetables

Cones, balls, bricks and boxes that look loose are loose. Everything is made up; nothing copies a real place. The surfaces are drawn
in looks.py. Things to try in each place are in ../tarsus_lair/ideas.py, and robot.py prints them.
"""
import math
import mujoco, numpy as np
import looks

LIGHT = {'pipe': .12}            # share of the light left in places that are dark
NAMES = ('pipeline', 'pipe', 'construction', 'parlour', 'warehouse', 'garden')
G, TEX, MARK, BUILTIN = mujoco.mjtGeom, mujoco.mjtTexture, mujoco.mjtMark, mujoco.mjtBuiltin
YELLOW, RED, GREY, STEEL, WOOD, WHITE, DARK, ORANGE = (.93, .73, .12), (.75, .16, .13), (.50, .52, .54), (.66, .69, .72), (.58, .40, .24), (.92, .91, .88), (.16, .17, .19), (.95, .42, .10)
HALF, CELL = 3.0, .03            # m, uneven ground reaches this far each way
AXIS = np.arange(-HALF, HALF + CELL / 2, CELL); GX, GY = np.meshgrid(AXIS, AXIS)


FREE = dict(contype=0, conaffinity=0)          # only to look at
REACH = .42                      # m: nothing of the robot comes this high


def shade(color, k): return [min(1, c * k) for c in color]


def turned(yaw=0., pitch=0., roll=0.):
    """degrees; first roll about X, then pitch about Y, then yaw about Z"""
    q = np.array([1., 0, 0, 0])
    for axis, a in (((0, 0, 1), yaw), ((0, 1, 0), pitch), ((1, 0, 0), roll)): p, r = np.zeros(4), np.zeros(4); mujoco.mju_axisAngle2Quat(p, np.array(axis, float), math.radians(a)); mujoco.mju_mulQuat(r, q, p); q = r
    return q.tolist()


class Place:
    def __init__(s, spec, seed): s.spec, s.w, s.rng, s.n, s.looks = spec, spec.worldbody, np.random.default_rng(seed), 0, np.random.default_rng(seed + 1000)

    # shapes, all with half sizes in metres. to: the body they belong to, else the world
    def _add(s, type_, pos, size, color, to=None, **k):
        if isinstance(color, str): k['material'], color = color, (1, 1, 1)
        if to is None and pos[2] - (max(size) if type_ != G.mjGEOM_BOX or 'quat' in k and list(k['quat']) != [1, 0, 0, 0] else size[2]) > REACH: k.update(FREE)
        return (to or s.w).add_geom(type=type_, pos=pos, size=list(size) + [0] * (3 - len(size)), rgba=[*color, 1], group=2, **{'friction': [.8, .005, .0001], **k})
    def box(s, pos, size, color, quat=(1, 0, 0, 0), **k): return s._add(G.mjGEOM_BOX, pos, size, color, quat=list(quat), **k)
    def rod(s, a, b, r, color, **k):
        """a cylinder from a to b"""
        if isinstance(color, str): k['material'], color = color, (1, 1, 1)
        if 'to' not in k and min(a[2], b[2]) - r > REACH: k.update(FREE)
        return (k.pop('to', None) or s.w).add_geom(type=G.mjGEOM_CYLINDER, fromto=[*a, *b], size=[r, 0, 0], rgba=[*color, 1], group=2, friction=[.8, .005, .0001], **k)
    def ball(s, pos, r, color, **k): return s._add(G.mjGEOM_SPHERE, pos, [r], color, **k)
    def path(s, points, r, color):
        """a bent pipe, hose or cable"""
        for a, b in zip(points, points[1:]): s.rod(a, b, r, color)
        for p in points[1:-1]: s.ball(p, r, color)

    def loose(s, pos, yaw=0.):
        """a body that can be pushed. Give its shapes a mass"""
        s.n += 1; b = s.w.add_body(name=f'loose_{s.n}', pos=pos, quat=turned(yaw)); b.add_freejoint(); return b
    def cone(s, x, y, z=0.):
        b = s.loose([x, y, z + .002]); s.box([0, 0, .006], [.06, .06, .006], ORANGE, to=b, mass=.12)
        for i in range(6): r = .042 * (1 - i / 6.6); s.rod((0, 0, .012 + .028 * i), (0, 0, .012 + .028 * (i + 1)), r, WHITE if i in (2, 4) else ORANGE, to=b, mass=.02, **({} if i in (1, 4) else dict(contype=0, conaffinity=0)))
    def brick(s, x, y, z=0., yaw=0., loose=True):
        c = s.rng.uniform(.9, 1.1) * np.array([.62, .27, .19]); size = [.1, .05, .03]
        if loose: s.box([0, 0, .031], size, c.tolist(), to=s.loose([x, y, z], yaw), mass=.9)            # hollow, lighter than a solid one
        else: s.box([x, y, z + .03], size, c.tolist(), quat=turned(yaw))

    # looks
    def paint(s, name, a, b, look='checker', size=1., speckle=0.):
        t = s.spec.add_texture(name=name, type=TEX.mjTEXTURE_2D, builtin=getattr(BUILTIN, 'mjBUILTIN_' + look.upper()), rgb1=a, rgb2=b, width=512, height=512, mark=MARK.mjMARK_RANDOM if speckle else MARK.mjMARK_NONE, markrgb=[c * .7 for c in a], random=speckle)
        m = s.spec.add_material(name=name, texuniform=True, texrepeat=[1 / size, 1 / size], reflectance=0.); m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = t.name; return name
    def picture(s, name, a, size=None):
        """a surface from looks.py. size: metres after which it repeats; None: once over the whole shape"""
        h, w = a.shape[:2]; t = s.spec.add_texture(name=name, type=TEX.mjTEXTURE_2D, width=w, height=h, nchannel=3); t.data = a.tobytes()
        m = s.spec.add_material(name=name, texuniform=size is not None, texrepeat=[1 / size] * 2 if size else [1, 1], reflectance=0., specular=.15, shininess=.2); m.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name; return name
    def look(s, name, *a, size=None, **k):
        """the material of that name, drawn the first time it is needed: look('planks', color, size=1.2)"""
        key = f'{name}{a}{k}{size}'
        if not any(m.name == key for m in s.spec.materials): f = getattr(looks, name); s.picture(key, f(*(() if name in ('sign', 'warning', 'dial', 'clock', 'stripes') else (s.looks,)), *a, **k), size)
        return key
    def panel(s, x, y, z, facing, w, h, look, t=.004, **k):
        """an upright plate of w x h. facing: degrees, 0 looks along +X, 90 along +Y"""
        a = math.radians(facing); q = np.zeros(4); mujoco.mju_mat2Quat(q, np.stack([[-math.sin(a), math.cos(a), 0], [0, 0, 1], [math.cos(a), math.sin(a), 0]], 1).ravel()); return s.box([x, y, z], [w / 2, h / 2, t], look, q.tolist(), **{**FREE, **k})
    def flat(s, x, y, w, h, look, yaw=0., z=.0008): return s.box([x, y, z], [w / 2, h / 2, .0004], look, turned(yaw), **FREE)
    def spill(s, x, y, a, b, color, z=.001, yaw=0.):
        for i, (u, v, k) in enumerate(((0, 0, 1), (.5, .2, .6), (-.4, .35, .5), (.1, -.5, .55))): c, q = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); s._add(G.mjGEOM_CYLINDER, [x + a * u * c - b * v * q, y + a * u * q + b * v * c, z], [k * (a + b) / 2, .0006], color, **FREE)
    def turf(s, x, y, n, spread, color=(.35, .50, .20)):
        for _ in range(n): u, v = x + s.rng.normal(0, spread), y + s.rng.normal(0, spread); z = s.at(u, v) if hasattr(s, 'h') and max(abs(u), abs(v)) < HALF else 0; s.rod((u, v, z - .01), (u + s.rng.uniform(-.02, .02), v + s.rng.uniform(-.02, .02), z + s.rng.uniform(.03, .09)), .0025, shade(color, s.rng.uniform(.8, 1.3)), **FREE)
    def barrel(s, x, y, color, r=.15, h=.44, label=None, facing=-90, z=0.):
        s.rod((x, y, z), (x, y, z + h), r, color); [s.rod((x, y, z + h * k - .006), (x, y, z + h * k + .006), r * 1.03, shade(color, .8)) for k in (.03, .34, .67, .985)]; a = math.radians(facing); label and s.panel(x + (r * 1.04) * math.cos(a), y + (r * 1.04) * math.sin(a), z + h * .5, facing, r * .9, r * .6, label)
    def floor(s, material): f = s.spec.geom('floor'); f.material = material; return f
    def ground(s, h, material):
        """uneven ground in place of the floor, flat where the robot starts. h on GX, GY"""
        k = np.clip((np.hypot(GX, GY) - .26) / .14, 0, 1); h = (h - h[len(AXIS) // 2, len(AXIS) // 2]) * k; f = s.floor(material); s.h = h
        s.spec.add_hfield(name='place', nrow=len(AXIS), ncol=len(AXIS), userdata=np.clip(h + .5, 0, 1).ravel(), size=[HALF, HALF, 1., .1]); f.type, f.hfieldname, f.pos = G.mjGEOM_HFIELD, 'place', [0, 0, -.5]; k0 = np.clip(h + .5, 0, 1); low, high = k0.min(), k0.max()
        if high - low < 1: s.spec.hfield('place').size = [HALF, HALF, max(1e-3, high - low), .1]; f.pos = [0, 0, low - .5]           # MuJoCo stretches the data to 0..1
        edge = float(np.median(np.concatenate([h[0], h[-1], h[:, 0], h[:, -1]]))); far = 2.; name = f.material
        for x, y, a, b in ((0, 1, HALF + far, far / 2), (0, -1, HALF + far, far / 2), (1, 0, far / 2, HALF), (-1, 0, far / 2, HALF)): s.box([x * (HALF + far / 2), y * (HALF + far / 2), edge - .5], [a, b, .5], (1, 1, 1), material=name)          # the ground goes on. At its end the robot would fall out of the world
    def at(s, x, y): return float(s.h[round((y + HALF) / CELL), round((x + HALF) / CELL)])
    def noise(s, size):
        n = math.ceil(2 * HALF / size) + 3; g = s.rng.uniform(-1, 1, (n, n)); u, v = (GX + HALF) / size, (GY + HALF) / size; i, j = u.astype(int), v.astype(int); a, b = u - i, v - j; a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)
        return (g[j, i] * (1 - a) + g[j, i + 1] * a) * (1 - b) + (g[j + 1, i] * (1 - a) + g[j + 1, i + 1] * a) * b
    def sky(s, top, low): t = s.spec.texture('sky'); t.builtin, t.rgb1, t.rgb2 = BUILTIN.mjBUILTIN_GRADIENT, top, low
    def wall(s, a, b, height, look, thick=.03, doors=()):
        """along x or y from a to b. doors: where from and to, along the way"""
        a, b = np.array(a, float), np.array(b, float); L = np.linalg.norm(b - a); d = (b - a) / L; at = 0.
        for lo, hi in [*sorted(doors), (L, L)]:
            if lo - at > .01: m = a + d * (at + lo) / 2; s.box([*m, height / 2], [*(abs(d) * (lo - at) / 2 + abs(d[::-1]) * thick), height / 2], look)
            at = hi
    def walls(s, x0, x1, y0, y1, height, color, thick=.03):
        for p, q in (((x0, (y0 + y1) / 2), (thick, (y1 - y0) / 2)), ((x1, (y0 + y1) / 2), (thick, (y1 - y0) / 2)), (((x0 + x1) / 2, y0), ((x1 - x0) / 2, thick)), (((x0 + x1) / 2, y1), ((x1 - x0) / 2, thick))): s.box([*p, height / 2], [*q, height / 2], color)


def pipeline(p):
    p.sky((.40, .60, .84), (.86, .90, .94)); p.ground(.006 * p.noise(.07) + .008 * p.noise(.35), p.look('pebbles', (.60, .58, .55), n=5200, big=6, even=.16, size=.6)); blue = (.16, .34, .54); grey = p.look('concrete', size=.8)
    def wheel(x, y, z, r=.11):
        """a hand wheel on its stem"""
        p.rod((x, y, z), (x, y, z + .16), .012, STEEL); n = 14; ring = [(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n), z + .16) for i in range(n + 1)]; p.path(ring, .009, RED)
        for i in (0, 5, 9): p.rod((x, y, z + .16), ring[i], .006, RED)
    def run(a, b, r, color, joints=()):
        """a pipe with bolted flanges at these shares of its length"""
        p.rod(a, b, r, color); a, b = np.array(a), np.array(b); d = (b - a) / np.linalg.norm(b - a); u = np.cross(d, [0, 0, 1.])
        for t in joints:
            for o in (-.014, .014): c = a + t * (b - a) + o * d; p.rod(c - .011 * d, c + .011 * d, r * 1.45, STEEL)
            c = a + t * (b - a)
            for i in range(8): w = r * 1.27 * (math.cos(math.pi * i / 4) * u + math.sin(math.pi * i / 4) * np.array([0, 0, 1.])); p.rod(c + w - .033 * d, c + w + .033 * d, .008 if r > .1 else .005, DARK, **FREE)
    def pad(x, y, a, b, z=.02): p.box([x, y, z - .06], [a, b, .06 + abs(p.at(x, y))], grey)
    # the main pipe comes from the left, crosses overhead and goes on along the right
    run((-3, 1.5, .42), (1.1, 1.5, .42), .11, YELLOW, (.25, .62)); p.ball((1.1, 1.5, .42), .11, YELLOW); run((1.1, 1.5, .42), (1.1, -3, .42), .11, YELLOW, (.3, .7))
    for x, y in ((-2.3, 1.5), (-.9, 1.5), (.75, 1.5), (1.1, .2), (1.1, -1.6)): p.box([x, y, .15], [.05, .05, .15], grey); p.box([x, y, .30], [.075, .075, .012], STEEL); p.box([x, y, .012], [.12, .12, .012 + abs(p.at(x, y))], grey)
    for x, y, a, text in ((-1.55, 1.388, -90, 'GAS  >'), (.35, 1.388, -90, 'GAS  >'), (.988, -.6, 180, 'GAS  >')): p.panel(x, y, .42, a, .22, .075, p.look('sign', text, (.96, .80, .12), shape=(3, 1), edge=False), .002)
    p.box([-.4, 1.5, .42], [.10, .15, .15], blue); wheel(-.4, 1.5, .55, .13); p.panel(-.4, 1.346, .44, -90, .10, .07, p.look('sign', 'V1', WHITE), .002)
    # two thinner ones on low feet, with valves; one flange leaks
    for y, c in ((2.2, STEEL), (2.45, YELLOW)):
        run((-3, y, .16), (3, y, .16), .05, c, (.3, .55, .8))
        for x in (-2, -.7, .7, 2): p.box([x, y, .055], [.03, .05, .055], GREY)
    for x, y, t in ((.2, 2.2, 'V2'), (-1.4, 2.45, 'V3')): p.ball((x, y, .16), .075, blue); wheel(x, y, .2, .08); p.panel(x + .12, y - .055, .17, -90, .08, .055, p.look('sign', t, WHITE), .002)
    p.spill(-1.2, 2.12, .20, .13, (.13, .11, .09), p.at(-1.2, 2.12) + .006); [p.ball((-1.2 + .01 * i, 2.16, .095 - .03 * i), .006, (.16, .13, .10), **FREE) for i in range(3)]; p.rod((-1.2, 2.2, .105), (-1.2, 2.19, .16), .053, (.30, .20, .13), **FREE)
    # low ones across the way, 20 to 34 mm thick, to climb
    for y, r, t in ((.62, .010, .05), (.86, .013, -.08), (1.12, .017, .03)): run((-.9, y - t, r + p.at(0, y)), (.75, y + t, r + p.at(0, y)), r, (.80, .55, .15) if r < .015 else STEEL)
    # a gauge to read: 6 bar
    p.rod((.62, .35, 0), (.62, .35, .34), .012, STEEL); p.rod((.62, .335, .36), (.62, .365, .36), .058, DARK); p.panel(.62, .333, .36, -90, .108, .108, p.look('dial', 6.), .001); p.rod((.62, .35, .05), (.90, .35, .05), .008, STEEL); p.rod((.90, .35, .05), (1.02, .35, .33), .008, STEEL)
    # cabinet with lamps, a drum store, a tank with a ladder, a pump
    pad(-1.7, .2, .34, .26); p.box([-1.7, .2, .33], [.22, .14, .32], (.72, .75, .70)); p.panel(-1.477, .2, .44, 0, .13, .13, p.look('warning')); p.box([-1.476, .2, .30], [.003, .10, .002], DARK); p.panel(-1.476, .2, .56, 0, .16, .05, p.look('sign', 'Panel 4', WHITE, shape=(3, 1)))
    for i, c in enumerate((RED, (.15, .70, .25), (.95, .75, .15))): p.ball((-1.476, .13 + .07 * i, .24), .012, c, **FREE)
    p.path([(-1.7, .34, .02), (-1.7, .9, .02), (-1.55, 1.42, .02), (-1.55, 1.48, .30)], .008, DARK)
    pad(-2.15, -1.75, .60, .60); p.rod((-2.15, -1.75, .1), (-2.15, -1.75, 1.25), .46, (.86, .87, .86)); [p.rod((-2.15, -1.75, z - .012), (-2.15, -1.75, z + .012), .47, STEEL) for z in (.12, .5, .88, 1.24)]; p.panel(-1.675, -1.75, .80, 0, .34, .17, p.look('sign', 'Tank 1', WHITE)); p.panel(-1.675, -1.75, .60, 0, .13, .13, p.look('warning'))
    for y in (-1.31, -1.19): p.rod((-2.15 + .0, y - .0, .02), (-2.15, y, 1.4), .010, YELLOW) if y > -1.25 else p.rod((-2.31, -1.19, .02), (-2.31, -1.19, 1.4), .010, YELLOW)
    for i in range(9): z = .12 + .14 * i; p.rod((-2.31, -1.19, z), (-2.15, -1.19, z), .007, YELLOW)
    pad(1.98, .75, .34, .52); p.rod((1.98, .35, .20), (1.98, .80, .20), .13, blue); [p.rod((1.98, .40 + .045 * i, .20), (1.98, .41 + .045 * i, .20), .145, shade(blue, .8)) for i in range(9)]; p.rod((1.98, .80, .20), (1.98, .98, .20), .035, STEEL); p.rod((1.98, .98, .20), (1.98, 1.14, .20), .16, (.30, .52, .34)); p.rod((1.98, 1.06, .2), (1.98, 1.06, .42), .045, (.30, .52, .34)); run((1.98, 1.06, .42), (1.98, 2.45, .42), .045, (.30, .52, .34), (.2,)); p.rod((1.98, 2.45, .42), (1.98, 2.45, .16), .045, (.30, .52, .34)); [p.box([1.98, y, .06], [.12, .03, .05], DARK) for y in (.42, .72, 1.06)]; p.panel(1.834, .60, .20, 180, .12, .06, p.look('sign', 'Pump 2', WHITE), .001)
    for i, (x, y, c) in enumerate(((1.65, -2.3, blue), (2.0, -2.35, blue), (1.85, -2.0, (.70, .20, .16)))): p.barrel(x, y, c, label=p.look('warning') if i == 2 else None, facing=100)
    # fence with one gap, on the left, and signs
    gap = 7
    for i in range(13):
        for x, y in ((-2.9, -2.9 + .48 * i), (2.9, -2.9 + .48 * i), (-2.9 + .48 * i, 2.9)): p.rod((x, y, -.05), (x, y, .75), .014, STEEL)
    for z in (.05, .15, .25, .35, .45, .55, .65, .73):
        p.rod((-2.9, -2.9, z), (-2.9, -2.9 + .48 * gap, z), .004, STEEL); p.rod((-2.9, -2.9 + .48 * (gap + 1), z), (-2.9, 2.9, z), .004, STEEL); p.rod((2.9, -2.9, z), (2.9, 2.9, z), .004, STEEL); p.rod((-2.9, 2.9, z), (2.9, 2.9, z), .004, STEEL)
    p.panel(.3, 2.88, .54, -90, .34, .22, p.look('sign', 'No smoking\nNo open fire', (.93, .93, .91), (.72, .12, .10), (3, 2))); p.panel(-2.88, -.6, .54, 0, .20, .20, p.look('warning')); p.panel(2.88, .3, .54, 180, .34, .17, p.look('sign', 'Gas station 7', (.13, .33, .56), WHITE))
    [p.cone(x, y, p.at(x, y)) for x, y in ((-.55, .35), (-.75, -.55), (.55, -.9))]
    for x, y in ((-2.6, 1.0), (-2.5, 2.7), (2.6, -.9), (-1.1, -2.5), (2.5, 2.7), (.4, -2.4), (-2.7, .1)): p.turf(x, y, 16, .10, (.45, .52, .24))


def pipe(p):
    """36 long planks in a circle. The robot walks on the lowest ones"""
    R, n, color = .535, 36, (.52, .47, .42); p.sky((.05, .05, .06), (.02, .02, .02)); f = p.spec.geom('floor'); f.pos = [0, 0, -.12]; f.rgba = [.1, .1, .1, 1]; w = R * math.tan(math.pi / n) + .002
    metal = looks.rust(p.looks); wall = [p.picture(f'wall{i}', np.ascontiguousarray(np.roll(metal, -round(512 * i / 12), 1)), 2 * w * 12) for i in range(12)]          # the rust goes on from plank to plank
    mark = lambda t: p.look('sign', t, (.90, .90, .86), edge=False, shape=(3, 2))
    way = np.array([(0, -.9), (0, 2.0), (-.12, 2.6), (-.40, 3.2), (-.85, 3.75), (-3.0, 5.6)]); d = np.diff(way, axis=0); yaws = np.degrees(np.arctan2(d[:, 1], d[:, 0])) - 90; bend = np.tan(np.radians(np.concatenate([[0], np.diff(yaws), [0]])) / 2)
    for a, b, yaw, first, last, tone in zip(way, way[1:], yaws, bend, bend[1:], (1, .97, 1, .97, 1)):
        ahead = (b - a) / np.linalg.norm(b - a); right = np.array([ahead[1], -ahead[0]]); length = np.linalg.norm(b - a)
        for i in range(n):              # each plank is cut to length so that the bend closes
            t = 2 * math.pi * i / n; o = (R + .008) * math.sin(t); y0, y1 = -o * first - .004, length + o * last + .004; at = a + ahead * (y0 + y1) / 2 + right * o; k = tone * (1 + .03 * (-1) ** i)
            p.box([*at, R - (R + .008) * math.cos(t)], [w, (y1 - y0) / 2, .008], (1, 1, 1), turned(yaw, -math.degrees(t)), material=wall[i % 12]).rgba = [k, k, k, 1]
    def ring(x, y, yaw, up, half, color, part=range(-6, 7), **k):
        for i in part: t = 2 * math.pi * i / n; r = R - up / 2 + .002; o = r * math.sin(t); c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); p.box([x + o * c, y + o * s, R - r * math.cos(t)], [w, half, up / 2], color, turned(yaw, -math.degrees(t)), **k)
    for y in (.6, 1.2, 1.8): ring(0, y, 0, .006, .006, (.30, .28, .27)); ring(0, y, 0, .003, .022, (.36, .33, .31), range(-18, 18), **FREE)                   # weld seams
    end = lambda k: (way[-2] + k * (way[-1] - way[-2])).tolist(); ring(*end(.35), yaws[-1], .006, .006, (.30, .28, .27)); ring(*end(.7), yaws[-1], .006, .006, (.30, .28, .27)); s = p.rng
    for _ in range(26): x, y = s.uniform(-.16, .16), s.uniform(.75, 1.95); r = s.uniform(.006, .015); p.ball((x, y, R - math.sqrt(R * R - x * x) + r * .4), r, shade(color, s.uniform(.6, .9)))
    p.box([.05, 1.5, .012], [.05, .09, .012], (.35, .28, .2), turned(20)); b = p.loose([0, .95, .021]); p.ball((0, 0, 0), .02, YELLOW, to=b, mass=.02)
    # what an inspection finds: metre marks, a crack, a hole of a side pipe, a puddle, a lost spanner
    for k in range(1, 3): p.panel(-.405, k, R + .23, -50, .15, .10, mark(f'{k} m'))
    side = lambda deg, y, r: [-r * math.cos(math.radians(deg)), y, R + r * math.sin(math.radians(deg))]; crack = [side(20 - 5 * i, 1.42 + .035 * i + .018 * (-1) ** i, R - .004) for i in range(9)]; [p.rod(u, v, .0032, (.05, .04, .04), **FREE) for u, v in zip(crack, crack[1:])]; [p.rod(crack[i], side(12 - 5 * i, 1.40 + .035 * i, R - .004), .002, (.05, .04, .04), **FREE) for i in (2, 4, 6)]
    c = np.array([math.cos(math.radians(25)), 0, math.sin(math.radians(25))]); q = np.array([0, 2.15, R]) - np.array([.02, 0, 0]); p.rod(q + (R - .012) * c, q + (R + .02) * c, .095, (.02, .02, .02), **FREE); [p.rod(q + (R - .02) * c + .10 * np.array([-c[2] * math.cos(t), math.sin(t), c[0] * math.cos(t)]), q + (R - .02) * c + .10 * np.array([-c[2] * math.cos(t + .42), math.sin(t + .42), c[0] * math.cos(t + .42)]), .012, (.33, .30, .28), **FREE) for t in np.arange(0, 6.3, .42)]
    x, y = -.20, 2.75; p.box([x, y, .0105], [.13, .30, .0006], (.20, .24, .26), turned(yaws[2]), **FREE)
    x, y = -.62, 3.42; p.rod((x - .05, y - .05, .02), (x + .05, y + .05, .02), .008, STEEL); [p.box([x + .055 * k, y + .055 * k, .021], [.018, .022, .008], STEEL, turned(45)) for k in (-1, 1)]
    p.rod((.505, -.9, .70), (.505, 2., .70), .006, DARK); [p.box([.512, y, .70], [.012, .012, .014], (.7, .7, .7), **FREE) for y in np.arange(-.75, 2., .25)]; p.panel(R - .10, .55, .42, 225, .20, .10, p.look('sign', 'P7 section B', (.90, .90, .86), edge=False))
    for y in (0, 1.0, 2.0, 3.2, 4.4): p.w.add_light(pos=[-.4 if y == 3.2 else -1.6 if y > 4 else 0, y, .95], dir=[0, 0, -1], diffuse=[.42, .40, .36], castshadow=False, attenuation=[1, 0, .4], cutoff=90)


def construction(p):
    h = .010 * p.noise(.10) + .018 * p.noise(.5)
    for x, y, r, up in ((-1.4, 1.5, .75, .42), (1.7, 2.1, .6, .30), (-1.9, -1.2, .7, .25), (.75, 1.75, .28, .10)): h += up * np.exp(-((GX - x) ** 2 + (GY - y) ** 2) / (2 * (r / 2) ** 2))
    for x in (-.35, .10): h -= .016 * np.exp(-((GX - x - .12 * np.sin(GY * 1.3)) / .055) ** 2) * (GY < .95)                     # wheel tracks
    wet = ((GX - .9) / .30) ** 2 + ((GY + .75) / .20) ** 2 < 1; h[wet] -= .03
    trench = (abs(GY - 1.25 - .05 * np.sin(3 * GX)) < .11) & (GX > -.75) & (GX < 1.4); h[trench] -= .16; p.sky((.50, .64, .80), (.90, .89, .86)); p.ground(h, p.look('soil', size=1.3)); deck = p.look('planks', (.80, .62, .40), n=2, long=1, size=.4)
    p._add(G.mjGEOM_ELLIPSOID, [.9, -.75, float(np.median(p.h[wet])) + .004], [.30, .20, .012], (.35, .36, .36), **FREE)
    plank = lambda x, y, z, L, yaw, pitch=0.: p.box([x, y, z], [L, .10, .011], deck, turned(yaw, pitch)); z = max(p.at(0, 1.08), p.at(0, 1.42)) + .012; plank(0, 1.25, z, .30, 90); plank(.21, 1.25, z, .30, 90)
    line = [(x, 1.25 + .05 * math.sin(3 * x)) for x in np.linspace(-.70, 1.35, 9)]; p.path([(x, y, p.at(x, y) + .035) for x, y in line], .030, (.82, .40, .16))                       # the drain that is being laid
    # scaffolding with a deck on the right
    for x in (1.15, 1.95):
        for y in (.0, .9): p.rod((x, y, -.2), (x, y, 1.5), .021, STEEL); p.box([x, y, p.at(x, y)], [.07, .07, .012], WOOD); [p.box([x, y, z], [.03, .03, .022], (.45, .46, .48), turned(45)) for z in (.5, 1.1)]
    for z in (.5, 1.1, 1.4):
        for y in (0, .9): p.rod((1.05, y, z), (2.05, y, z), .021 if z < 1.2 else .015, STEEL)
        for x in (1.15, 1.95): p.rod((x, -.1, z), (x, 1., z), .021 if z < 1.2 else .015, STEEL)
    p.rod((1.15, 0, .1), (1.95, 0, 1.1), .018, STEEL); p.box([1.55, .45, 1.135], [.40, .52, .012], p.look('planks', (.80, .62, .40), n=4, long=1, size=.8)); p.panel(1.55, -.03, .80, -90, .36, .24, p.look('sign', 'Scaffold 2\nmax 200 kg', (.13, .48, .30), WHITE, (3, 2)))
    for x in (1.42, 1.62): p.rod((x, .97, .02), (x, .92, 1.35), .012, (.75, .62, .30))
    for i in range(8): p.rod((1.42, .966 - .005 * i, .14 + .15 * i), (1.62, .966 - .005 * i, .14 + .15 * i), .009, (.75, .62, .30))
    # bricks: a pallet, a wall being built, some loose ones
    p.box([-1.15, .1, .05 + p.at(-1.15, .1)], [.26, .2, .05], WOOD)
    for z in range(4):
        for i in range(2):
            for j in range(3): p.brick(-1.15 + (i - .5) * .21, .1 + (j - 1) * .11, .10 + p.at(-1.15, .1) + .062 * z, loose=z == 3 and j == 0)
    for row in range(6):
        for i in range(8 - row): p.brick(-.6 + .21 * i + .105 * (row % 2), 2.45, -.02 + .064 * row, loose=False)
        if row < 5: p.box([-.6 + .1 * (7 - row) + .0525 * (row % 2) * 2 - .0, 2.45, .011 + .064 * row + .0], [.1 * (7 - row), .046, .034], (.70, .68, .64), **FREE)
    p.box([-.05, 2.26, p.at(-.05, 2.26) + .035], [.13, .08, .035], (.25, .26, .28)); p.box([-.05, 2.26, p.at(-.05, 2.26) + .071], [.115, .065, .002], (.66, .65, .62), **FREE); p.rod((-.70, 2.38, 0), (-.70, 2.38, .55), .006, WOOD); p.rod((1.02, 2.38, 0), (1.02, 2.38, .55), .006, WOOD); p.rod((-.70, 2.385, .37), (1.02, 2.385, .37), .0015, WHITE)
    for x, y, a in ((.45, .45, 30), (-.5, .75, 70), (.5, .8, -20)): p.brick(x, y, p.at(x, y) + .012, a)
    # steel bars, 12 mm, to step over
    for i in range(5): y = .50 + .07 * i; p.rod((-.42 + .02 * i, y - .02, .008 + max(p.at(x, y) for x in np.arange(-.4, .4, .05))), (.38, y + .03, .008 + max(p.at(x, y) for x in np.arange(-.4, .4, .05))), .006, (.45, .30, .22))
    bag = p.look('cloth', (.80, .79, .74), size=.3)
    for x, y, z, a in ((-.95, -.7, .05, 4), (-.95, -1.02, .05, -3), (-.95, -.86, .15, 8)): z += p.at(-.95, -.86); p.box([x, y, z], [.20, .125, .045], bag, turned(a)); [p._add(G.mjGEOM_ELLIPSOID, [x + k * .19 * math.cos(math.radians(a)), y + k * .19 * math.sin(math.radians(a)), z], [.05, .125, .040], bag, quat=turned(a)) for k in (-1, 1)]; p.flat(x, y, .28, .16, p.look('sign', 'Cement\n25 kg', (.82, .81, .76), (.12, .34, .55), (7, 4), False), a, z + .0455)
    # an excavator at the big heap, a mixer, a barrow, timber, a shovel
    x, y, z, yellow = -2.25, .35, p.at(-2.25, .35), (.93, .66, .12); cab = p.look('sign', 'EX 18', yellow, edge=False)
    for k in (-.19, .19): p.box([x + k, y, z + .07], [.055, .30, .06], (.13, .13, .14)); [p.rod((x + k - .06, y + v, z + .07), (x + k + .06, y + v, z + .07), .045, (.32, .32, .34)) for v in (-.22, 0, .22)]
    p.box([x, y - .03, z + .17], [.17, .20, .03], (.22, .22, .24)); p.box([x, y - .10, z + .27], [.19, .20, .08], yellow); p.box([x - .09, y + .06, z + .46], [.09, .12, .14], (.35, .48, .55)); p.box([x - .09, y + .06, z + .61], [.10, .13, .012], yellow); [p.rod((x - .09 + a, y + .06 + b, z + .33), (x - .09 + a, y + .06 + b, z + .61), .009, DARK) for a in (-.09, .09) for b in (-.12, .12)]; p.panel(x + .193, y - .10, z + .28, 0, .22, .09, cab)
    arm = [(x + .10, y + .10, z + .30), (x + .14, y + .42, z + .68), (x + .20, y + .80, z + .62), (x + .22, y + .90, z + .30)]; [p.rod(a, b, r, yellow) for a, b, r in zip(arm, arm[1:], (.040, .036, .030))]; p.rod((x + .10, y + .20, z + .30), (x + .13, y + .38, z + .58), .014, STEEL); p.box([x + .22, y + .87, z + .24], [.10, .06, .05], (.30, .30, .32), turned(roll=-30))
    x, y = -.45, -1.95; z = p.at(x, y); p.rod((x, y - .06, z + .40), (x, y + .24, z + .52), .17, (.90, .45, .12)); p.rod((x, y + .24, z + .52), (x, y + .36, z + .57), .12, (.90, .45, .12)); [p.rod((x + a, y + b, z), (x + a * .6, y + .05, z + .36), .012, DARK) for a in (-.2, .2) for b in (-.15, .22)]; p.rod((x - .22, y - .16, z + .07), (x - .16, y - .16, z + .07), .07, DARK); p.rod((x + .16, y - .16, z + .07), (x + .22, y - .16, z + .07), .07, DARK)
    x, y = 1.75, -.55; z = p.at(x, y); green = (.20, .45, .28); p.box([x, y, z + .21], [.15, .20, .012], green); [p.box([x + a, y, z + .27], [.01, .20, .06], green, turned(pitch=b)) for a, b in ((-.165, -20), (.165, 20))]; p.box([x, y + .21, z + .27], [.16, .01, .06], green, turned(roll=-25)); p.box([x, y - .20, z + .26], [.16, .01, .05], green); p.rod((x - .025, y + .27, z + .085), (x + .025, y + .27, z + .085), .085, DARK); [(p.rod((x + a, y + .27, z + .085), (x + a, y - .55, z + .28), .010, STEEL), p.rod((x + a, y - .12, z), (x + a, y - .08, z + .2), .009, STEEL)) for a in (-.11, .11)]; p._add(G.mjGEOM_ELLIPSOID, [x, y, z + .26], [.12, .15, .05], (.72, .66, .52))
    for i in range(9): p.box([2.45 + .11 * (i % 3), .6, p.at(2.5, .6) + .03 + .055 * (i // 3)], [.045, .75, .022], p.look('wood', (.78, .60, .38), size=.6))
    x, y = -1.25, 1.15; z = p.at(x, y); p.rod((x, y, z - .05), (x + .10, y - .14, z + .50), .012, (.70, .52, .32)); p.box([x + .10, y - .14, z + .51], [.05, .012, .012], (.70, .52, .32))
    # the site office, a barrier, signs
    x, y = 2.05, -2.2; wall = p.look('ribs', (.24, .42, .60), size=1.2); p.box([x, y, .60], [.80, .42, .58], wall); p.box([x, y, 1.19], [.82, .44, .02], (.20, .34, .48)); p.panel(x - .42, y + .424, .48, 90, .34, .82, (.88, .89, .88)); p.panel(x + .30, y + .424, .72, 90, .50, .34, p.look('view')); p.panel(x - .05, y + .426, .72, 90, .16, .20, p.look('sign', 'Site\noffice', WHITE, shape=(4, 5))); p.box([x - .42, y + .54, .05], [.22, .12, .05], STEEL)
    for x in (.6, 1.5): p.rod((x, -1.2, -.1), (x, -1.2, .62), .02, GREY)
    for i in range(9): p.box([.6 + .1125 * i, -1.2, .52], [.05625, .012, .07], RED if i % 2 else WHITE)
    for x, y, a, t in ((-1.02, .92, -60, 'Danger\ndeep trench'), (.95, -.25, 200, 'Helmets\non site')): z = p.at(x, y); p.rod((x, y, z - .05), (x, y, z + .42), .010, STEEL); p.panel(x + .015 * math.cos(math.radians(a)), y + .015 * math.sin(math.radians(a)), z + .36, a, .24, .16, p.look('sign', t, shape=(3, 2)))
    for x, y in ((-2.7, 2.7), (2.7, 1.9), (-2.6, -2.3), (-1.6, -2.7), (.3, -2.7), (.4, 2.85)): p.turf(x, y, 18, .10, (.48, .50, .24))
    [p.cone(x, y, p.at(x, y)) for x, y in ((-.55, 1.0), (.62, 1.0), (-.6, 1.55), (.7, -.5), (.3, -1.))]


def parlour(p):
    p.sky((.8, .8, .8), (.8, .8, .8)); p.floor(p.look('planks', (.66, .47, .30), size=1.5)); wall, sofa, dark, wood = p.look('plaster', (.88, .85, .77), size=1.), p.look('cloth', (.22, .40, .42), size=.35), p.look('wood', (.32, .21, .14), size=.7), p.look('wood', (.66, .46, .28), size=.8)
    p.wall((-1.9, -1.5), (-1.9, 2.9), 1.1, wall); p.wall((-1.9, 2.9), (1.9, 2.9), 1.1, wall); p.wall((-1.9, -1.5), (4.2, -1.5), 1.1, wall); p.wall((1.9, -1.5), (1.9, 2.9), 1.1, wall, doors=[(.12, .92)])
    for x, y, a, b in ((-1.86, .7, .008, 2.17), (1.86, 1.16, .008, 1.70), (0, 2.86, 1.87, .008), (0, -1.46, 1.87, .008)): p.box([x, y, .04], [a, b, .04], WHITE)
    for y in (-1.40, -.56): p.box([1.9, y, .55], [.045, .025, .55], WHITE)
    p.box([0, 1.15, .004], [.85, .60, .004], p.look('rug')); [p.box([k * .87, 1.15, .002], [.025, .58, .002], (.84, .74, .56), **FREE) for k in (-1, 1)]
    # windows, pictures, a clock, a door
    p.panel(-1.862, 1.2, .82, 0, .90, .42, p.look('view')); [p.panel(-1.855, 1.2 + a, .82, 0, b, .46, WHITE) for a, b in ((-.46, .03), (0, .02), (.46, .03))]; [p.panel(-1.852, 1.2, .82 + a, 0, .98, .03, WHITE) for a in (-.22, .22)]; [p.box([-1.83, 1.2 + k * .58 + .03 * i, .78], [.018, .017, .28], shade((.72, .45, .34), 1 - .1 * (i % 2)), **FREE) for k in (-1, 1) for i in range(-3, 4)]
    p.panel(-1.05, 2.862, .80, -90, .50, .34, (.24, .17, .10)); p.panel(-1.05, 2.856, .80, -90, .44, .28, p.look('view', 'dusk')); p.panel(1.02, 2.862, .88, -90, .24, .24, p.look('clock', 10, 10)); p.panel(-.6, -1.462, .52, 90, .62, 1.04, p.look('wood', (.80, .72, .60), size=.9)); p.ball((-.36, -1.44, .50), .018, (.80, .66, .30), **FREE)
    p.panel(1.862, 1.35, .80, 180, .30, .38, (.16, .16, .18)); p.panel(1.856, 1.35, .80, 180, .25, .33, p.look('sign', 'Be kind\nto\nspiders', (.92, .90, .84), (.30, .22, .18), (4, 5), False))
    # sofa along the left wall, 16 cm off the floor: the robot fits under it. Something lies there
    x = -1.45
    for a in (-.32, .32):
        for b in (-.82, .82): p.rod((x + a, 1.2 + b, 0), (x + a, 1.2 + b, .19), .018, dark)
    p.box([x, 1.2, .26], [.38, .90, .07], sofa); p.box([x - .27, 1.2, .52], [.11, .90, .22], sofa); [p.box([x, 1.2 + b, .42], [.38, .09, .12], sofa) for b in (-.82, .82)]; [p.rod((x - .38, 1.2 + b, .54), (x + .38, 1.2 + b, .54), .09, sofa) for b in (-.82, .82)]
    [p.box([x + .08, 1.2 + b, .365], [.28, .355, .045], p.look('cloth', (.26, .46, .48), size=.35)) for b in (-.365, .365)]; [p.box([x - .10, y, .50], [.05, .16, .15], p.look('cloth', c, size=.2), turned(0, -18)) for y, c in ((1.72, (.93, .72, .20)), (.66, (.82, .44, .32)))]; p.box([x + .30, .95, .37], [.09, .20, .058], p.look('cloth', (.86, .82, .74), size=.2))
    p.ball((0, 0, 0), .033, (.74, .84, .20), to=p.loose([-1.33, 1.42, .034]), mass=.05, condim=6); p.box([-1.55, .85, .010], [.022, .080, .010], DARK, turned(30))
    # coffee table on the rug, its lower side at 34 cm
    for a in (-.27, .27):
        for b in (-.40, .40): p.rod((a, 1.45 + b, 0), (a, 1.45 + b, .35), .016, dark)
    p.box([0, 1.45, .36], [.32, .46, .014], wood); p.rod((.1, 1.3, .374), (.1, 1.3, .46), .035, WHITE); p.path([(.135, 1.3, .39), (.165, 1.3, .405), (.165, 1.3, .43), (.135, 1.3, .445)], .006, WHITE); p.box([-.1, 1.55, .385], [.10, .07, .011], (.25, .35, .55), turned(15)); p.box([-.1, 1.55, .405], [.09, .065, .009], (.75, .32, .25), turned(-8))
    p._add(G.mjGEOM_ELLIPSOID, [.12, 1.66, .40], [.12, .12, .035], (.90, .90, .86)); [p.ball((.12 + a, 1.66 + b, .445), .036, c) for a, b, c in ((-.04, 0, (.80, .16, .12)), (.045, .02, (.95, .60, .12)), (.0, -.05, (.50, .68, .20)))]
    # television on its cabinet at the far wall
    p.box([.1, 2.62, .22], [.70, .19, .17], dark); [p.box([.1 + a, 2.62, .025], [.03, .15, .025], dark) for a in (-.6, .6)]; [(p.box([.1 + a, 2.428, .22], [.22, .003, .14], p.look('wood', (.40, .27, .18), size=.7)), p.ball((.1 + a, 2.42, .22), .012, STEEL)) for a in (-.46, 0, .46)]
    p.box([.1, 2.70, .70], [.52, .015, .29], (.05, .05, .06)); p.panel(.1, 2.683, .70, -90, 1.00, .54, p.look('view'), .002); p.box([.1, 2.68, .40], [.16, .08, .012], DARK); p.box([.62, 2.60, .43], [.05, .07, .04], (.15, .15, .17))
    # armchair, bookshelf, lamp, plant
    for a in (-.26, .26):
        for b in (-.26, .26): p.rod((1.35 + a, 1.3 + b, 0), (1.35 + a, 1.3 + b, .14), .016, dark)
    c = p.look('cloth', (.74, .54, .28), size=.3); p.box([1.35, 1.3, .24], [.32, .32, .10], c); p.box([1.60, 1.3, .54], [.08, .32, .24], c); [p.box([1.35, 1.3 + b, .42], [.32, .06, .09], c) for b in (-.27, .27)]; p.box([1.32, 1.3, .355], [.24, .20, .025], p.look('cloth', (.80, .60, .34), size=.3))
    for z in (.02, .30, .58, .86): p.box([1.72, .1, z], [.13, .40, .012], wood)
    [p.box([1.72, .1 + b, .44], [.13, .012, .44], wood) for b in (-.40, .40)]
    for z in (.032, .312, .592):
        y = -.27
        while y < .42: w, t = p.rng.uniform(.012, .026), p.rng.uniform(.08, .12); c = p.rng.uniform(.2, .8, 3).tolist(); p.box([1.70, y + w, z + t], [.08, w, t], c); p.box([1.6192, y + w, z + t * 1.4], [.0006, w * .8, .006], shade(c, 1.7), **FREE); y += 2 * w + .002 + (.12 if p.rng.random() < .08 else 0)
    p.rod((1.72, .0, .872), (1.72, .0, .98), .04, (.36, .52, .62)); p._add(G.mjGEOM_ELLIPSOID, [1.72, .28, .90], [.06, .07, .035], (.80, .70, .50))
    p.rod((1.5, 2.45, 0), (1.5, 2.45, .02), .13, DARK); p.rod((1.5, 2.45, 0), (1.5, 2.45, .95), .010, DARK); p.rod((1.5, 2.45, .82), (1.5, 2.45, 1.05), .13, (.97, .90, .72)); p.rod((1.5, 2.45, 0), (1.5, 2.45, .02), .13, DARK)
    p.rod((-1.5, 2.5, 0), (-1.5, 2.5, .22), .11, (.70, .42, .30)); p.rod((-1.5, 2.5, .19), (-1.5, 2.5, .235), .125, (.74, .45, .32)); p.rod((-1.5, 2.5, .2), (-1.5, 2.5, .62), .012, (.36, .30, .18))
    for i in range(22): t, z, k = 2.4 * i, .34 + .016 * i, .17 - .003 * i; p._add(G.mjGEOM_ELLIPSOID, [-1.5 + k * math.cos(t), 2.5 + k * math.sin(t), z], [.12, .040, .006], shade((.20, .44, .20), p.rng.uniform(.8, 1.3)), quat=turned(math.degrees(t), -38 + 1.5 * i))
    # a cat asleep in its basket
    x, y, fur = -1.35, -.95, (.62, .42, .24); p.rod((x, y, 0), (x, y, .05), .24, p.look('cloth', (.55, .50, .46), size=.2)); n = 16; p.path([(x + .24 * math.cos(2 * math.pi * i / n), y + .24 * math.sin(2 * math.pi * i / n), .075) for i in range(n + 1)], .035, (.60, .54, .48))
    p._add(G.mjGEOM_ELLIPSOID, [x, y + .02, .10], [.16, .11, .065], fur); p._add(G.mjGEOM_ELLIPSOID, [x + .13, y - .06, .10], [.055, .050, .045], fur); [p._add(G.mjGEOM_ELLIPSOID, [x + .13 + a, y - .06 + b, .145], [.012, .016, .022], shade(fur, .8)) for a, b in ((.0, .032), (.0, -.032))]; p.path([(x - .14, y + .02, .085), (x - .12, y - .09, .085), (x, y - .13, .085), (x + .08, y - .12, .085)], .018, shade(fur, .85)); [p._add(G.mjGEOM_ELLIPSOID, [x - .06 + .05 * i, y + .02, .105], [.010, .112, .064], shade(fur, .62)) for i in range(4)]
    # on the floor: a cable, slippers, toys
    p.path([(1.80, -.45, .004), (1.2, -.42, .004), (.7, -.62, .004), (.35, -.55, .004)], .004, DARK); p.box([.35, -.55, .018], [.035, .10, .018], WHITE, turned(85)); [p.rod((.35 + a, -.55 - .003, .036), (.35 + a, -.55 - .003, .0368), .016, (.75, .75, .75), **FREE) for a in (-.06, 0, .06)]; p.panel(1.862, -.45, .22, 180, .08, .08, (.95, .95, .93))
    for x, y, a in ((-.75, -.5, -25), (-.55, -.62, 10)): p._add(G.mjGEOM_ELLIPSOID, [x, y, .02], [.05, .13, .022], (.45, .30, .45), quat=turned(a)); c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); p._add(G.mjGEOM_ELLIPSOID, [x - .05 * s, y + .05 * c, .035], [.048, .07, .028], (.52, .36, .52), quat=turned(a))
    for x, y, c in ((.42, .32, RED), (.55, .45, (.2, .45, .75)), (.43, .47, YELLOW), (.485, .39, (.25, .6, .35))): p.box([0, 0, .0205], [.02] * 3, c, to=p.loose([x, y, .041 if c[1] > .55 and c[0] < .5 else 0], 25 * x * 10), mass=.02)
    p.ball((0, 0, 0), .055, (.85, .35, .25), to=p.loose([-.45, .55, .056]), mass=.05, condim=6)
    # the kitchen, through the doorway on the right
    tile, front = p.look('tiles', (.90, .89, .86), (.30, .34, .38), size=.9), (.86, .88, .88); p.flat(3.05, -.1, 2.26, 2.76, tile, z=.0016); p.wall((4.2, -1.5), (4.2, 1.3), 1.1, wall); p.wall((1.9, 1.3), (4.2, 1.3), 1.1, wall)
    for i in range(4): x = 2.3 + .5 * i; p.box([x, 1.02, .42], [.245, .24, .34], front if i != 1 else (.24, .25, .27)); p.box([x, .776, .70], [.09, .008, .008], STEEL); p.box([x, 1.04, .04], [.245, .20, .04], DARK)
    p.panel(2.8, .777, .40, -90, .36, .30, (.08, .08, .10)); p.box([3.05, 1.01, .78], [1.0, .26, .02], p.look('concrete', (.38, .38, .40), size=.9)); [p.rod((2.72 + .18 * a, .93 + .17 * b, .80), (2.72 + .18 * a, .93 + .17 * b, .806), .07, DARK) for a in (0, 1) for b in (0, 1)]; p.rod((2.72, 1.1, .806), (2.72, 1.1, .92), .065, (.72, .20, .16)); p.box([3.55, 1.0, .797], [.19, .15, .004], (.55, .57, .60)); p.path([(3.55, 1.18, .80), (3.55, 1.18, 1.0), (3.55, 1.06, 1.02), (3.55, 1.04, .97)], .011, STEEL)
    p.box([3.95, .45, .54], [.22, .25, .54], (.90, .91, .92)); p.box([3.728, .45, .72], [.003, .25, .003], DARK); [p.box([3.715, .25, z], [.012, .012, .09], STEEL) for z in (.60, .86)]; p.panel(3.724, .52, .90, 180, .12, .15, p.look('sign', 'milk\neggs\nbread', (.98, .94, .62), edge=False, shape=(4, 5)))
    for a in (-.30, .30):
        for b in (-.30, .30): p.rod((3.15 + a, -.65 + b, 0), (3.15 + a, -.65 + b, .70), .02, WHITE)
    p.rod((3.15, -.65, .70), (3.15, -.65, .73), .50, wood)
    for x, a in ((2.62, 90), (3.70, -90)):
        for u in (-.15, .15): [p.rod((x + u, -.65 + v, 0), (x + u, -.65 + v, .44), .014, dark) for v in (-.15, .15)]
        p.box([x, -.65, .45], [.18, .18, .014], dark); k = -1 if x < 3 else 1; [p.rod((x + .16 * k, -.65 + v, .45), (x + .19 * k, -.65 + v, .92), .012, dark) for v in (-.14, 0, .14)]; p.box([x + .185 * k, -.65, .90], [.012, .17, .05], dark)
    for x, c in ((2.12, (.80, .25, .20)), (2.30, (.25, .45, .70))): p.rod((x, .55, 0), (x, .55, .035), .075, c); p.rod((x, .55, .030), (x, .55, .036), .062, (.42, .28, .18) if c[0] > .5 else (.55, .70, .78), **FREE)
    p.rod((3.98, -1.22, 0), (3.98, -1.22, .42), .13, STEEL); p.rod((3.98, -1.22, .42), (3.98, -1.22, .45), .135, DARK)


def warehouse(p):
    p.sky((.7, .72, .75), (.7, .72, .75)); p.floor(p.look('concrete', (.60, .61, .62), size=1.6)); wall = p.look('ribs', (.80, .82, .84), size=1.3); p.walls(-2.6, 2.6, -1.8, 3.6, 1.6, wall); card, wood = (.72, .55, .36), p.look('wood', (.70, .53, .34), size=.6)
    for x in (-.55, .55): p.box([x, .9, .0006], [.025, 2.6, .0006], YELLOW, contype=0, conaffinity=0)
    for y in (.02, 2.35): p.box([0, y - .30, .0006], [.018, .12, .0006], WHITE, **FREE); [p.box([k * .035, y - .20, .0006], [.018, .055, .0006], WHITE, turned(k * 40), **FREE) for k in (-1, 1)]
    cartons = [p.look('carton', tuple(shade(card, k))) for k in (1., .9, 1.08, .95, 1.04)]; codes = iter(p.rng.permutation(900) + 100)
    for side in (-1, 1):                    # racks left and right of the aisle, bays A1 to A3 and B1 to B3
        x = side * 1.35
        for y in (-.6, .5, 1.6, 2.7):
            for a in (-.28, .28): p.box([x + a, y, .75], [.025, .025, .75], (.16, .33, .60)); p.box([x + a, y, .006], [.05, .05, .006], (.16, .33, .60))
            [p.rod((x - .28, y, z), (x + .28, y, z + .28 * k), .008, (.16, .33, .60)) for z, k in ((.10, 1), (.62, -1), (.75, 1), (1.35, -1))]; p.box([x - side * .33, y, .08], [.012, .04, .08], YELLOW)
        for z in (.45, 1.0):
            for a in (-.28, .28): p.box([x + a, 1.05, z], [.018, 1.65, .035], ORANGE)
            p.box([x, 1.05, z + .04], [.27, 1.65, .008], wood)
        for i in range(3): p.panel(x - side * .302, -.05 + 1.1 * i, .45, 90 + side * 90, .17, .066, p.look('sign', f'{"A" if side < 0 else "B"}{i + 1}', WHITE, shape=(5, 2)), .002)
        for z in (.0, .49, 1.04):
            for i, y in enumerate(np.arange(-.35, 2.6, .55)):
                if p.rng.random() < .75: a, b, c = p.rng.uniform(.12, .2), p.rng.uniform(.14, .22), p.rng.uniform(.10, .19); p.box([x, y, z + c + (.0 if z else .001)], [a, b, c], cartons[int(p.rng.integers(5))]); p.panel(x - side * (a + .002), y, z + c * 1.1, 90 + side * 90, .11, .055, p.look('sign', f'{"KMT"[i % 3]}-{next(codes)}', WHITE, edge=False), .001)
                elif z and p.rng.random() < .6: p.barrel(x, y, [(.20, .42, .60), (.62, .22, .18), (.26, .50, .34)][i % 3], .11, .30, z=z + .001)
    def pallet(x, y, yaw, z=0.):
        b = turned(yaw); c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); at = lambda u, v, h: [x + c * u - s * v, y + s * u + c * v, z + h]
        for v in (-.19, 0, .19): p.box(at(0, v, .011), [.30, .03, .011], wood, b); [p.box(at(u, v, .052), [.045, .03, .030], wood, b) for u in (-.25, 0, .25)]
        for u in np.linspace(-.27, .27, 6): p.box(at(u, 0, .092), [.035, .22, .010], wood, b)
        return at
    pallet(.0, 2.75, 8); at = pallet(-2.1, -1.2, 0)
    for i in range(3):
        for j in range(2): p.box(at(-.14 + .28 * j, 0, .20 + .19 * i), [.135, .20, .094], cartons[(i + j) % 3])
    [p.box(at(u, v, .39), [.002, .20, .29] if u else [.28, .002, .29], (.80, .86, .90), **FREE).__setattr__('rgba', [.8, .88, .94, .25]) for u, v in ((-.29, 0), (.29, 0), (0, -.21), (0, .21))]; [pallet(-2.15, .1 + .02 * i, 3 * i, .104 * i) for i in range(4)]
    # a ramp up to a platform with an edge plate, 10 degrees
    L, a = .45, 10.; p.box([0, 1.25 + 0, .5 * 2 * L * math.sin(math.radians(a)) - .012], [.42, L, .012], p.look('ribs', (.50, .52, .55), n=24, size=.6), turned(roll=a)); top = 2 * L * math.sin(math.radians(a)); p.box([0, 1.25 + L * math.cos(math.radians(a)) + .22, top / 2], [.42, .22, top / 2], (.50, .52, .55)); [p.box([k * .435, 1.25 + L * math.cos(math.radians(a)) + .22, top / 2], [.012, .22, top / 2 + .02], p.look('stripes')) for k in (-1, 1)]
    for x, y, s_ in ((-.40, .35, .05), (.42, .55, .06), (.36, .15, .04)): b = p.loose([x, y, s_ + .001], 40 * x); p.box([0, 0, 0], [s_ * 1.2, s_, s_], cartons[2], to=b, mass=.08)
    # a forklift with raised forks
    x, y, red = 1.85, -1.05, (.88, .42, .10); p.box([x, y, .20], [.19, .32, .11], red); p.box([x, y - .28, .34], [.19, .10, .06], (.22, .22, .24)); p.box([x, y - .02, .36], [.13, .12, .04], DARK); p.box([x, y - .13, .48], [.13, .03, .11], DARK); p.rod((x, y + .20, .30), (x, y + .12, .50), .010, DARK); p.path([(x + .06 * math.cos(t), y + .11 + .03 * math.sin(t), .51 + .05 * math.sin(t)) for t in np.linspace(0, 6.3, 9)], .007, DARK)
    [p.rod((x + u, y + v, .30), (x + u, y + v, .86), .013, DARK) for u in (-.17, .17) for v in (-.26, .22)]; p.box([x, y - .02, .87], [.19, .26, .010], DARK); [p.rod((x + u - .03, y + v, .09), (x + u + .03, y + v, .09), .09, DARK) for u in (-.18, .18) for v in (-.20, .22)]; [p.box([x + u, y + .37, .50], [.018, .022, .48], (.30, .30, .32)) for u in (-.12, .12)]; p.box([x, y + .40, .34], [.17, .012, .08], (.30, .30, .32)); [p.box([x + u, y + .56, .27], [.028, .16, .010], (.55, .56, .58)) for u in (-.09, .09)]; p.panel(x - .192, y, .20, 180, .22, .11, p.look('sign', 'FL 3', (.88, .42, .10), edge=False)); p.ball((x, y - .2, .90), .025, (.98, .62, .10), **FREE)
    # at the walls: a loading door, a way out, an extinguisher, drums, where robots charge
    p.panel(0, 3.562, .62, -90, 1.30, 1.24, p.look('ribs', (.66, .69, .72), n=10, size=1.2)); [p.panel(k * .70, 3.56, .62, -90, .09, 1.24, p.look('stripes')) for k in (-1, 1)]; p.panel(0, 3.555, 1.38, -90, .50, .17, p.look('sign', 'Loading door 2', (.13, .33, .56), WHITE, (3, 1)))
    p.panel(-1.9, 3.562, .50, -90, .50, 1.0, (.30, .48, .40)); p.ball((-1.72, 3.55, .48), .018, STEEL, **FREE); p.panel(-1.9, 3.555, 1.14, -90, .36, .14, p.look('sign', 'Exit', (.10, .52, .28), WHITE, (5, 2))); p.panel(2.562, .5, .95, 180, .30, .30, p.look('clock', 14, 25))
    p.rod((2.50, 1.6, .28), (2.50, 1.6, .58), .055, RED); p.rod((2.50, 1.6, .58), (2.50, 1.6, .64), .02, DARK); p.panel(2.562, 1.6, .84, 180, .20, .20, p.look('sign', 'Fire', RED, WHITE, (1, 1)))
    for i, (x, y) in enumerate(((-2.35, 3.2), (-2.35, 2.85), (2.3, 3.2), (2.3, 2.85), (1.98, 3.2))): p.barrel(x, y, (.20, .42, .60) if i < 2 else (.62, .22, .18), label=p.look('warning') if i == 3 else None)
    green = (.14, .58, .36); p.flat(0, -1.30, .72, .72, green); p.flat(0, -1.30, .64, .64, (.60, .61, .62), z=.0012); p.box([0, -1.70, .16], [.13, .05, .16], (.90, .91, .92)); p.panel(0, -1.647, .20, 90, .20, .10, p.look('sign', 'Charge here', green, WHITE)); [p.box([k * .04, -1.62, .06], [.010, .03, .006], (.85, .65, .25)) for k in (-1, 1)]
    p.box([-1.15, -1.55, .36], [.34, .19, .012], wood); [p.box([-1.15 + a, -1.55 + b, .175], [.014, .014, .175], DARK) for a in (-.31, .31) for b in (-.16, .16)]; p.box([-1.2, -1.60, .48], [.13, .008, .09], DARK); p.panel(-1.2, -1.590, .48, 90, .24, .16, p.look('sign', 'Orders 12', (.10, .16, .24), (.60, .85, .95), edge=False)); p.box([-1.2, -1.50, .378], [.12, .045, .006], (.2, .2, .22))
    for y in (-.6, 1.05, 2.7): p.box([0, y, 1.62], [2.6, .03, .05], (.60, .62, .65), **FREE); [p.box([x, y, 1.55], [.30, .05, .015], WHITE, **FREE) for x in (-1.9, 0, 1.9)]
    [p.cone(x, y) for x, y in ((-.62, 1.0), (.62, 1.0))]; p.path([(-1.0, -.55, .004), (-.4, -.45, .004), (.3, -.6, .004), (1., -.5, .004)], .004, DARK)


def garden(p):
    h = .012 * p.noise(.12) + .030 * p.noise(.7) + .05 * np.exp(-((GX - 1.7) ** 2 + (GY - 1.) ** 2) / .5); bed = (GX < -1.1) & (GY > .2) & (GX > -2.8) & (GY < 2.8); h[bed] = .5 * h[bed] + .03; pond = (GX - 1.6) ** 2 / .45 + (GY + 1.3) ** 2 / .25 < 1; h[pond] -= .09; mole = np.exp(-((GX + .45) ** 2 + (GY + .9) ** 2) / .006); h += .06 * mole
    p.sky((.36, .60, .88), (.86, .93, .96)); p.ground(h, p.look('grass', size=.7)); s, wood = p.rng, p.look('planks', (.70, .54, .36), n=5, long=1, size=.5); water = float(np.median(p.h[pond])) + .05
    p._add(G.mjGEOM_ELLIPSOID, [1.6, -1.3, water], [.66, .49, .004], (.20, .42, .55), **FREE)
    for i in range(26): t = 2 * math.pi * i / 26; x, y = 1.6 + .70 * math.cos(t), -1.3 + .53 * math.sin(t); r = s.uniform(.05, .085); p._add(G.mjGEOM_ELLIPSOID, [x, y, p.at(x, y) + .01], [r, r * .8, r * .6], shade((.60, .59, .56), s.uniform(.8, 1.15)), quat=turned(math.degrees(t)))
    for x, y, r in ((1.42, -1.42, .07), (1.55, -1.20, .055), (1.30, -1.25, .05), (1.85, -1.45, .06)): p._add(G.mjGEOM_CYLINDER, [x, y, water + .006], [r, .002], (.24, .50, .22), **FREE)
    p._add(G.mjGEOM_ELLIPSOID, [1.42, -1.42, water + .02], [.03, .03, .018], (.95, .70, .80), **FREE); [p.rod((1.6 + .52 * math.cos(t), -1.3 + .40 * math.sin(t), water - .05), (1.62 + .53 * math.cos(t), -1.3 + .40 * math.sin(t), water + s.uniform(.22, .42)), .005, (.36, .50, .22)) for t in np.linspace(-.4, .7, 14)]
    for x, y, a in ((1.95, -1.18, 20),): p._add(G.mjGEOM_ELLIPSOID, [x, y, water + .035], [.10, .06, .045], (.93, .80, .22), quat=turned(a), **FREE); p.ball((x + .07, y + .03, water + .10), .035, (.93, .80, .22), **FREE); p._add(G.mjGEOM_ELLIPSOID, [x + .11, y + .045, water + .095], [.022, .016, .008], ORANGE, quat=turned(a), **FREE)
    stone = p.look('concrete', (.66, .65, .61), size=.5)
    for i in range(7): y, x = .55 + .33 * i, .10 * math.sin(1.4 * i); p.rod((x, y, p.at(x, y) - .03), (x, y, p.at(x, y) + s.uniform(.010, .022)), s.uniform(.10, .13), stone)
    line = [(-.95 + .22 * i, 1.02 + .16 * math.sin(.9 * i)) for i in range(10)]; p.path([(x, y, p.at(x, y) + .012) for x, y in line], .009, (.15, .52, .38)); x, y = line[-1]; p.rod((x, y, p.at(x, y) + .012), (x + .08, y + .01, p.at(x, y) + .02), .013, (.90, .60, .15))
    bark = p.look('wood', (.42, .30, .20), size=.3)
    for x, y, yaw, r, L in ((.75, .55, 20, .045, .22), (-.7, 1.75, -35, .06, .3), (.85, 2.2, 75, .05, .25)): c, d = L * math.cos(math.radians(yaw)), L * math.sin(math.radians(yaw)); z = p.at(x, y) + r * .8; p.rod((x - c, y - d, z), (x + c, y + d, z), r, bark); [p.rod((x + k * c, y + k * d, z), (x + k * 1.01 * c, y + k * 1.01 * d, z), r * .92, (.78, .64, .44)) for k in (-1, 1)]
    for _ in range(40): x, y = s.uniform(-1., 2.6), s.uniform(-2.6, 2.6); r = s.uniform(.012, .05); math.hypot(x, y) > .5 and p._add(G.mjGEOM_ELLIPSOID, [x, y, p.at(x, y) + .2 * r], [r * 1.3, r, r * .75], shade((.55, .54, .52), s.uniform(.8, 1.1)), quat=turned(s.uniform(0, 180)))
    # the bed on the left: flowers at the back, vegetables with labels at the front, boards around it
    for a, b in (((-2.8, .2), (-1.1, .2)), ((-1.1, .2), (-1.1, 2.8))): m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2); p.box([*m, .015], [abs(b[0] - a[0]) / 2 + .012, abs(b[1] - a[1]) / 2 + .012, .045], wood)
    earth = p.look('soil', (.34, .24, .16), size=.8)
    for y in (.42, .72, 1.02): p.rod((-2.7, y, p.at(-1.9, y) - .055), (-1.25, y, p.at(-1.9, y) - .055), .09, earth)
    for i in range(6): x = -2.6 + .24 * i; z = p.at(-1.9, .42) + .04; p._add(G.mjGEOM_ELLIPSOID, [x, .42, z + .04], [.065, .065, .05], (.42, .62, .32)); [p._add(G.mjGEOM_ELLIPSOID, [x + .06 * math.cos(t), .42 + .06 * math.sin(t), z + .03], [.05, .035, .010], (.34, .56, .28), quat=turned(math.degrees(t), -35), **FREE) for t in np.arange(0, 6.2, 1.25)]
    for i in range(9): x = -2.62 + .16 * i; z = p.at(-1.9, .72) + .03; p.ball((x, .72, z), .018, (.93, .48, .12)); [p.rod((x, .72, z), (x + .05 * math.cos(t), .72 + .05 * math.sin(t), z + .13), .003, (.30, .56, .22), **FREE) for t in np.arange(0, 6.2, 1.05)]
    for i in range(5): x = -2.55 + .28 * i; z = p.at(-1.9, 1.02); p.rod((x, 1.02, z), (x, 1.02, z + .52), .006, WOOD); [p._add(G.mjGEOM_ELLIPSOID, [x + .05 * math.cos(2.4 * k), 1.02 + .05 * math.sin(2.4 * k), z + .12 + .055 * k], [.045, .028, .008], (.26, .50, .22), quat=turned(137 * k, 20), **FREE) for k in range(7)]; [p.ball((x + .035 * math.cos(1.9 * k + 1), 1.02 + .035 * math.sin(1.9 * k + 1), z + .16 + .08 * k), .020, (.85, .18, .12) if k % 3 else (.55, .68, .22), **FREE) for k in range(4)]
    for y, t in ((.42, 'Cabbage'), (.72, 'Carrots'), (1.02, 'Tomatoes')): z = p.at(-1.18, y); p.rod((-1.18, y, z - .02), (-1.18, y, z + .14), .004, WOOD); p.panel(-1.175, y, z + .15, 0, .15, .06, p.look('sign', t, (.95, .92, .82), (.20, .16, .10), (5, 2), False), .002)
    for i in range(34):
        x, y = s.uniform(-2.65, -1.25), s.uniform(1.3, 2.65); z, t = p.at(x, y), s.uniform(.12, .30); p.rod((x, y, z), (x, y, z + t), .004, (.25, .5, .2)); c = [(.85, .25, .35), (.95, .8, .25), (.75, .5, .8), WHITE][i % 4]
        for k in range(5): q = 2 * math.pi * k / 5; p._add(G.mjGEOM_ELLIPSOID, [x + .022 * math.cos(q), y + .022 * math.sin(q), z + t], [.020, .012, .004], c, quat=turned(math.degrees(q), -12), **FREE)
        p.ball((x, y, z + t + .006), .011, YELLOW if c[2] > .3 or c[1] < .5 else DARK, **FREE); p._add(G.mjGEOM_ELLIPSOID, [x + .025, y, z + t * .45], [.032, .010, .004], (.28, .52, .22), quat=turned(s.uniform(0, 360), -35), **FREE)
    for x, y, r in ((-.65, .4, .07), (.7, -.45, .09), (.5, 1.35, .06)): b = p.loose([x, y, p.at(x, y) + .02]); p.rod((0, 0, 0), (0, 0, r * 1.5), r * .85, (.72, .40, .27), to=b, mass=.3); p.rod((0, 0, r * 1.5), (0, 0, r * 1.9), r, (.72, .40, .27), to=b, mass=.1); p.ball((0, 0, r * 2.4), r * .9, p.look('leaves', size=.25), to=b, mass=.05)
    # a tree, a shed, a bench, a bird bath, a watering can, a football, a hedgehog
    x, y = 2.15, 2.0; z = p.at(x, y); p.rod((x, y, z - .1), (x + .05, y, z + .95), .10, bark); [p.rod((x, y, z + .02), (x + .22 * math.cos(t), y + .22 * math.sin(t), z - .04), .035, bark) for t in np.arange(0, 6, 1.3)]; [p.rod((x + .05, y, z + .8), (x + .35 * math.cos(t), y + .35 * math.sin(t), z + 1.2), .035, bark) for t in (0, 2.1, 4.2)]
    for a, b, c, r in ((0, 0, 1.45, .42), (.36, .1, 1.25, .32), (-.30, .22, 1.28, .34), (-.05, -.36, 1.25, .33), (.1, .35, 1.30, .30)): p._add(G.mjGEOM_ELLIPSOID, [x + a, y + b, z + c], [r, r, r * .75], p.look('leaves', size=.45), **FREE)
    for _ in range(9): a, b = s.normal(0, .3, 2); p.ball((x + a, y - .1 + b, p.at(min(2.9, x + a), min(2.9, y - .1 + b)) + .02), .024, (.80, .20, .14))
    x, y = -2.1, -2.05; p.box([x, y, .42], [.55, .45, .44], wood); [p.box([x, y + k * .27, .98], [.62, .33, .015], (.42, .24, .20), turned(roll=-k * 32), **FREE) for k in (-1, 1)]; [p.box([x + k * .545, y, .93], [.005, .30, .10], (.62, .47, .31), **FREE) for k in (-1, 1)]; p.panel(x + .02, y + .455, .38, 90, .40, .70, p.look('planks', (.36, .46, .42), n=4, long=1, size=.4)); p.ball((x - .12, y + .47, .40), .014, DARK, **FREE); p.panel(x + .38, y + .456, .52, 90, .20, .20, p.look('view')); p.rod((x + .60, y + .30, 0), (x + .565, y + .30, .75), .009, WOOD); p.box([x + .62, y + .30, .02], [.02, .16, .012], (.50, .20, .16))
    x, y = 1.95, .15; z = p.at(x, y); [p.box([x + .055 * i, y, z + .27], [.024, .42, .010], wood) for i in range(-2, 3)]; [p.box([x + .15 + .012 * i, y, z + .37 + .07 * i], [.008, .42, .028], wood) for i in range(3)]; [p.box([x + a, y + b, z + .12], [.016, .016, .14], (.25, .27, .26)) for a in (-.10, .12) for b in (-.36, .36)]
    x, y = .15, -2.1; z = p.at(x, y); p.rod((x, y, z), (x, y, z + .34), .05, stone); p.rod((x, y, z - .01), (x, y, z + .04), .11, stone); p.rod((x, y, z + .34), (x, y, z + .39), .19, stone); p.rod((x, y, z + .385), (x, y, z + .392), .16, (.35, .56, .66), **FREE); p._add(G.mjGEOM_ELLIPSOID, [x + .17, y, z + .43], [.045, .026, .028], (.35, .42, .55), **FREE); p.ball((x + .21, y, z + .46), .02, (.80, .40, .25), **FREE)
    x, y = -.95, -1.55; z = p.at(x, y); p.rod((x, y, z), (x, y, z + .20), .085, (.30, .50, .52)); p.rod((x + .07, y, z + .05), (x + .25, y, z + .22), .012, (.30, .50, .52)); p.rod((x + .24, y, z + .215), (x + .265, y, z + .235), .032, (.30, .50, .52)); p.path([(x - .08, y, z + .05), (x - .16, y, z + .12), (x - .12, y, z + .22), (x, y, z + .25)], .009, (.30, .50, .52))
    x, y = 1.15, -.35; b = p.loose([x, y, p.at(x, y) + .075]); p.ball((0, 0, 0), .07, WHITE, to=b, mass=.12, condim=6, friction=[.8, .02, .02]); [p.ball((.0615 * a, .0615 * c, .0615 * e), .014, DARK, to=b, mass=.0001, contype=0, conaffinity=0) for a, c, e in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (.58, .58, .58), (-.58, .58, .58), (.58, -.58, .58), (-.58, -.58, .58))]
    x, y = -.32, 1.98; z = p.at(x, y); p._add(G.mjGEOM_ELLIPSOID, [x, y, z + .035], [.075, .055, .045], (.36, .27, .19)); p._add(G.mjGEOM_ELLIPSOID, [x + .075, y - .01, z + .025], [.035, .022, .020], (.72, .56, .40)); p.ball((x + .110, y - .013, z + .026), .006, DARK, **FREE)
    for i in range(60): a, b = s.uniform(-2.6, 2.2), s.uniform(.15, 1.35); d = np.array([math.cos(a) * math.sin(b) * .075 - .01, math.sin(a) * math.sin(b) * .055, math.cos(b) * .045]); c = np.array([x, y, z + .035]); p.rod(c + d * .95, c + d * 1.33, .0018, (.55, .46, .34), **FREE)
    for i in range(24):
        for x, y, q in ((-2.9 + .25 * i, 2.92, 0), (2.92, -2.9 + .25 * i, 90), (-2.92, -2.9 + .25 * i, 90)): p.box([x, y, .28], [.10, .012, .36], wood, turned(q))
    for a, b in (((-2.95, 2.945), (2.95, 2.945)), ((2.945, -2.95), (2.945, 2.95)), ((-2.945, -2.95), (-2.945, 2.95))): [p.rod((*a, z), (*b, z), .016, (.56, .42, .28)) for z in (.12, .48)]
    for i in range(9): x = -.6 + .36 * i; r = s.uniform(.16, .22); x < 1.7 and p._add(G.mjGEOM_ELLIPSOID, [x, 2.72, p.at(x, 2.72) + .10], [.20, .14, r], p.look('leaves', (.18, .36, .16), size=.4))
    for _ in range(26): x, y = s.uniform(-1., 2.7), s.uniform(-2.7, 2.6); (math.hypot(x, y) > .45 and math.hypot(x - 1.6, y + 1.3) > .75) and p.turf(x, y, 7, .03, (.34, .54, .20))


def person(spec, at=(0., 1.7)):
    """a figure of 1.8 m that robot.py --person walks around. Nothing bumps into it"""
    b = spec.worldbody.add_body(name='person', pos=[*at, 0], mocap=True); skin, shirt, jeans, dark = (.85, .63, .50, 1), (.75, .20, .18, 1), (.20, .28, .45, 1), (.12, .10, .09, 1); free = dict(contype=0, conaffinity=0, group=2)
    def rod(p, q, r, c): b.add_geom(type=G.mjGEOM_CAPSULE, fromto=[*p, *q], size=[r, 0, 0], rgba=c, **free)
    def egg(p, size, c): b.add_geom(type=G.mjGEOM_ELLIPSOID, pos=p, size=size, rgba=c, **free)
    for x in (-.10, .10): rod((x, 0, .10), (x * .95, 0, .50), .055, jeans); rod((x * .95, 0, .50), (x * .8, 0, .88), .075, jeans); egg([x, -.05, .04], [.05, .14, .045], dark)
    egg([0, 0, 1.18], [.19, .12, .33], shirt); egg([0, 0, .93], [.16, .12, .12], jeans); rod((0, 0, 1.45), (0, 0, 1.55), .05, skin); egg([0, 0, 1.66], [.08, .10, .125], skin); egg([0, .02, 1.71], [.087, .10, .10], dark)
    for x in (-1, 1): rod((x * .19, 0, 1.40), (x * .27, 0, 1.12), .045, shirt); rod((x * .27, 0, 1.12), (x * .28, -.06, .86), .036, skin); egg([x * .28, -.07, .79], [.03, .04, .08], skin)


def stroll(t, radius=1.7, speed=.06):
    """where the figure is after t seconds: x, y, turn. Slowly around the start, because the robot is slow; it stands still at first"""
    a = max(0., t - 8) * speed / radius; return -radius * math.sin(a), radius * math.cos(a), a


WATCH = .35                      # dark places are at least this bright in the window, so that a person can see what happens


def darken(spec, k):
    """k: the share of the light that is left. The robot's camera dims the headlight further, see Eyes in core.py"""
    v, h = spec.visual.headlight, max(k, WATCH); v.ambient, v.diffuse, v.specular = [c * h for c in v.ambient], [c * h for c in v.diffuse], [c * h for c in v.specular]; t = spec.texture('sky'); t.rgb1, t.rgb2 = [c * k for c in t.rgb1], [c * k for c in t.rgb2]
    for l in spec.lights:
        if l.name != 'camera_light': l.diffuse, l.specular, l.ambient = [c * k for c in l.diffuse], [c * k for c in l.specular], [c * k for c in l.ambient]


def add(spec, name, seed=0):
    p = Place(spec, seed); {'pipeline': pipeline, 'pipe': pipe, 'construction': construction, 'parlour': parlour, 'warehouse': warehouse, 'garden': garden}[name](p)
    if name != 'pipe':
        light = next((l for l in spec.lights if l.name != 'camera_light'), None) or spec.worldbody.add_light(); light.type, light.pos, light.dir, light.diffuse = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, [1, -1, 4], [-.35, .45, -.82], [.62, .60, .56]
        spec.worldbody.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=[-1, 2, 4], dir=[.4, -.3, -.87], diffuse=[.22, .23, .26], castshadow=False)
    spec.visual.quality.shadowsize = 4096; spec.visual.map.shadowclip = 1.6; spec.stat.extent = 2.2; spec.stat.center = [0, .6, .2]; spec.visual.map.znear = .008; spec.visual.map.zfar = 12
