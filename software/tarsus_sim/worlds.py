"""Places to walk around in, at real size: the robot is 30 cm wide and starts at 0, 0 looking along +Y. For robot.py --world.

pipeline      a gas station: big pipes, valves, a gauge, low pipes to climb, gravel
pipe          inside a gas pipe of 107 cm, with weld seams, a bend and some dirt
construction  soil heaps, a trench with a plank over it, bricks, steel bars, scaffolding, cones
parlour       sofa to walk under, rug, coffee table, television, toys
warehouse     racks, pallets, boxes, a ramp
garden        uneven grass, stepping stones, a hose, logs, pots

Cones, balls, bricks and boxes that look loose are loose. Everything is made up; nothing copies a real place.
"""
import math
import mujoco, numpy as np

NAMES = ('pipeline', 'pipe', 'construction', 'parlour', 'warehouse', 'garden')
G, TEX, MARK, BUILTIN = mujoco.mjtGeom, mujoco.mjtTexture, mujoco.mjtMark, mujoco.mjtBuiltin
YELLOW, RED, GREY, STEEL, WOOD, WHITE, DARK, ORANGE = (.93, .73, .12), (.75, .16, .13), (.50, .52, .54), (.66, .69, .72), (.58, .40, .24), (.92, .91, .88), (.16, .17, .19), (.95, .42, .10)
HALF, CELL = 3.0, .03            # m, uneven ground reaches this far each way
AXIS = np.arange(-HALF, HALF + CELL / 2, CELL); GX, GY = np.meshgrid(AXIS, AXIS)


def shade(color, k): return [min(1, c * k) for c in color]


def turned(yaw=0., pitch=0., roll=0.):
    """degrees; first roll about X, then pitch about Y, then yaw about Z"""
    q = np.array([1., 0, 0, 0])
    for axis, a in (((0, 0, 1), yaw), ((0, 1, 0), pitch), ((1, 0, 0), roll)): p, r = np.zeros(4), np.zeros(4); mujoco.mju_axisAngle2Quat(p, np.array(axis, float), math.radians(a)); mujoco.mju_mulQuat(r, q, p); q = r
    return q.tolist()


class Place:
    def __init__(s, spec, seed): s.spec, s.w, s.rng, s.n = spec, spec.worldbody, np.random.default_rng(seed), 0

    # shapes, all with half sizes in metres. to: the body they belong to, else the world
    def _add(s, type_, pos, size, color, to=None, **k):
        if isinstance(color, str): k['material'], color = color, (1, 1, 1)
        return (to or s.w).add_geom(type=type_, pos=pos, size=list(size) + [0] * (3 - len(size)), rgba=[*color, 1], group=2, **{'friction': [.8, .005, .0001], **k})
    def box(s, pos, size, color, quat=(1, 0, 0, 0), **k): return s._add(G.mjGEOM_BOX, pos, size, color, quat=list(quat), **k)
    def rod(s, a, b, r, color, **k):
        """a cylinder from a to b"""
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
    def floor(s, material): f = s.spec.geom('floor'); f.material = material; return f
    def ground(s, h, material):
        """uneven ground in place of the floor, flat where the robot starts. h on GX, GY"""
        k = np.clip((np.hypot(GX, GY) - .26) / .14, 0, 1); h = (h - h[len(AXIS) // 2, len(AXIS) // 2]) * k; f = s.floor(material); s.h = h
        s.spec.add_hfield(name='place', nrow=len(AXIS), ncol=len(AXIS), userdata=np.clip(h + .5, 0, 1).ravel(), size=[HALF, HALF, 1., .1]); f.type, f.hfieldname, f.pos = G.mjGEOM_HFIELD, 'place', [0, 0, -.5]; k0 = np.clip(h + .5, 0, 1); low, high = k0.min(), k0.max()
        if high - low < 1: s.spec.hfield('place').size = [HALF, HALF, max(1e-3, high - low), .1]; f.pos = [0, 0, low - .5]           # MuJoCo stretches the data to 0..1
    def at(s, x, y): return float(s.h[round((y + HALF) / CELL), round((x + HALF) / CELL)])
    def noise(s, size):
        n = math.ceil(2 * HALF / size) + 3; g = s.rng.uniform(-1, 1, (n, n)); u, v = (GX + HALF) / size, (GY + HALF) / size; i, j = u.astype(int), v.astype(int); a, b = u - i, v - j; a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)
        return (g[j, i] * (1 - a) + g[j, i + 1] * a) * (1 - b) + (g[j + 1, i] * (1 - a) + g[j + 1, i + 1] * a) * b
    def sky(s, top, low): t = s.spec.texture('sky'); t.builtin, t.rgb1, t.rgb2 = BUILTIN.mjBUILTIN_GRADIENT, top, low
    def walls(s, x0, x1, y0, y1, height, color, thick=.03):
        for p, q in (((x0, (y0 + y1) / 2), (thick, (y1 - y0) / 2)), ((x1, (y0 + y1) / 2), (thick, (y1 - y0) / 2)), (((x0 + x1) / 2, y0), ((x1 - x0) / 2, thick)), (((x0 + x1) / 2, y1), ((x1 - x0) / 2, thick))): s.box([*p, height / 2], [*q, height / 2], color)


def pipeline(p):
    p.sky((.45, .62, .82), (.86, .89, .92)); p.ground(.006 * p.noise(.07) + .008 * p.noise(.35), p.paint('gravel', (.60, .58, .54), (.55, .53, .50), size=.25, speckle=.25))
    def wheel(x, y, z, r=.11):
        """a hand wheel on its stem"""
        p.rod((x, y, z), (x, y, z + .16), .012, STEEL); n = 14; ring = [(x + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n), z + .16) for i in range(n + 1)]; p.path(ring, .009, RED)
        for i in (0, 5, 9): p.rod((x, y, z + .16), ring[i], .006, RED)
    def run(a, b, r, color, joints=()):
        """a pipe with flanges at these shares of its length"""
        p.rod(a, b, r, color); a, b = np.array(a), np.array(b); d = (b - a) / np.linalg.norm(b - a)
        for t in joints:
            for o in (-.014, .014): c = a + t * (b - a) + o * d; p.rod(c - .011 * d, c + .011 * d, r * 1.45, STEEL)
    # the main pipe comes from the left, crosses overhead and goes on along the right
    run((-3, 1.5, .42), (1.1, 1.5, .42), .11, YELLOW, (.25, .62)); p.ball((1.1, 1.5, .42), .11, YELLOW); run((1.1, 1.5, .42), (1.1, -3, .42), .11, YELLOW, (.3, .7))
    for x, y in ((-2.3, 1.5), (-.9, 1.5), (.75, 1.5), (1.1, .2), (1.1, -1.6)): p.box([x, y, .15], [.05, .05, .15], GREY); p.box([x, y, .012], [.12, .12, .012 + abs(p.at(x, y))], (.68, .67, .65))
    p.box([-.4, 1.5, .42], [.10, .15, .15], (.20, .38, .55)); wheel(-.4, 1.5, .55, .13)
    # two thinner ones on low feet, with valves
    for y, c in ((2.2, STEEL), (2.45, YELLOW)):
        run((-3, y, .16), (3, y, .16), .05, c, (.3, .55, .8))
        for x in (-2, -.7, .7, 2): p.box([x, y, .055], [.03, .05, .055], GREY)
    for x, y in ((.2, 2.2), (-1.4, 2.45)): p.ball((x, y, .16), .075, (.20, .38, .55)); wheel(x, y, .2, .08)
    # low ones across the way, 20 to 34 mm thick, to climb
    for y, r, t in ((.62, .010, .05), (.86, .013, -.08), (1.12, .017, .03)): run((-.9, y - t, r + p.at(0, y)), (.75, y + t, r + p.at(0, y)), r, (.80, .55, .15) if r < .015 else STEEL)
    # gauge, cabinet, fence, signs
    p.rod((.62, .35, 0), (.62, .35, .34), .012, STEEL); p.rod((.62, .335, .36), (.62, .365, .36), .055, WHITE); p.rod((.62, .334, .36), (.62, .330, .36), .006, DARK); p.box([.605, .331, .375], [.003, .002, .024], RED, turned(pitch=-35))
    p.box([-1.7, .2, .32], [.22, .14, .32], (.72, .75, .70)); p.box([-1.476, .2, .42], [.004, .07, .07], YELLOW); p.box([-1.471, .2, .42], [.002, .012, .035], DARK)
    for i in range(13):
        for x, y in ((-2.9, -2.9 + .48 * i), (2.9, -2.9 + .48 * i), (-2.9 + .48 * i, 2.9)): p.rod((x, y, -.05), (x, y, .75), .014, STEEL)
    for z in (.2, .45, .7): p.rod((-2.9, -2.9, z), (-2.9, 2.9, z), .005, STEEL); p.rod((2.9, -2.9, z), (2.9, 2.9, z), .005, STEEL); p.rod((-2.9, 2.9, z), (2.9, 2.9, z), .005, STEEL)
    p.box([.3, 2.88, .52], [.16, .008, .11], YELLOW); p.box([.3, 2.871, .55], [.012, .003, .05], DARK); p.box([.3, 2.871, .465], [.012, .003, .013], DARK)
    [p.cone(x, y, p.at(x, y)) for x, y in ((-.55, .35), (-.75, -.55), (.55, -.9))]


def pipe(p):
    """36 long planks in a circle. The robot walks on the lowest ones"""
    R, n, color = .535, 36, (.52, .47, .42); p.sky((.05, .05, .06), (.02, .02, .02)); f = p.spec.geom('floor'); f.pos = [0, 0, -.12]; f.rgba = [.1, .1, .1, 1]; w = R * math.tan(math.pi / n) + .002
    way = np.array([(0, -.9), (0, 2.0), (-.12, 2.6), (-.40, 3.2), (-.85, 3.75), (-3.0, 5.6)]); d = np.diff(way, axis=0); yaws = np.degrees(np.arctan2(d[:, 1], d[:, 0])) - 90; bend = np.tan(np.radians(np.concatenate([[0], np.diff(yaws), [0]])) / 2)
    for a, b, yaw, first, last, tone in zip(way, way[1:], yaws, bend, bend[1:], (1, .97, 1, .97, 1)):
        ahead = (b - a) / np.linalg.norm(b - a); right = np.array([ahead[1], -ahead[0]]); length = np.linalg.norm(b - a)
        for i in range(n):              # each plank is cut to length so that the bend closes
            t = 2 * math.pi * i / n; o = (R + .008) * math.sin(t); y0, y1 = -o * first - .004, length + o * last + .004; at = a + ahead * (y0 + y1) / 2 + right * o
            p.box([*at, R - (R + .008) * math.cos(t)], [w, (y1 - y0) / 2, .008], shade(color, tone * (1 + .05 * (-1) ** i)), turned(yaw, -math.degrees(t)))
    def seam(x, y, yaw, up=.006):
        for i in range(-6, 7): t = 2 * math.pi * i / n; r = R - up / 2 + .002; o = r * math.sin(t); c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); p.box([x + o * c, y + o * s, R - r * math.cos(t)], [w, .006, up / 2], (.38, .35, .33), turned(yaw, -math.degrees(t)))
    for y in (.6, 1.2, 1.8): seam(0, y, 0)
    seam(-1.6, 3.75 + .75 * 1.85 / 2.15, yaws[-1]); s = p.rng
    for _ in range(26): x, y = s.uniform(-.16, .16), s.uniform(.75, 1.95); r = s.uniform(.006, .015); p.ball((x, y, R - math.sqrt(R * R - x * x) + r * .4), r, shade(color, s.uniform(.6, .9)))
    p.box([.05, 1.5, .012], [.05, .09, .012], (.35, .28, .2), turned(20)); b = p.loose([0, .95, .021]); p.ball((0, 0, 0), .02, YELLOW, to=b, mass=.02)
    p.rod((.53, -.9, .535), (.53, 2., .535), .003, (.8, .8, .8))
    for y in (0, 1.0, 2.0, 3.2): p.w.add_light(pos=[-.4 if y > 3 else 0, y, .95], dir=[0, 0, -1], diffuse=[.35, .33, .30], castshadow=False, attenuation=[1, 0, .4], cutoff=90)


def construction(p):
    h = .010 * p.noise(.10) + .018 * p.noise(.5)
    for x, y, r, up in ((-1.4, 1.5, .75, .42), (1.7, 2.1, .6, .30), (-1.9, -1.2, .7, .25), (.75, 1.75, .28, .10)): h += up * np.exp(-((GX - x) ** 2 + (GY - y) ** 2) / (2 * (r / 2) ** 2))
    for x in (-.35, .10): h -= .016 * np.exp(-((GX - x - .12 * np.sin(GY * 1.3)) / .055) ** 2) * (GY < .95)                     # wheel tracks
    trench = (abs(GY - 1.25 - .05 * np.sin(3 * GX)) < .11) & (GX > -.75) & (GX < 1.4); h[trench] -= .16; p.sky((.55, .66, .78), (.90, .88, .84)); p.ground(h, p.paint('soil', (.53, .41, .29), (.48, .37, .26), size=.3, speckle=.2))
    plank = lambda x, y, z, L, yaw, pitch=0.: p.box([x, y, z], [L, .10, .011], (.74, .58, .36), turned(yaw, pitch)); z = max(p.at(0, 1.08), p.at(0, 1.42)) + .012; plank(0, 1.25, z, .30, 90); plank(.21, 1.25, z, .30, 90)
    # scaffolding with a deck on the right
    for x in (1.15, 1.95):
        for y in (.0, .9): p.rod((x, y, -.2), (x, y, 1.5), .021, STEEL); p.box([x, y, p.at(x, y)], [.07, .07, .012], (.62, .48, .30))
    for z in (.5, 1.1):
        for y in (0, .9): p.rod((1.05, y, z), (2.05, y, z), .021, STEEL)
        for x in (1.15, 1.95): p.rod((x, -.1, z), (x, 1., z), .021, STEEL)
    p.rod((1.15, 0, .1), (1.95, 0, 1.1), .018, STEEL)
    for i in range(4): p.box([1.25 + .2 * i, .45, 1.135], [.095, .52, .012], (.74, .58, .36))
    # bricks: a pallet, a wall being built, some loose ones
    p.box([-1.15, .1, .05 + p.at(-1.15, .1)], [.26, .2, .05], WOOD)
    for z in range(4):
        for i in range(2):
            for j in range(3): p.brick(-1.15 + (i - .5) * .21, .1 + (j - 1) * .11, .10 + p.at(-1.15, .1) + .062 * z, loose=z == 3 and j == 0)
    for row in range(5):
        for i in range(8 - row): p.brick(-.6 + .21 * i + .105 * (row % 2), 2.45, -.02 + .064 * row, loose=False)
    for x, y, a in ((.45, .45, 30), (-.5, .75, 70), (.5, .8, -20)): p.brick(x, y, p.at(x, y) + .012, a)
    # steel bars, 12 mm, to step over; cement bags; barrow; barrier
    for i in range(5): y = .50 + .07 * i; p.rod((-.42 + .02 * i, y - .02, .008 + max(p.at(x, y) for x in np.arange(-.4, .4, .05))), (.38, y + .03, .008 + max(p.at(x, y) for x in np.arange(-.4, .4, .05))), .006, (.45, .30, .22))
    for i, (x, y, z) in enumerate(((-.95, -.7, .05), (-.95, -1.02, .05), (-.95, -.86, .15))): p._add(G.mjGEOM_ELLIPSOID, [x, y, z + p.at(x, y)], [.25, .16, .065], (.78, .77, .72))
    for x in (.6, 1.5): p.rod((x, -1.2, -.1), (x, -1.2, .62), .02, GREY)
    for i in range(9): p.box([.6 + .1125 * i, -1.2, .52], [.05625, .012, .07], RED if i % 2 else WHITE)
    [p.cone(x, y, p.at(x, y)) for x, y in ((-.55, 1.0), (.62, 1.0), (-.6, 1.55), (.7, -.5), (.3, -1.))]


def parlour(p):
    p.sky((.8, .8, .8), (.8, .8, .8)); p.floor(p.paint('boards', (.64, .46, .29), (.58, .41, .26), size=.28)); wall, sofa, dark = (.86, .83, .76), (.24, .40, .42), (.30, .20, .14); p.walls(-1.9, 1.9, -1.5, 2.9, 1.1, wall)
    for x, y, a, b in ((-1.86, .7, .008, 2.17), (1.86, .7, .008, 2.17), (0, 2.86, 1.87, .008), (0, -1.46, 1.87, .008)): p.box([x, y, .04], [a, b, .04], WHITE)
    rug = p.paint('rug', (.62, .20, .18), (.80, .68, .48), size=.24); p.box([0, 1.15, .004], [.85, .60, .004], rug)
    # sofa along the left wall, 16 cm off the floor: the robot fits under it
    x = -1.45
    for a in (-.32, .32):
        for b in (-.82, .82): p.rod((x + a, 1.2 + b, 0), (x + a, 1.2 + b, .19), .018, dark)
    p.box([x, 1.2, .26], [.38, .90, .07], sofa); p.box([x - .27, 1.2, .52], [.11, .90, .22], sofa); [p.box([x, 1.2 + b, .42], [.38, .09, .12], sofa) for b in (-.82, .82)]
    [p.box([x + .08, 1.2 + b, .365], [.28, .355, .045], [c * 1.15 for c in sofa]) for b in (-.365, .365)]; p.box([x - .10, 1.72, .50], [.05, .16, .15], YELLOW, turned(0, -18)); p.box([x - .10, .66, .50], [.05, .16, .15], (.80, .45, .33), turned(0, -18))
    # coffee table on the rug, its lower side at 34 cm
    for a in (-.27, .27):
        for b in (-.40, .40): p.rod((a, 1.45 + b, 0), (a, 1.45 + b, .35), .016, dark)
    p.box([0, 1.45, .36], [.32, .46, .014], WOOD); p.rod((.1, 1.3, .374), (.1, 1.3, .46), .035, WHITE); p.box([-.1, 1.55, .385], [.10, .07, .011], (.25, .35, .55), turned(15)); p.box([-.1, 1.55, .405], [.09, .065, .009], (.75, .32, .25), turned(-8))
    # television on its cabinet at the far wall
    p.box([.1, 2.62, .22], [.70, .19, .17], dark); [p.box([.1 + a, 2.62, .025], [.03, .15, .025], dark) for a in (-.6, .6)]; p.box([.1, 2.70, .70], [.52, .015, .29], (.05, .05, .06)); p.box([.1, 2.683, .70], [.50, .003, .27], (.12, .20, .30)); p.box([.1, 2.68, .40], [.16, .08, .012], DARK)
    # armchair, bookshelf, lamp, plant
    for a in (-.26, .26):
        for b in (-.26, .26): p.rod((1.35 + a, 1.3 + b, 0), (1.35 + a, 1.3 + b, .14), .016, dark)
    c = (.72, .53, .28); p.box([1.35, 1.3, .24], [.32, .32, .10], c); p.box([1.60, 1.3, .54], [.08, .32, .24], c); [p.box([1.35, 1.3 + b, .42], [.32, .06, .09], c) for b in (-.27, .27)]
    for z in (.02, .30, .58, .86): p.box([1.72, .1, z], [.13, .40, .012], WOOD)
    [p.box([1.72, .1 + b, .44], [.13, .012, .44], WOOD) for b in (-.40, .40)]; y = -.27
    for z in (.032, .312, .592):
        y = -.27
        while y < .42: w, t = p.rng.uniform(.012, .026), p.rng.uniform(.08, .12); p.box([1.70, y + w, z + t], [.08, w, t], p.rng.uniform(.2, .8, 3).tolist()); y += 2 * w + .002 + (.12 if p.rng.random() < .08 else 0)
    p.rod((1.5, 2.45, 0), (1.5, 2.45, .02), .13, DARK); p.rod((1.5, 2.45, 0), (1.5, 2.45, .95), .010, DARK); p.rod((1.5, 2.45, .82), (1.5, 2.45, 1.05), .13, (.95, .88, .70))
    p.rod((-1.5, 2.5, 0), (-1.5, 2.5, .22), .11, (.70, .42, .30))
    for i in range(9): t = 2 * math.pi * i / 9; p._add(G.mjGEOM_ELLIPSOID, [-1.5 + .13 * math.cos(t), 2.5 + .13 * math.sin(t), .42 + .06 * (i % 3)], [.13, .035, .010], (.22, .45 + .04 * (i % 3), .22), quat=turned(math.degrees(t), -50))
    # on the floor: a cable, a slipper, toys
    p.path([(1.80, -.5, .004), (1.2, -.42, .004), (.7, -.62, .004), (.35, -.55, .004)], .004, DARK); p.box([.35, -.55, .018], [.035, .10, .018], WHITE, turned(85)); p._add(G.mjGEOM_ELLIPSOID, [-.75, -.5, .02], [.05, .13, .022], (.45, .30, .45), quat=turned(-25))
    for x, y, c in ((.42, .32, RED), (.55, .45, (.2, .45, .75)), (.43, .47, YELLOW), (.485, .39, (.25, .6, .35))): p.box([0, 0, .0205], [.02] * 3, c, to=p.loose([x, y, .041 if c[1] > .55 and c[0] < .5 else 0], 25 * x * 10), mass=.02)
    p.ball((0, 0, 0), .055, (.85, .35, .25), to=p.loose([-.45, .55, .056]), mass=.05, condim=6)


def warehouse(p):
    p.sky((.7, .72, .75), (.7, .72, .75)); p.floor(p.paint('concrete', (.60, .61, .62), (.585, .595, .605), size=1.0, speckle=.01)); p.walls(-2.6, 2.6, -1.8, 3.6, 1.6, (.78, .80, .82)); card = (.72, .55, .36)
    for x in (-.55, .55): p.box([x, .9, .0006], [.025, 2.6, .0006], YELLOW, contype=0, conaffinity=0)
    for side in (-1, 1):                    # racks left and right of the aisle
        x = side * 1.35
        for y in (-.6, .5, 1.6, 2.7):
            for a in (-.28, .28): p.box([x + a, y, .75], [.025, .025, .75], (.16, .33, .60))
        for z in (.45, 1.0):
            for a in (-.28, .28): p.box([x + a, 1.05, z], [.018, 1.65, .035], ORANGE)
            p.box([x, 1.05, z + .04], [.27, 1.65, .008], WOOD)
        for z in (.0, .49, 1.04):
            for y in np.arange(-.35, 2.6, .55):
                if p.rng.random() < .75: a, b, c = p.rng.uniform(.12, .2), p.rng.uniform(.14, .22), p.rng.uniform(.10, .19); p.box([x, y, z + c + (.0 if z else .001)], [a, b, c], shade(card, p.rng.uniform(.85, 1.1))); p.box([x, y, z + 2 * c + .001], [a, .02, .001], (.80, .72, .55))
    def pallet(x, y, yaw):
        b = turned(yaw); c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); at = lambda u, v, z: [x + c * u - s * v, y + s * u + c * v, z]
        for v in (-.19, 0, .19): p.box(at(0, v, .011), [.30, .03, .011], WOOD, b); p.box(at(0, v, .052), [.30, .03, .030], WOOD, b)
        for u in np.linspace(-.27, .27, 6): p.box(at(u, 0, .092), [.035, .22, .010], WOOD, b)
    pallet(.0, 2.75, 8); pallet(-2.1, -1.2, 0)
    for i in range(2): pallet(2.1, -1.2, 5 * i) if not i else None
    # a ramp up to a platform with an edge plate, 10 degrees
    L, a = .45, 10.; p.box([0, 1.25 + 0, .5 * 2 * L * math.sin(math.radians(a)) - .012], [.42, L, .012], (.45, .47, .50), turned(roll=a)); top = 2 * L * math.sin(math.radians(a)); p.box([0, 1.25 + L * math.cos(math.radians(a)) + .22, top / 2], [.42, .22, top / 2], (.50, .52, .55))
    for x, y, s_ in ((-.40, .35, .05), (.42, .55, .06), (.36, .15, .04)): b = p.loose([x, y, s_ + .001], 40 * x); p.box([0, 0, 0], [s_ * 1.2, s_, s_], card, to=b, mass=.08); p.box([0, 0, s_], [s_ * 1.2, .008, .0008], (.85, .78, .6), to=b, mass=.001)
    [p.cone(x, y) for x, y in ((-.62, 1.0), (.62, 1.0))]; p.path([(-1.0, -.55, .004), (-.4, -.45, .004), (.3, -.6, .004), (1., -.5, .004)], .004, DARK)


def garden(p):
    h = .012 * p.noise(.12) + .030 * p.noise(.7) + .05 * np.exp(-((GX - 1.7) ** 2 + (GY - 1.) ** 2) / .5); bed = (GX < -1.1) & (GY > .2); h[bed] += .03; pond = (GX - 1.6) ** 2 / .45 + (GY + 1.3) ** 2 / .25 < 1; h[pond] -= .09
    p.sky((.40, .62, .86), (.85, .92, .95)); p.ground(h, p.paint('grass', (.34, .50, .22), (.31, .47, .20), size=.2, speckle=.3)); p._add(G.mjGEOM_CYLINDER, [1.6, -1.3, float(np.median(p.h[pond])) + .05], [.60, .002], (.25, .45, .58), contype=0, conaffinity=0); s = p.rng
    for i in range(7): y, x = .55 + .33 * i, .10 * math.sin(1.4 * i); p.rod((x, y, p.at(x, y) - .03), (x, y, p.at(x, y) + s.uniform(.010, .022)), s.uniform(.10, .13), shade((.62, .61, .58), s.uniform(.9, 1.1)))
    line = [(-.95 + .22 * i, 1.02 + .16 * math.sin(.9 * i)) for i in range(10)]; p.path([(x, y, p.at(x, y) + .012) for x, y in line], .009, (.15, .52, .38))
    for x, y, yaw, r, L in ((.75, .55, 20, .045, .22), (-.7, 1.75, -35, .06, .3), (.85, 2.2, 75, .05, .25)): c, d = L * math.cos(math.radians(yaw)), L * math.sin(math.radians(yaw)); z = p.at(x, y) + r * .8; p.rod((x - c, y - d, z), (x + c, y + d, z), r, (.42, .30, .20)); [p.rod((x + k * c, y + k * d, z), (x + k * 1.01 * c, y + k * 1.01 * d, z), r * .92, (.78, .64, .44)) for k in (-1, 1)]
    for _ in range(40): x, y = s.uniform(-1., 2.6), s.uniform(-2.6, 2.6); r = s.uniform(.012, .05); math.hypot(x, y) > .5 and p._add(G.mjGEOM_ELLIPSOID, [x, y, p.at(x, y) + .2 * r], [r * 1.3, r, r * .75], shade((.55, .54, .52), s.uniform(.8, 1.1)), quat=turned(s.uniform(0, 180)))
    for i in range(16):                    # flowers
        x, y = s.uniform(-2.5, -1.3), s.uniform(.4, 2.6); z, t = p.at(x, y), s.uniform(.12, .26); p.rod((x, y, z), (x, y, z + t), .004, (.25, .5, .2)); c = [(.85, .25, .35), (.95, .8, .25), (.75, .5, .8), WHITE][i % 4]; p._add(G.mjGEOM_ELLIPSOID, [x, y, z + t], [.035, .035, .014], c); p.ball((x, y, z + t + .008), .012, YELLOW if c is not YELLOW else DARK)
    for x, y, r in ((-.65, .4, .07), (.7, -.45, .09), (.5, 1.35, .06)): b = p.loose([x, y, p.at(x, y) + .02]); p.rod((0, 0, 0), (0, 0, r * 1.5), r * .85, (.72, .40, .27), to=b, mass=.3); p.rod((0, 0, r * 1.5), (0, 0, r * 1.9), r, (.72, .40, .27), to=b, mass=.1); p.ball((0, 0, r * 2.4), r * .9, (.25, .48, .22), to=b, mass=.05)
    for i in range(24):
        for x, y, q in ((-2.9 + .25 * i, 2.92, 0), (2.92, -2.9 + .25 * i, 90), (-2.92, -2.9 + .25 * i, 90)): p.box([x, y, .28], [.10, .012, .36], (.72, .60, .44), turned(q))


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


def add(spec, name, seed=0):
    p = Place(spec, seed); {'pipeline': pipeline, 'pipe': pipe, 'construction': construction, 'parlour': parlour, 'warehouse': warehouse, 'garden': garden}[name](p)
    if name != 'pipe':
        light = spec.lights[0] if len(spec.lights) else spec.worldbody.add_light(); light.type, light.pos, light.dir, light.diffuse = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, [1, -1, 4], [-.35, .45, -.82], [.62, .60, .56]
        spec.worldbody.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=[-1, 2, 4], dir=[.4, -.3, -.87], diffuse=[.22, .23, .26], castshadow=False)
    spec.visual.quality.shadowsize = 4096; spec.visual.map.shadowclip = 1.6; spec.stat.extent = 2.2; spec.stat.center = [0, .6, .2]; spec.visual.map.znear = .008; spec.visual.map.zfar = 12
