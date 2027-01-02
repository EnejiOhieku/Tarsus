"""What the depth sensor's point cloud says about the surroundings, as numbers and as words: how far, how wide, how high, which gaps
the robot fits through, what the ground is like, and a drawing of the map in letters. For the assistant and its programs. numpy only.

A cloud is what places.points gives: N x 3 in metres, x forward, y left, z above the floor, from under the middle of the robot.
"""
import math
import numpy as np
import places
from places import BODY, FAR, HIGH, LOW, behind

WIDE = 2 * BODY + .04               # m: the narrowest gap it walks through
GRID = .04                          # m, cells for finding what belongs together
VIEW = 35                           # degrees to each side that it sees


def _over(p, o): return places.above(p) if o is None else o


def objects(p, most=8, over=None):
    """separate things standing up from the ground, nearest first: away, angle (degrees, left is positive), width, height, bottom, shape, x, y"""
    if p is None or not len(p): return []
    z = _over(p, over)[0]; i = (z > LOW) & (np.hypot(p[:, 0], p[:, 1]) < 2.4); q = np.c_[p[i, :2], z[i]]
    if len(q) < 4: return []
    c = np.floor(q[:, :2] / GRID).astype(int); c -= c.min(0) - 1; n, m = c.max(0) + 2; full = np.zeros((n, m), bool); full[c[:, 0], c[:, 1]] = True; mark = np.zeros((n, m), int); k = 0
    for i, j in np.argwhere(full):                  # cells that touch belong together
        if mark[i, j]: continue
        k += 1; todo = [(i, j)]; mark[i, j] = k
        while todo:
            a, b = todo.pop()
            for u in range(max(0, a - 1), min(n, a + 2)):
                for v in range(max(0, b - 1), min(m, b + 2)):
                    if full[u, v] and not mark[u, v]: mark[u, v] = k; todo.append((u, v))
    which = mark[c[:, 0], c[:, 1]]; out = []
    for i in range(1, k + 1):
        o = q[which == i]
        if len(o) < 6: continue
        d = np.hypot(o[:, 0], o[:, 1]); a = np.arctan2(o[:, 1], o[:, 0]); mid = o[:, :2] - o[:, :2].mean(0); size, axes = np.linalg.eigh(mid.T @ mid / len(o)); along = mid @ axes[:, 1]; across = mid @ axes[:, 0]
        width = float(np.ptp(along)); thick = float(np.percentile(across, 95) - np.percentile(across, 5)); top, low = float(o[:, 2].max()), float(np.percentile(o[:, 2], 2)); cut = abs(a).max() > math.radians(VIEW - 1.5); m = (a.max() + a.min()) / 2; at = abs(a - m) <= np.percentile(abs(a - m), 20); x, y = np.median(o[at, :2], 0)          # the middle of the side it sees
        shape = 'overhead' if low > HIGH - .02 else 'wall' if width > .7 and thick < .08 else 'post' if width < .10 and top > .25 else 'low and long' if top < .12 and width > .35 else 'small' if width < .16 and top < .16 else 'thing'
        out.append(dict(away=float(d.min()), angle=math.degrees(m), width=width, height=top, bottom=max(0., low) if low > LOW + .03 else 0., shape=shape, cut=bool(cut), x=float(x), y=float(y)))
    return sorted(out, key=lambda o: o['away'])[:most]


def _in(p, angle, half): return abs(np.degrees(np.arctan2(p[:, 1], p[:, 0])) - angle) <= half


def distance(p, angle=0., half=4., over=None):
    """metres to the nearest obstacle in that direction, FAR if the floor is free, None if it does not see there"""
    if p is None or abs(angle) > VIEW: return None
    i = _in(p, angle, half)
    if not i.any(): return None
    q, z = p[i], _over(p, over)[0][i]; r = np.sort(np.hypot(q[:, 0], q[:, 1])[(z > LOW) & (z < HIGH)]); return FAR if len(r) < 2 or r[1] > FAR else float(r[1])


def headroom(p, half=.15, over=None):
    """the lowest thing hanging over the way ahead, in metres above the ground, or None"""
    if p is None or not len(p): return None
    p = np.c_[p[:, :2], _over(p, over)[0]]
    way = p[(abs(p[:, 1]) < half) & (p[:, 0] < 1.2)]; stands = way[(way[:, 2] > LOW) & (way[:, 2] < HIGH), 0]          # the upper part of what stands in the way is no roof
    q = way[(way[:, 2] > HIGH) & (way[:, 0] < (stands.min() - .05 if len(stands) > 3 else 9))]; return float(np.percentile(q[:, 2], 2)) if len(q) > 5 else None


def gaps(ranges, clear):
    """openings in view, as Map.ranges and Map.clear have them: angle, width, deep, fits. Widest first"""
    n = len(ranges); a = np.linspace(-places.HALF, places.HALF, n); reach = np.where(np.isfinite(ranges), ranges, np.maximum(clear, .0)); open_ = (~np.isfinite(ranges) & (clear > .5)) | (reach > 1.2); out = []; i = 0
    while i < n:
        if not open_[i]: i += 1; continue
        j = i
        while j + 1 < n and open_[j + 1]: j += 1
        left, right = (ranges[j + 1] if j + 1 < n else np.nan), (ranges[i - 1] if i else np.nan); deep = float(np.median(reach[i:j + 1])); r = float(np.nanmin([left, right])) if np.isfinite(left) or np.isfinite(right) else min(deep, 1.); wide = float(2 * min(r, deep) * math.sin((a[j] - a[i]) / 2))
        if wide > .12: out.append(dict(angle=math.degrees((a[i] + a[j]) / 2), width=wide, deep=deep, fits=wide >= WIDE, open_left=j == n - 1, open_right=i == 0))
        i = j + 1
    return sorted(out, key=lambda g: -g['width'])


def ground(p, over=None):
    """the ground from 0.2 to 1.2 m ahead: slope (degrees, up is positive), side (degrees, left higher is positive), rough (m), step and hole (m ahead, or None), and down: where it goes down out of sight, a slope or an edge"""
    none = dict(slope=0., side=0., rough=0., step=None, hole=None, down=None)
    if p is None or not len(p): return none
    z, past = _over(p, over); i = (p[:, 0] < 1.2) & (abs(p[:, 1]) < .30); flat = p[i & (past == 0) & (abs(z) < .02)]; fit = (0., 0., 0.); rough = 0.
    if i.sum() < 30: return none
    if len(flat) > 30:
        A = np.c_[flat[:, :2], np.ones(len(flat))]; w = np.ones(len(flat))
        for _ in range(3): fit = np.linalg.lstsq(A * w[:, None], flat[:, 2] * w, rcond=None)[0]; off = abs(A @ fit - flat[:, 2]); w = 1 / (1 + (off / .008) ** 2)
        rough = float(np.std((A @ fit - flat[:, 2])[off < .03]))
    way = abs(p[:, 1]) < .15 + .05 * p[:, 0]; x = p[:, 0]; hold = lambda i: float(np.percentile(x[i], 5)) if i.sum() > 8 else None; floor = way & (past == 0) & (abs(z) < LOW)
    def end(i): d = hold(i); before = x[floor & (x < d)] if d else []; return float(before.max()) if len(before) else d          # where the floor ends, not the first lower point seen behind it
    return dict(slope=math.degrees(math.atan(fit[0])), side=math.degrees(math.atan(fit[1])), rough=rough, step=hold(way & (past == 0) & (x < 1.2) & (z > .02) & (z < .10)), hole=end(way & ((past == 2) | (past == 0) & (z < places.DROP))), down=end(way & (past == 1)))


def side(d): return 'straight ahead' if abs(d) < 5 else f'{abs(d):.0f} degrees {"left" if d > 0 else "right"}'


def tell(p, ranges, clear, over=None):
    """all of it in words"""
    if p is None: return 'The depth sensor sends nothing.'
    over = _over(p, over); out = ['Distances: ' + ', '.join(f'{side(a)} ' + ('unknown' if (d := distance(p, a, 5, over)) is None else f'over {FAR:.0f} m' if d >= FAR else f'{d:.2f} m') for a in (30, 15, 0, -15, -30)) + '.']
    for o in objects(p, 6, over):
        what = {'wall': 'a wall or flat side', 'post': 'a post or leg', 'low and long': 'something low and long', 'small': 'something small', 'overhead': 'something overhead', 'thing': 'a thing'}[o['shape']]
        out.append(f"{what.capitalize()} {o['away']:.2f} m away, {side(o['angle'])}: {'at least ' if o['cut'] else ''}{100 * o['width']:.0f} cm wide, seen up to {100 * o['height']:.0f} cm high" + (f", its lowest part in view is {100 * o['bottom']:.0f} cm up" if o['bottom'] else '') + '.')
    g = gaps(ranges, clear); out.append('Openings: ' + ('; '.join(f"{side(o['angle'])}, {'at least ' if o['open_left'] or o['open_right'] else ''}{100 * o['width']:.0f} cm wide{'' if o['fits'] else ', too narrow for the robot'}" for o in g[:4]) or 'none in view') + '.')
    f = ground(p, over); h = headroom(p, over=over); out.append(f"Ground ahead: {'level' if abs(f['slope']) < 2 and abs(f['side']) < 2 else 'slope %.0f degrees %s, %.0f degrees sideways' % (abs(f['slope']), 'up' if f['slope'] > 0 else 'down', abs(f['side']))}, {'smooth' if f['rough'] < .004 else 'a little uneven' if f['rough'] < .010 else 'rough'}" + (f", a low edge {f['step']:.2f} m ahead" if f['step'] is not None else '') + (f", a hole or drop {f['hole']:.2f} m ahead" if f['hole'] is not None else '') + (f", and {f['down']:.2f} m ahead it goes down out of sight, a slope or an edge: from nearer it can tell" if f['down'] is not None else '') + '.')
    if h is not None: out.append(f'Above the way ahead: something {100 * h:.0f} cm over the floor. The robot is 10 cm high.')
    return '\n'.join(out)


def sketch(sure, pose, things=(), names=None, path=(), most=44):
    """the map from above in letters, for a reader who has no picture. Up is forward from the start, left is left. # wall, . floor, space unknown"""
    known = np.argwhere(sure != 0)
    if not len(known): return 'The map is empty.'
    lo, hi = known.min(0), known.max(0) + 1; k = max(1, math.ceil(max((hi - lo)[0] / most, (hi - lo)[1] / most))); n, m = -(-(hi[0] - lo[0]) // k), -(-(hi[1] - lo[1]) // k); a = np.full((n, m), ' ')
    for i in range(n):
        for j in range(m):
            c = sure[lo[0] + i * k:lo[0] + (i + 1) * k, lo[1] + j * k:lo[1] + (j + 1) * k]; a[i, j] = '#' if (c > .5).any() else '.' if (c < -.3).any() else ' '
    legend = []
    def put(x, y, letter):
        i, j = places.Map.cell(x, y); i, j = (i - lo[0]) // k, (j - lo[1]) // k
        if 0 <= i < n and 0 <= j < m: a[i, j] = letter; return True
    put(0., 0., 'S'); letters = iter('ABCDEFGHIJKLMNOPQTUVWXYZ')
    for name, x, y in [(t['name'], t['x'], t['y']) for t in things] + [(q, *v) for q, v in (names or {}).items()]:
        l = next(letters, None)
        if l and put(x, y, l): legend.append(f'{l} {name} ({x:.1f}, {y:.1f})')
    put(pose[0], pose[1], 'R'); rows = [''.join(r[::-1]).rstrip() for r in a[::-1]]; x1 = (lo[0] + n * k - places.SIDE // 2) * places.CELL; y1 = (lo[1] + m * k - places.SIDE // 2) * places.CELL
    return f'One letter is {100 * k * places.CELL:.0f} cm. The top left corner is x {x1:.1f}, y {y1:.1f}; down is less x, right is less y. R robot, S start, # obstacle, . floor' + (', ' + ', '.join(legend) if legend else '') + '.\n' + '\n'.join(rows)
