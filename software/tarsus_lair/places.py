"""Where the robot is, what is around it, and how to get somewhere. Only numpy, no user interface. The app and the ROS node
tarsus_guide run this same file.

Frames as in ROS: +X forward, +Y left, metres and radians, from where the robot was when the map began.
Position comes from the speed the robot was told and its gyro, then from matching what the depth sensor sees with the map.
Nothing here measures distance walked: the servos give no feedback.
"""
import heapq, math
import numpy as np

CELL, SIDE = .05, 240               # m, cells: a map of 12 x 12 m, begun in the middle
LENS = (.0546, 0., .0072)           # m, the depth sensor in the robot, from tarsus.urdf.xacro
FOV = math.radians(70), math.radians(60)
RAYS, HALF = 90, math.radians(35)
LOW, HIGH = .04, .18                # m above the ground: lower is stepped over, higher is walked under
DROP, DOWN = -.05, -.043            # m: ground this much lower at once is a hole or stairs, DROP behind something it has to step over, else DOWN
RISE, HIDDEN = math.tan(math.radians(13)), .10      # the ground may go up and down so steeply, as for the robot's obstacle stop, and may have gone on rising so many metres out of sight
SECTORS, SPAN, PIECE, PIECES = 12, math.radians(32.5), .02, 120       # so many, up to SPAN to each side, follow their own ground in pieces of PIECE metres
GAP, ROWS = .05, .48                # m and 1/m: level floor d metres from the lens shows again after ROWS d^2, more than twice the distance of two rows of pixels. If it is out of sight for GAP longer, something may go down there
NEAR, FIRST = .30, .40              # m: nearer than NEAR the ground may begin to rise out of sight, and nearer than FIRST it must come into sight
LOOK = .29                          # m: so near it goes to a place where the ground goes down out of sight, to see whether it is a slope
EASY = .22                          # m beside the lowest line of a pipe: so far up its side it may walk
FAR = 2.0                           # m, what is seen farther away is not used
INNER = .85 * FAR, math.radians(30) # m and to each side: only what is seen inside this tells where the robot is. At the border of its view things come in and floor seems to rise, and that border goes along with it
REST = .03                          # rad/s: a robot that stands still turns less than this. The gyro's own error is smaller
MOVED = .10                         # how much better a shifted position must fit before it is believed
BODY, ROOM = .17, .32               # m from the middle: nothing may be closer; closer than this costs extra
HIT, MISS, MOST = .9, -.35, 3.5     # how fast a cell turns into wall or floor, and how sure it can get


def wrap(a): return math.remainder(a, 2 * math.pi)
def ahead(pose, x, y): c, s = math.cos(pose[2]), math.sin(pose[2]); return pose[0] + c * x - s * y, pose[1] + s * x + c * y
def behind(pose, x, y): c, s = math.cos(pose[2]), math.sin(pose[2]); x, y = x - pose[0], y - pose[1]; return c * x + s * y, -s * x + c * y


def leaned(roll, pitch):
    a, b, c, d = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch); return np.array([[c, d * b, d * a], [0, a, -b], [-d, c * b, c * a]])


def points(rows, cols, raw, unit_mm, roll, pitch, height):
    """the robot's depth bytes as N x 3: from under the middle of the robot, level, with the height above the floor"""
    a = np.frombuffer(raw, np.uint8).reshape(rows, cols); v, u = np.nonzero((a > 0) & (a < 255)); z = a[v, u] * (unit_mm / 1000.)
    x, y = (u - (cols - 1) / 2) / (cols / 2) * math.tan(FOV[0] / 2), (v - (rows - 1) / 2) / (rows / 2) * math.tan(FOV[1] / 2); own = (z < .12) & (abs(x) > .1)         # up close, only the middle is not its own legs
    p = np.stack([z, -x * z, -y * z], 1)[~own] + LENS; return p @ leaned(roll, pitch).T + [0, 0, height]


def in_pipe(p):
    """Inside a pipe the floor rises on both sides, and the robot can walk on that. Takes the curve out of the heights up to EASY from
    the lowest line, so that only the steep part counts as a wall. Anywhere else it changes nothing"""
    q = p[(p[:, 2] < .16) & (p[:, 0] < 1.2) & (abs(p[:, 1]) < .45)]; q = q[::max(1, len(q) // 600)]
    if len(q) < 150: return p
    x, y, z = q.T; A = np.stack([x * x, x * y, y * y, x, y, np.ones_like(x)], 1); c, *_ = np.linalg.lstsq(A, z, rcond=None); w, v = np.linalg.eigh([[c[0], c[1] / 2], [c[1] / 2, c[2]]]); k, across = w[1], v[:, 1]
    if not .6 < k < 4 or abs(w[0]) > .3 * k or abs(across[1]) < .8 or np.quantile(abs(A @ c - z), .9) > .012: return p          # not round, or not lying along its way
    low = -float(across @ c[3:5]) / (2 * k); side = (q[:, :2] @ across) - low
    if np.subtract(*np.quantile(side, (.97, .03))) < .3: return p           # too narrow a strip to tell
    out = p.copy(); out[:, 2] -= k * np.minimum(abs(p[:, :2] @ across - low), EASY) ** 2; return out


def above(p, roll=0., pitch=0.):
    """How high every point lies above the ground at its place, by the rule of the robot's obstacle stop (tc_obstacle.c): outwards in each
    direction the ground may rise and fall like a slope, and the robot steps over what is lower than LOW. Also what lies behind a place where
    the ground goes down too much at once: 0 nothing, 1 it may be a slope whose beginning is out of sight, 2 it is an edge, 3 too little was
    seen to tell. roll, pitch: how the robot stands"""
    if not len(p): return np.zeros(0), np.zeros(0, int)
    z = p[:, 2]; r = np.hypot(p[:, 0], p[:, 1]); k = ((np.arctan2(p[:, 1], p[:, 0]) + SPAN) / (2 * SPAN) * SECTORS).astype(int).clip(0, SECTORS - 1); i = (r / PIECE).astype(int).clip(0, PIECES - 1); n = k * PIECES + i; count = np.bincount(n, minlength=SECTORS * PIECES); used = np.flatnonzero(count)
    begin = (np.cumsum(count) - count)[used]; count = count[used]; order = z[np.lexsort((z, n))]; low, lowest, highest = (order[(begin + c).clip(0, len(z) - 1)].tolist() for c in (count // 4, 1, count - 2))           # the ground in each piece: a quarter of its points lie lower
    a = (np.arange(SECTORS) + .5) / SECTORS * 2 * SPAN - SPAN; lean = np.stack([np.cos(a), np.sin(a), 0 * a], 1) @ leaned(roll, pitch).T; lean = (lean[:, 2] / np.hypot(lean[:, 0], lean[:, 1])).tolist()
    least, most = np.zeros((2, SECTORS * PIECES)); past = np.zeros(SECTORS * PIECES, int); end = np.full(SECTORS, np.inf); what = np.zeros(SECTORS, int); sector = -1
    for m, (at, enough) in enumerate(zip(used.tolist(), (count > 2).tolist())):            # plain numbers: with so few at a time numpy takes seven times as long, and a phone has to keep up
        if at // PIECES != sector:              # g: the ground where it was last seen, at a distance of last. It begins under the robot and goes on as the robot stands. onto: how much of that it rose, at rose, on something that may be lower again behind, like a pipe
            sector = at // PIECES; g = last = onto = rose = 0.; up, off = max(lean[sector], 0.), min(lean[sector], 0.); climbs = up; over = 0          # climbs: how the ground rose lately. It may go on like that where only few points show it
        x = (at % PIECES + .5) * PIECE; new = low[m]; first = last == 0; gap = x - last; down = g - RISE * gap; far = x > FIRST if first else gap > GAP + ROWS * (last - LENS[0]) ** 2
        top = g + (x * max(up, RISE if x < NEAR else 0.) if first else RISE * gap if over else RISE * min(gap, HIDDEN) + climbs * max(gap - HIDDEN, 0.))
        if enough and not over:
            level = g + x * off if first else g; under = level - onto; here = min(max(new, down), top)
            if new - level < (DROP if onto > .01 else DOWN) or far and (new - under < .03 * gap - .047 or lowest[m] - under < -.02 and highest[m] - lowest[m] > .015):          # behind a gap: too low for a step, or the far wall of a ditch
                over = what[sector] = 2 if new - level < -RISE * gap - .02 else 1; end[sector] = last + PIECE / 2
            else:
                if not first: part = min(gap / .15, 1.); climbs = min(max((1 - part) * climbs + part * (here - g) / gap, 0.), RISE)
                lift = max(here - x * up, 0.) if first else onto + here - g if new > top else 0. if x - rose > .12 else max(onto + min(here - g, 0.), 0.)
                if onto == 0 and lift > 0: rose = x
                g, last, onto = here, x, lift; least[at] = most[at] = here; continue
        least[at], most[at] = down, top; past[at] = 3 if far else 0
    return z - np.clip(z, least[n], most[n]), np.where(r > end[k], what[k], past[n])


class Track:
    """x, y, yaw from the speeds the robot reports and the gyro. Its drift is learned while the robot stands still"""
    def __init__(s): s.x = s.y = s.yaw = s.bias = s.still = 0.; s.v = (0., 0., 0.); s.last = s.told = None
    def gyro(s, t, z, heading=None):
        """heading is the robot's own sum of its gyro, whose error it has already taken out. It is better than one made here from messages that come late or not at all"""
        dt = t - s.last if s.last is not None else 0; s.last = t; turned = wrap(heading - s.told) if None not in (heading, s.told) else None; s.told = heading
        if not 0 < dt < .5: return              # lost messages: no guess
        s.still = s.still + dt if s.v == (0, 0, 0) and abs(z - s.bias) < REST else 0.           # a turn begins before the robot reports a speed, and ends after
        if s.still > 1: s.bias += (z - s.bias) * min(1, dt / 3); return
        w = z - s.bias if turned is None else turned / dt; m = s.yaw + w * dt / 2; vx, vy, _ = s.v
        s.x += (vx * math.cos(m) - vy * math.sin(m)) * dt; s.y += (vx * math.sin(m) + vy * math.cos(m)) * dt; s.yaw = wrap(s.yaw + w * dt)
    @property
    def pose(s): return s.x, s.y, s.yaw


def relief(a, b, moved, turned, shares=np.arange(0, 1.3, .125)):
    """how badly the ground in cloud b fits the ground in the earlier cloud a if the robot has come this share of moved, seen from a. Metres, or NaN with too little in both"""
    n, c = 64, .02; i, j = np.floor(a[:, 0] / c).astype(int), np.floor(a[:, 1] / c).astype(int) + n // 2; ok = (i >= 0) & (i < n) & (j >= 0) & (j < n); k = i[ok] * n + j[ok]; m = np.bincount(k, minlength=n * n); z = np.full(n * n, np.nan); f = m > 0; z[f] = np.bincount(k, a[ok, 2], minlength=n * n)[f] / m[f]
    b = b[(b[:, 0] < 1.1) & (abs(b[:, 1]) < .7)]; x, y = ahead((0., 0., turned), b[:, 0], b[:, 1]); i, j = (np.floor((v[None] + shares[:, None] * d) / c).astype(int) + o for v, d, o in ((x, moved[0], 0), (y, moved[1], n // 2))); ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
    d = np.where(ok, z[np.where(ok, i * n + j, 0)], np.nan) - b[:, 2]; out = np.full(len(shares), np.nan)
    for k, r in enumerate(d):
        r = r[np.isfinite(r)]
        if len(r) >= 60: out[k] = np.minimum(abs(r - np.median(r)), .03).mean()
    return out


def rise(p):
    """the edge of the first thing that rises from the floor ahead, also if it is low: how far away, and how far to turn to face it straight on. None if there is no clear line"""
    q = p[(p[:, 0] > .10) & (p[:, 0] < .65) & (abs(p[:, 1]) < .24)]
    if len(q) < 80: return None
    n, c = 24, .02; i, j = (q[:, 0] / c).astype(int), np.floor(q[:, 1] / c).astype(int) + n // 2; k = i * n + j; m = np.bincount(k, minlength=40 * n); z = np.where(m > 0, np.bincount(k, q[:, 2], minlength=40 * n) / np.maximum(m, 1), np.nan).reshape(40, n); up = z[3:] - z[:-3] > .018; at = []
    for j in np.flatnonzero(up.any(0)): at.append(((up[:, j].argmax() + 2.5) * c, (j - n // 2 + .5) * c))
    if len(at) < 7: return None
    x, y = np.array(at).T; a, b = max(((k, float(np.median(x - k * y))) for k in np.arange(-1, 1.01, .1)), key=lambda l: (abs(x - l[0] * y - l[1]) < .03).sum())
    for _ in range(3):
        ok = abs(x - a * y - b) < .03
        if ok.sum() < 7 or np.ptp(y[ok]) < .14: return None
        a, b = np.polyfit(y[ok], x[ok], 1)
    return float(b), -math.atan(a)


def spread(a, r):
    """a grown by r cells in every direction"""
    out = a.copy(); n = a.shape[0]
    for i in range(-r, r + 1):
        w = int(math.sqrt(r * r - i * i))
        for j in range(-w, w + 1): out[max(0, i):n + min(0, i), max(0, j):n + min(0, j)] |= a[max(0, -i):n + min(0, -i), max(0, -j):n + min(0, -j)]
    return out


class Map:
    def __init__(s): s.sure, s.marks = np.zeros((2, SIDE, SIDE), np.float32); s.fix = (0., 0., 0.); s.sweeps = 0; s.ranges = np.full(RAYS, np.nan); s.clear = np.zeros(RAYS); s.avoid, s.trod, s.down = np.zeros((3, SIDE, SIDE), bool); s.above = None; s.knew = False          # sure[x, y]: above 0 is an obstacle, below 0 floor; marks: everything that stands out, also what it walks under, to know the place again; fix takes Track's pose onto the map; avoid: where it got stuck, for good; trod: where it has been; down: here the ground goes down out of sight, a slope or an edge; above: what above() said about the last picture; knew: the last picture was recognised
    wall = property(lambda s: s.sure > .5)
    floor = property(lambda s: s.sure < -.3)
    @staticmethod
    def cell(x, y): return math.floor(x / CELL) + SIDE // 2, math.floor(y / CELL) + SIDE // 2
    @staticmethod
    def middle(i, j): return (i - SIDE // 2 + .5) * CELL, (j - SIDE // 2 + .5) * CELL
    def pose(s, track): x, y = ahead(s.fix, track[0], track[1]); return x, y, wrap(s.fix[2] + track[2])

    @staticmethod
    def rays(p, roll=0., pitch=0.):
        """nearest obstacle in each of RAYS directions, right to left, or NaN; and how far the floor is seen"""
        return Map._rays(p, *Map.over(p, roll, pitch)[:2])[:2]

    @staticmethod
    def over(p, roll, pitch):
        """what above() says, and the heights by which to tell things apart. In a pipe the sides are its marks, and may be walked on a little"""
        q = in_pipe(p)
        if q is p: z, past = above(p, roll, pitch); return z, past, z
        return q[:, 2], np.zeros(len(p), int), p[:, 2]

    @staticmethod
    def _rays(p, z, past):
        """also in which directions the ground goes down out of sight, where clear ends"""
        r, a = np.hypot(p[:, 0], p[:, 1]), np.arctan2(p[:, 1], p[:, 0]); i = np.rint((a + HALF) / (2 * HALF) * (RAYS - 1)).astype(int); ok = (i >= 0) & (i < RAYS) & (r < FAR); r, i, z, past = r[ok], i[ok], z[ok], past[ok]
        hit = (z > LOW) & (z < HIGH); near = np.full(RAYS, np.nan); far = np.zeros(RAYS); down = np.zeros(RAYS, bool)
        for k in np.unique(i[hit]):
            d = np.sort(r[hit & (i == k)]); d = d[d < d[0] * 1.08 + .02]
            if len(d) > 1: near[k] = np.median(d)           # one lonely pixel is noise
        flat = (z < LOW) & (z >= DROP) & (past == 0); np.maximum.at(far, i[flat], r[flat]); low = (past == 2) | (z < DROP) & (past == 0); down[i[past == 1]] = True
        for k in np.unique(i[low]):             # the danger is the edge, where the floor ends, not the lower floor behind it
            if (low & (i == k)).sum() > 1: edge = r[flat & (i == k) & (r < r[low & (i == k)].min())]; near[k] = np.fmin(near[k], edge.max() if len(edge) else .15)
        clear = np.where(np.isfinite(near), near - CELL, far); return near, np.where(down, np.minimum(clear, far), clear), down & ~(near < far)

    def glance(s, p, roll=0., pitch=0.):
        """what is ahead now, without drawing it. Returns where the ground goes down out of sight"""
        z, past, high = s.over(p, roll, pitch); s.above = high, past; s.ranges, s.clear, down = s._rays(p, z, past); return down

    def see(s, p, track, roll=0., pitch=0.):
        """one depth picture, taken at Track's pose"""
        down = s.glance(p, roll, pitch); near, clear = s.ranges, s.clear; angle = np.linspace(-HALF, HALF, RAYS); at = s.pose(track); hit = np.isfinite(near); seen = s.outstanding(p, s.above[0])
        inner = seen[(np.hypot(*seen.T) < INNER[0]) & (abs(np.arctan2(seen[:, 1], seen[:, 0])) < INNER[1])]
        if len(inner) > 15 and s.sweeps > 10: at = s._match(inner[::max(1, len(inner) // 150)], at, track)
        else: s.knew = False
        s.sweeps += 1; change = np.zeros_like(s.sure); d = np.arange(.12, FAR, CELL * .8)[:, None]; a = at[2] + angle; i, j = (np.floor((c + d * f) / CELL).astype(int) + SIDE // 2 for c, f in ((at[0], np.cos(a)), (at[1], np.sin(a))))
        ok = (d < clear) & (i >= 0) & (i < SIDE) & (j >= 0) & (j < SIDE); change[i[ok], j[ok]] = MISS
        for k in (.5, 1.5): x, y = (np.floor((c + (clear[down] + k * CELL) * f) / CELL).astype(int) + SIDE // 2 for c, f in ((at[0], np.cos(a[down])), (at[1], np.sin(a[down])))); v = (x >= 0) & (x < SIDE) & (y >= 0) & (y < SIDE); s.down[x[v], y[v]] = True
        s.down[change == MISS] = False
        i, j = (np.floor((c + near[hit] * f) / CELL).astype(int) + SIDE // 2 for c, f in ((at[0], np.cos(a[hit])), (at[1], np.sin(a[hit])))); ok = (i >= 0) & (i < SIDE) & (j >= 0) & (j < SIDE); change[i[ok], j[ok]] = HIT
        s.sure = np.clip(s.sure + change, -MOST, MOST); s.sure[s.avoid] = MOST; s.stand(at)
        i, j = (np.floor(c / CELL).astype(int) + SIDE // 2 for c in ahead(at, *seen.T)); ok = (i >= 0) & (i < SIDE) & (j >= 0) & (j < SIDE); i, j = np.unique(np.stack([i[ok], j[ok]]), axis=1)
        x, y = behind(at, *((g - SIDE // 2 + .5) * CELL for g in np.ogrid[:SIDE, :SIDE])); s.marks[(x > .15) & (abs(y) < .6 * x) & (x < .9 * FAR)] *= .96; s.marks[i, j] = np.minimum(s.marks[i, j] + HIT, MOST); return at

    @staticmethod
    def outstanding(p, z):
        """where something rises from the ground, at any height, as N x 2 seen from the robot, every place once"""
        q = p[(z > LOW) & (np.hypot(p[:, 0], p[:, 1]) < FAR), :2]; cells, first, n = np.unique(np.floor(q / (CELL / 2)).astype(int), axis=0, return_index=True, return_counts=True); return q[first[n > 1]]

    def stand(s, at):
        """where the robot is there is floor"""
        i, j = s.cell(*at[:2]); r = 3
        if r <= i < SIDE - r and r <= j < SIDE - r: q = s.sure[i - r:i + r + 1, j - r:j + r + 1]; q[q == 0] = -1; s.trod[i - r:i + r + 1, j - r:j + r + 1] = True; s.down[i - r:i + r + 1, j - r:j + r + 1] = False

    def _match(s, seen, at, track):
        """tries small shifts and turns, and keeps the one where what it sees lies best on what it knows. That also shows when the feet slip or the robot is held up"""
        r, a = np.hypot(*seen.T), np.arctan2(seen[:, 1], seen[:, 0]); w = np.clip(s.marks, 0, 2); w = (w + .6 * (np.roll(w, 1, 0) + np.roll(w, -1, 0) + np.roll(w, 1, 1) + np.roll(w, -1, 1))) / 3.4
        t = np.arange(-4, 5) * .012; m = np.arange(-4, 5) * .02; T, X, Y = np.meshgrid(t, m, m, indexing='ij'); T, X, Y = T.ravel(), X.ravel(), Y.ravel(); b = at[2] + T[:, None] + a
        x, y = ((c + D[:, None] + r * f(b)) / CELL + SIDE // 2 - .5 for c, D, f in ((at[0], X, np.cos), (at[1], Y, np.sin))); i, j = np.floor(x).astype(int), np.floor(y).astype(int); fx, fy = x - i, y - j; i, j = np.clip(i, 0, SIDE - 2), np.clip(j, 0, SIDE - 2)
        v = (w[i, j] * (1 - fx) * (1 - fy) + w[i + 1, j] * fx * (1 - fy) + w[i, j + 1] * (1 - fx) * fy + w[i + 1, j + 1] * fx * fy).mean(1); v = v - MOVED * (np.hypot(X, Y) / .06 + abs(T) / .05); best = int(v.argmax()); s.knew = bool(v[best] >= .25)
        if not s.knew: return at                 # nothing it knows
        k = .5; new = at[0] + k * X[best], at[1] + k * Y[best], wrap(at[2] + k * T[best]); f = wrap(new[2] - track[2]); c, q = math.cos(f), math.sin(f); s.fix = new[0] - c * track[0] + q * track[1], new[1] - q * track[0] - c * track[1], f; return new

    def bump(s, at, d):
        """the robot itself refused to walk on: remember what is there"""
        for y in (-.05, 0, .05): i, j = s.cell(*ahead(at, d, y)); 0 <= i < SIDE and 0 <= j < SIDE and s.sure.__setitem__((i, j), MOST)

    def shut(s, hole, at):
        """the floor at hole stays out of sight, also from near: an edge, for the map. So is all that goes down out of sight close to the robot"""
        s.bump((*hole, at[2]), 0.); i, j = s.cell(*at[:2]); I, J = np.ogrid[:SIDE, :SIDE]; near = s.down & ((I - i) ** 2 + (J - j) ** 2 < (.45 / CELL) ** 2); s.sure[near] = MOST

    def shun(s, at, d, half=.20):
        """it got stuck d ahead, on something too low to count as an obstacle: never plan a way over it again"""
        for y in np.arange(-half, half + .01, CELL / 2):
            i, j = s.cell(*ahead(at, d, y))
            if 0 <= i < SIDE and 0 <= j < SIDE: s.avoid[i, j] = True; s.sure[i, j] = MOST

    def open(s, at, angle, most):
        """how far the robot can go in this direction, seen from it, without its feet leaving the floor it has seen or stood on: up to most, in metres"""
        d = 0.
        while d < most - .01:
            for y in (-.12, -.06, 0., .06, .12):
                i, j = s.cell(*ahead((at[0], at[1], at[2] + angle), BODY + d + CELL, y))
                if not (0 <= i < SIDE and 0 <= j < SIDE) or s.down[i, j] or not s.trod[i, j] and not s.sure[i, j] < 0: return d
            d += CELL
        return min(d, most)

    def costs(s, at, unknown=3.):
        """what each cell costs to cross; inf is not possible"""
        wall = s.wall; c = np.where(s.floor, 1., unknown); c[spread(wall, round(ROOM / CELL))] += 4; c[spread(s.down & ~wall, round(BODY / CELL) + 1)] += 2; tight = spread(wall, round(BODY / CELL)); i, j = s.cell(*at[:2]); I, J = np.ogrid[:SIDE, :SIDE]
        c[tight] = np.inf; near = (I - i) ** 2 + (J - j) ** 2 <= (.25 / CELL) ** 2; c[near & tight & ~wall] = 12; c[[0, -1]] = c[:, [0, -1]] = np.inf; return c     # already too close to something: it may walk out

    def reach(s, at, goal=None, unknown=3.):
        """distances from the robot to every cell, and where each was reached from. Stops early at the goal cell"""
        i, j = s.cell(*at[:2])
        if not (0 < i < SIDE - 1 and 0 < j < SIDE - 1): return None, None
        c = s.costs(at, unknown); known = np.argwhere(s.sure != 0); lo, hi = (known.min(0), known.max(0)) if len(known) else ((i, j), (i, j)); m = 12; box = [min(lo[0], i), hi[0], min(lo[1], j), hi[1]]
        if goal: box = [min(box[0], goal[0]), max(box[1], goal[0]), min(box[2], goal[1]), max(box[3], goal[1])]
        mask = np.ones_like(c, bool); mask[max(0, box[0] - m):box[1] + m, max(0, box[2] - m):box[3] + m] = False; c[mask] = np.inf; c = c.ravel().tolist(); start = i * SIDE + j; end = goal[0] * SIDE + goal[1] if goal else -1
        dist, came = [math.inf] * (SIDE * SIDE), [-1] * (SIDE * SIDE); dist[start] = 0.; heap = [(0., start)]; around = [(n * SIDE + k, CELL * math.hypot(n, k) / 2) for n in (-1, 0, 1) for k in (-1, 0, 1) if n or k]; c[start] = min(c[start], 12)
        while heap:
            d, n = heapq.heappop(heap)
            if d > dist[n]: continue
            if n == end: break
            for step, l in around:
                k = n + step; e = d + l * (c[n] + c[k])
                if e < dist[k]: dist[k] = e; came[k] = n; heapq.heappush(heap, (e, k))
        return np.array(dist).reshape(SIDE, SIDE), came

    def no_place(s, dist):
        """where it should not end up: out of reach, or nearer to something than its body allows. It may walk out of such a place, never into one"""
        return ~np.isfinite(dist) | spread(s.wall, round(BODY / CELL))

    def path(s, at, x, y, slack=.35):
        """points from the robot to x, y, or to the nearest place within slack that can be reached; None if there is no way"""
        g = s.cell(x, y)
        if not (0 < g[0] < SIDE - 1 and 0 < g[1] < SIDE - 1): return None
        dist, came = s.reach(at, g)
        if dist is None: return None
        no = s.no_place(dist)
        if no[g]:
            I, J = np.ogrid[:SIDE, :SIDE]; off = np.hypot(I - g[0], J - g[1]) * CELL; off[no] = np.inf; g = np.unravel_index(off.argmin(), off.shape)
            if off[g] > slack: return None
        return s.trail(came, g)

    def trail(s, came, g):
        n, out = int(g[0]) * SIDE + int(g[1]), []
        while n >= 0: out.append(s.middle(n // SIDE, n % SIDE)); n = came[n]
        return out[::-1]

    def blocked(s, path):
        """something new stands on the path"""
        t = spread(s.wall, round(BODY / CELL) - 1); return any(t[s.cell(*p)] for p in path[4:])

    def unseen(s, path, at):
        """the first point of the path just ahead whose floor was never seen, or None. From there on it could be stairs or glass. Where the ground goes down out of sight it may go a little nearer, to look, but not with a foot beside its path either"""
        for x, y in path:
            a, b = behind(at, x, y); r = math.hypot(a, b)
            if .15 < r < .36 and a > 0 and (max(abs(x), abs(y)) > CELL * (SIDE // 2 - 1) or s.sure[s.cell(x, y)] == 0 and (r < LOOK or not s.down[s.cell(x, y)])): return x, y
        i, j = s.cell(*at[:2]); r = 7; i0, j0 = max(0, i - r), max(0, j - r); c = np.argwhere(s.down[i0:i + r + 1, j0:j + r + 1] & (s.sure[i0:i + r + 1, j0:j + r + 1] <= .5))
        if len(c): X, Y = s.middle(c[:, 0] + i0, c[:, 1] + j0); a, b = behind(at, X, Y); n = np.flatnonzero((a > 0) & (a < LOOK) & (abs(b) < BODY + CELL / 2)); return (float(X[n[0]]), float(Y[n[0]])) if len(n) else None

    def edges(s, at, skip=()):
        """where known floor ends in the unknown, nearest and largest first: (cost, x, y, path)"""
        dist, came = s.reach(at, unknown=np.inf)
        if dist is None: return []
        new = s.sure == 0; beside = np.zeros_like(new); beside[1:] |= new[:-1]; beside[:-1] |= new[1:]; beside[:, 1:] |= new[:, :-1]; beside[:, :-1] |= new[:, 1:]; edge = s.floor & beside; left = set(map(tuple, np.argwhere(edge))); out = []
        while left:
            group, todo = [], [left.pop()]
            while todo:
                c = todo.pop(); group.append(c)
                for n in (-1, 0, 1):
                    for k in (-1, 0, 1):
                        q = c[0] + n, c[1] + k
                        if q in left: left.remove(q); todo.append(q)
            if len(group) < 5: continue
            c = np.array(group); mid = c.mean(0); x, y = s.middle(*c[np.hypot(*(c - mid).T).argmin()])
            if any(math.hypot(x - a, y - b) < .3 for a, b in skip): continue
            i, j = s.cell(x, y); r = 7; part = dist[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]             # near enough to look at it
            if part.size == 0 or not np.isfinite(part).any(): continue
            k = np.unravel_index(part.argmin(), part.shape); g = max(0, i - r) + k[0], max(0, j - r) + k[1]; out.append((float(dist[g]) - .03 * len(group), x, y, s.trail(came, g)))
        return sorted(out, key=lambda e: e[0])

    def room(s, width=.15):
        """m straight ahead of the lens until something is in the way of the body"""
        a = np.linspace(-HALF, HALF, RAYS); r = s.ranges; ok = np.isfinite(r) & (abs(r * np.sin(a)) < width); return float((r[ok] * np.cos(a[ok])).min()) if ok.any() else FAR


def steer(path, at, speed=.10, spin=.8):
    """(forward, left, turn) along the path. It looks ahead with its only sensor, so it turns first and then walks"""
    p = np.array(path); near = int(np.hypot(p[:, 0] - at[0], p[:, 1] - at[1]).argmin()); target = p[min(len(p) - 1, near + 5)]; x, y = behind(at, *target); off = math.atan2(y, x); turn = max(-spin, min(spin, 2 * off))
    return (speed * max(.3, math.cos(off) ** 3) if abs(off) < .6 else 0.), 0., turn
