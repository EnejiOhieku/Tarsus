"""Notices when the robot is stuck, and the moves that get it free. No clock, no network and no user interface here: guide.py feeds
it and passes on what it wants, in the app and in the ROS node alike.

Nothing on the robot measures how far it has come. So several signs must agree: what the gyro says, how the feet are loaded, and
whether the ground ahead comes nearer. The numbers were chosen with the simulated robot, on ../tarsus_rl/stuck.py. They will need
another look on the real one.
"""
import collections, math
import numpy as np
import places
from places import ahead, behind, wrap

SPAN, EVERY = 2., .4                # s: how much it looks back on, and how often
JERKS = .25, .30, .40, .50          # rad/s, standard deviation of the gyro's yaw. A robot that gets on turns more evenly than the first. The second counts with a lifted foot, the third when it also swings aside: then without the depth sensor. The fourth counts alone, if it lasts for LONG looks back and no ground comes nearer
LONG = 13
PROOF = 5                           # a look back gives 2 points if senses of different kinds agree, 1 if only the gyro says so. At so many in a row it is stuck: after 3 looks, or 5
LIFTED = .22                        # share of the time that a foot carries weight. In every gait here it should be at least half
ASIDE = .20                         # rad off the course it was told, in SPAN
TIPPING = math.radians(6)           # more tilt than SPAN ago
NO_TURN = .3                        # share of the turn it was told
UNDERFOOT = .05                     # m: only ground lower than this is compared. Walls and big pipes look different from every place
FAINT = .1, .001                    # how much better, and by how many metres, the ground must fit to say whether it came nearer
FEET = 'right front', 'right middle', 'right rear', 'left front', 'left middle', 'left rear'

# How it walks to get free: BodyCommand fields. gait 1 tripod, 2 ripple. In the simulation the wave gait was the worst at this
RIPPLE = dict(gait=2, period=1.1, duty=.70, step_height=.050, height=.095)
TRIPOD = dict(gait=1, period=.9, duty=.57, step_height=.050, height=.095)
LEVEL = dict(gait=2, height=.095)
PACE, TURN = .10, .5                # m/s, rad/s
TRIES = 3
LEANS = math.radians(10)            # from here the tripod gait may tip it over
BACK, ASIDE_BY = .13, .20           # m
ENOUGH = .35, .9                    # m or rad it was told to go without a sign of being stuck: then it is free
CAREFUL = 8.                        # s it keeps the high steps after that


class Stuck(Exception): pass
UNSEEN = 'it cannot see the floor ahead'
class InTheWay(Exception): """the obstacle stop holds it, or it cannot see the floor ahead: another way is needed, not higher steps"""


class Watch:
    """state: '' it is not asked to move, 'moving', 'unknown', or 'stuck', with why in words. signs: what it noticed last"""
    def __init__(s): s.clear()
    def clear(s): s.rows, s.clouds = collections.deque(), collections.deque(); s.v = (0., 0., 0.); s.lean = (0., 0.); s.load = [1.] * 6; s.at = (0., 0., 0.); s.state = s.why = ''; s.signs = {}; s.looked = s.since = 0.; s.again = s.long = 0

    def status(s, v, roll, pitch): s.v = tuple(v); s.lean = roll, pitch
    def feet(s, load): s.load = list(load)
    def gyro(s, t, z):
        """every message. z: rad/s, to the left"""
        dt = t - s.rows[-1][0] if s.rows else 0.
        if not 0 <= dt < .5: s.rows.clear(); s.clouds.clear(); s.state = ''; s.again = s.long = 0; dt = 0.          # a gap: begin anew
        x, y, a = s.at; m = a + z * dt / 2; s.at = x + (s.v[0] * math.cos(m) - s.v[1] * math.sin(m)) * dt, y + (s.v[0] * math.sin(m) + s.v[1] * math.cos(m)) * dt, a + z * dt
        s.rows.append((t, *s.v, z, math.hypot(*s.lean), *s.load, *s.at))
        while s.rows[0][0] < t - SPAN: s.rows.popleft()
    def cloud(s, t, p):
        """the depth points under the robot, level, with their height. t: when the picture was taken, which is a little before it is here"""
        if s.clouds and t - s.clouds[-1][0] < .18: return
        s.clouds.append((t, p[p[:, 2] < UNDERFOOT], next((r[12:15] for r in reversed(s.rows) if r[0] <= t + .005), s.at)))
        while s.clouds[0][0] < t - 2.1: s.clouds.popleft()

    def ground(s):
        """'still', 'nearer' or '': does the ground ahead come nearer as it should? Compares depth pictures 1.6 s apart"""
        if not s.clouds: return ''
        fits = []          # its clouds are cut already
        for t, p, at in list(s.clouds)[-3:]:
            old = min(s.clouds, key=lambda c: abs(t - c[0] - 1.6))
            if abs(t - old[0] - 1.6) > .3 or min(len(p), len(old[1])) < 60: continue
            x, y = behind(old[2], *at[:2])
            if math.hypot(x, y) > .05: fits.append(places.relief(old[1], p[::max(1, len(p) // 1200)], (x, y), at[2] - old[2][2]))
        if not fits: return ''
        f = np.mean(fits, 0); here, there = f[:3], f[6:10]
        if np.isnan(here).all() or np.isnan(there).all(): return ''
        here, there = np.nanmin(here), np.nanmin(there); d = there - here; share = d / (there + here + 1e-5); return 'still' if share > FAINT[0] and d > FAINT[1] else 'nearer' if share < -FAINT[0] and d < -FAINT[1] else ''

    def look(s, t, match=None):
        """call it often. match: 'still', 'nearer' or '' from comparing with the map. Returns the state"""
        if t - s.looked < EVERY - .01: return s.state
        s.looked = t; a = np.array(s.rows); n = len(a)
        if n < 15 or a[-1, 0] - a[0, 0] < .85 * SPAN: return s.state
        dt = (a[-1, 0] - a[0, 0]) / (n - 1); told, turn = math.hypot(*np.sum(a[:, 1:3], 0)) * dt, a[:, 3].sum() * dt; yaw = a[-1, 14] - a[0, 14]
        if told < .06 and abs(turn) < .5: s.state, s.why, s.signs, s.again, s.long = '', '', {}, 0, 0; return s.state
        carries = (a[:, 6:12] > .05).mean(0); foot = int(carries.argmin()); jerk = float(a[:, 4].std()); k = max(1, round(.4 / dt)); tips = a[-k:, 5].mean() - a[:k, 5].mean(); ground = s.ground() if told >= .06 else ''
        g = s.signs = dict(no_turn=abs(turn) > .5 and yaw / turn < NO_TURN, jerks=jerk > JERKS[0], lifted=float(carries[foot]) < LIFTED, aside=abs(yaw - turn) > ASIDE, tips=bool(tips > TIPPING), ground=ground, match=match or '', jerk=jerk, carries=float(carries[foot]), told=told)
        felt = g['jerks'] or g['lifted'] or g['aside'] or g['tips']; seen = ground == 'still' or match == 'still' and ground != 'nearer' and (g['lifted'] or g['tips'])
        s.long = s.long + 1 if told >= .06 and jerk > JERKS[3] and ground != 'nearer' else 0
        points = PROOF if s.long >= LONG else 2 if g['no_turn'] or told >= .06 and (seen and felt or jerk > JERKS[1] and g['lifted'] and ground != 'nearer') else 1 if told >= .06 and jerk > JERKS[2] and g['aside'] and ground != 'nearer' else 0          # turning on the spot, the gyro alone knows. The map saying it moves is no proof: along a pipe or a wall it always fits
        if not points: s.again = 0; s.state, s.why = ('moving' if ground == 'nearer' or not felt and told >= .06 or abs(turn) > .5 and told < .06 else 'unknown'), ''; return s.state
        s.again += points; s.why = ', and '.join(w for w in ('it was told to turn and the gyro shows none' if g['no_turn'] else '', 'its legs walk but the ground ahead does not come nearer' if seen else '', f'the {FEET[foot]} foot hangs in the air' if g['lifted'] else '', 'it swings aside' if g['aside'] and not g['no_turn'] else '', 'it tilts more and more' if g['tips'] else '', 'it jerks from side to side' if g['jerks'] and not g['lifted'] and not g['aside'] else '') if w)
        s.state = 'stuck' if s.again >= PROOF else 'unknown'; return s.state


# The moves. Generators of (forward, left, turn, how to walk), run by guide.py. Speeds and ways of walking only, never single joints
def free(g, toward, first=0, why=''):
    """stands level, then tries up to TRIES ways to get on in the direction of toward (forward, left, turn), from number first on. Returns how many it took, or raises Stuck(why) or InTheWay"""
    f, l, t = toward; angle = math.atan2(l, f) if math.hypot(f, l) > .02 else None; spin = math.copysign(TURN, t or 1); end = g.clock() + .6
    if angle is not None and abs(angle) > .8 and g.open(angle, .06) < .05: angle = 0.; g.want_then = (PACE, 0., 0.)         # to the side or back, onto floor it never saw: no. Then ahead
    while g.clock() < end: yield 0., 0., 0., LEVEL
    for n in range(first, TRIES):
        if n: yield from _walk(g, math.pi + (angle or 0.), BACK)
        if n == 1 and angle is not None and abs(angle) < .6: yield from _straight_on(g); angle = 0.
        if n == 2: yield from _walk(g, *_aside(g, angle or 0.))
        why = yield from _push(g, angle, spin, TRIPOD if n == 1 and math.hypot(g.m.roll, g.m.pitch) < LEANS else RIPPLE)
        if not why: return n + 1
    if why == UNSEEN: raise InTheWay(why)
    raise Stuck(why or 'every way was tried')


def _walk(g, angle, d):
    """d metres in a direction, but only over floor that it has seen"""
    far = g.open(angle, d); at, end = g.track.pose, g.clock() + 1.5 + 2 * far / PACE
    if far < .04: return
    while math.hypot(g.track.x - at[0], g.track.y - at[1]) < far and g.clock() < end and g.open(angle, .04) >= .04: yield PACE * math.cos(angle), PACE * math.sin(angle), 0., RIPPLE
    yield 0., 0., 0., LEVEL


def _straight_on(g):
    """turns until the edge ahead lies across its way"""
    end, got = g.clock() + .5, []
    while g.clock() < end: yield 0., 0., 0., LEVEL; e = g.cloud is not None and places.rise(g.cloud); e and got.append(e[1])
    a = float(np.median(got)) if got else 0.
    if .09 < abs(a) < .8:
        for w in g._turn(a): yield (*w, RIPPLE)


def _aside(g, angle):
    """which way, and how far, to come out 10 to 20 cm further left or right: where it has seen the floor, and the obstacle is lower. It hardly ever sees the floor right beside it, so mostly ahead and to the side"""
    best = -9., angle, 0.
    for side in (1, -1):
        p = g.cloud; z = p[(p[:, 0] > .12) & (p[:, 0] < .5) & (side * p[:, 1] > .05) & (side * p[:, 1] < .40), 2] if p is not None else []; high = float(np.quantile(z, .9)) if len(z) > 20 else .05
        for a in (90, 60, 45): a = math.radians(a); d = g.open(angle + side * a, ASIDE_BY / math.sin(a)); best = max(best, (d * math.sin(a) - 2 * high, angle + side * a, d))
    return best[1:]


def _push(g, angle, spin, way):
    """walks on with high steps. Returns '' once it gets on, or why not"""
    g.watcher.clear(); began, x, y, yaw = g.clock(), *g.track.pose; held = 0.
    while True:
        t = g.clock() - began; off = wrap(g.track.yaw - yaw)
        if angle is None: gone, enough, want = abs(off), ENOUGH[1], (0., 0., spin)
        else:
            gone, enough, want = math.hypot(g.track.x - x, g.track.y - y), ENOUGH[0], (PACE * math.cos(angle), PACE * math.sin(angle), max(-.3, min(.3, -off)))
            if abs(angle) < .8:
                held = held or t if g.m.forward_blocked else 0.
                if held and t - held > .8: yield from _walk(g, math.pi, BACK); raise InTheWay
                if g.map.unseen([ahead(g.pose, d * math.cos(angle), d * math.sin(angle)) for d in (.2, .25, .3, .35)], g.pose): return UNSEEN
            elif g.open(angle, .06) < .05: return 'it has not seen the floor on that side'
        if g.watcher.state == 'stuck' and t > 2.6: return g.watcher.why
        if gone >= enough and not g.watcher.again: return ''
        if t > 9: return '' if gone > .5 * enough and not g.watcher.again else 'it hardly moves'          # on a steep slope its legs allow less speed
        yield (*want, way)
