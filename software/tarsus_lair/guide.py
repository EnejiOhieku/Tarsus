"""Goes to places, explores, finds things and follows people, with the map in places.py and the eyes in sight.py. All of it runs
on this phone or computer. No user interface and no network here: the app and the ROS node tarsus_guide feed it what the robot
sends, and pass on the speeds it wants.

    g = Guide(); g.start('find', 'ball'); ...; g.want            -> (forward, left, turn) or None when it is not driving
                                               g.how             -> None, or BodyCommand fields: walk like this, not as usual

It only ever asks for walking speeds and ways of walking. Standing up, the obstacle stop and every limit stay with the robot.
"""
import collections, math, threading, time
import numpy as np
import free, nose, places, report, sight
from places import ahead, behind, wrap

SPEED, SPIN = .10, .7               # m/s, rad/s
CLOSE = .45                         # m from the middle of the robot: how near it goes to a thing. The robot itself stops 30 cm before anything
KEEP = 1.4                          # m it keeps from a person it follows. Nearer, its low camera sees only legs, and does not know them as a person
LEGS = 6.                           # s it goes on by depth alone after the camera lost them
BLUR = .3                           # rad/s: turning faster, picture and heading are not of the same moment, and the map would smear
LOST = 'commands lost'              # the robot's word for a gap in the link: it stands, waits, and walks on when it hears commands again
SILENCE = 1.0                       # s without a sense, then it stands still
PATIENCE = 20.                      # s it waits for the sense, or the robot, to come back before it gives the task up
SURE = 3                            # times seen before a thing counts
ROUND = 4.                          # m from where it begins: how far it explores by itself. On open ground it would never end
CLEAR = .7                          # how sure the recognition must be for the report
SNIFFS = 16                         # places where it measures the gas before it says where that comes from
LEAK = 'gas leak'                   # the name that place gets on the map
WAITS = '. Waiting for the robot'
TASKS = {'go': 'go to a place', 'near': 'go near a place', 'face': 'turn to a direction', 'move': 'walk or turn a little', 'explore': 'look at everything it can reach', 'find': 'find a thing and walk up to it', 'follow': 'follow a person', 'home': 'come back to the start', 'around': 'turn around once and look', 'leak': 'follow the gas to where it comes from', 'sniff': 'measure the gas', 'inspect': 'inspect this place', 'free': 'get free'}


class Failed(Exception): pass


class Late:
    """how much later a message comes than the quickest ones did. The robot's clock and ours need not agree"""
    def __init__(s): s.least, s.at, s.now = None, 0.0, 0.0
    def __call__(s, stamp):
        t = time.monotonic(); d = t - stamp.sec - stamp.nanosec * 1e-9
        s.least = d if s.least is None or d < s.least or d - s.least > 30 else s.least + 1e-4 * (t - s.at); s.at = t; s.now = d - s.least; return s.now


class Guide:
    def __init__(s, detector=None, threads=True):
        s.lock = threading.RLock(); s.closed = threading.Event(); s.make = detector or sight.Detector; s.eyes = None; s.blind = ''; s.unit = 9.; s.speed = SPEED
        s.heard = dict.fromkeys(('status', 'imu', 'depth'), -9.); s.m = None; s.up = False; s.jpeg = None; s.now_seen = []; s.seen_n = 0; s.took = 0.; s.cloud = None; s.watch = False; s.newer = threading.Event()
        s.want = None; s.doing = s.result = ''; s.path = []; s.job = None; s.job_n = 0; s.ok = False; s.paused = 0.; s.poses = collections.deque(maxlen=120); s.since = s.last = 0.
        s.watcher = free.Watch(); s.recover = True; s.rescue = s.how = None; s.task = s.stuck = ''; s.anew = 0; s.careful = 0.          # recover: it gets itself free while it walks by itself. stuck: a person steers, and this is why it does not get on
        s.forget(); s.threads = [threading.Thread(target=f, daemon=True) for f in (s._drive, s._look) if threads]; [t.start() for t in s.threads]

    def forget(s):
        """a new map, starting here"""
        s.cancel('The map was cleared')
        with s.lock: s.track, s.map, s.things, s.names, s.air, s.notes = places.Track(), places.Map(), [], {}, nose.Air(), report.Notes(); s.watcher.clear(); s.placed = collections.deque(maxlen=100); s.toward, s.stuck, s.held, s.freed, s.calm = (SPEED, 0., 0.), '', None, None, 0; s.doubt = 0., 0.          # doubt: so far further on it stands on the map if it was not held when it seemed to be

    # what the robot sends. Any thread may call these
    def status(s, m, up):
        with s.lock:
            s.heard['status'] = time.monotonic(); s.m = m; s.up = up; s.track.v = (m.vx, m.vy, m.wz); s.watcher.status(s.track.v, m.roll, m.pitch); s.notes.walked(s.pose, getattr(m, 'battery_voltage', math.nan))
            if not s.rescue and s.task != 'free' and (math.hypot(m.vx, m.vy) > .02 or abs(m.wz) > .2): s.toward = s.track.v
            if not up or m.emote: s.watcher.clear(); s.stuck = ''
            if not up or m.stop_reason not in ('', LOST): s.cancel(m.stop_reason or 'The robot is not standing')
    def feet(s, load):
        with s.lock: s.watcher.feet(load)
    def imu(s, m):
        with s.lock:
            now = s.heard['imu'] = time.monotonic()
            if now - s.heard['status'] > SILENCE: s.track.v = (0., 0., 0.)
            q = getattr(m, 'orientation', None); s.track.gyro(now, m.angular_velocity.z, q and math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))); s.poses.append((now, s.track.pose, q and (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)), math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))))); s.watcher.gyro(now, m.angular_velocity.z - s.track.bias); s._notice(now)
    def _was(s, late):
        """where it was when it took a picture that comes late seconds after its time"""
        t = time.monotonic() - late; return next((p for at, p, _ in reversed(s.poses) if at <= t), s.track.pose) if late > .02 else s.track.pose
    def _leaned(s, late=0.):
        """roll and pitch at that time, from the motion sensor. The status has them too, but only 10 times a second, and the robot rocks as it walks"""
        t = time.monotonic() - late; return next((r for at, _, r in reversed(s.poses) if at <= t and r and t - at < .1), (s.m.roll, s.m.pitch))
    def depth(s, cols, rows, raw, late=0.):
        with s.lock:
            m = s.m; s.heard['depth'] = time.monotonic()
            if not m or not s.up or m.emote or len(raw) != rows * cols: return             # sitting, its legs are in front of the lens
            lean = s._leaned(late); s._ground(places.points(rows, cols, raw, s.unit, *lean, m.height), late, *lean)
    def _ground(s, cloud, late=0., roll=0., pitch=0.):
        now = time.monotonic(); s.cloud = cloud; s.watcher.cloud(now - late, cloud)
        if abs(s.m.wz) > BLUR: s.map.glance(cloud, roll, pitch)
        else:
            a = s.pose; s.map.see(cloud, s._was(late), roll, pitch); b = s.pose; u, v = s.doubt; k = ((b[0] - a[0]) * u + (b[1] - a[1]) * v) / (u * u + v * v + 1e-9); s.doubt = (u * min(1., max(0., 1 - k)), v * min(1., max(0., 1 - k)))            # what the map has put right is no doubt any more
            s.placed.append((now, s.pose, s.track.pose, s.map.knew))
    def gas(s, m):
        with s.lock: s.air.reading(m, s.pose)
    def picture(s, jpeg, late=0.):
        with s.lock: s.jpeg = (jpeg, s.map.pose(s._was(late)), s.m and (*s._leaned(late), s.m.height), s.cloud if s.fresh('depth') else None)
        s.newer.set()

    @property
    def pose(s): return s.map.pose(s.track.pose)
    def fresh(s, what): return time.monotonic() - s.heard[what] < SILENCE

    # seeing, in a thread of its own because it takes the longest
    def _look(s):
        while not s.closed.is_set():
            if not s.newer.wait(.2): s.now_seen = s.now_seen if s.jpeg else []; continue
            s.newer.clear()
            if not s.watch and s.job is None or not s.jpeg or not s.jpeg[2]: s.now_seen = []; continue
            try:
                s.eyes = s.eyes or s.make(); start = time.monotonic(); (jpeg, at, lean, cloud) = s.jpeg; found = s.eyes.see(jpeg); s.took = time.monotonic() - start; s.blind = ''
            except Exception as e: s.blind = f'{type(e).__name__}: {e}'; print('sight:', s.blind); s.now_seen = []; s.closed.wait(2); continue
            with s.lock:
                out = []
                for name, sure, box in found:
                    x, y, how = sight.place(box, cloud, *lean); X, Y = ahead(at, x, y); out.append(dict(name=name, sure=sure, box=box, x=X, y=Y, how=how, away=math.hypot(x, y), angle=math.atan2(y, x)))
                    if how != 'direction' and math.hypot(x, y) > .25: s._remember(name, sure, X, Y)
                s.now_seen = out; s.seen_n += 1

    def _remember(s, name, sure, x, y):
        near = [t for t in s.things if t['name'] == name and math.hypot(t['x'] - x, t['y'] - y) < .45]
        if near: t = min(near, key=lambda t: math.hypot(t['x'] - x, t['y'] - y)); k = max(.2, 1 / (t['n'] + 1)); t.update(x=t['x'] + k * (x - t['x']), y=t['y'] + k * (y - t['y']), n=t['n'] + 1, sure=max(sure, t['sure']), when=time.monotonic())
        else: s.things.append(dict(name=name, x=x, y=y, n=1, sure=sure, when=time.monotonic())); s.things = sorted(s.things, key=lambda t: t['when'])[-60:]

    def known(s, name=None, often=SURE, sure=0.):
        """things seen often enough to count, nearest first: name, x, y. With a name, also where it was more often taken for something else"""
        with s.lock:
            all_ = [t for t in s.things if t['n'] >= often and t['sure'] >= sure and name in (None, t['name'])]; same = lambda t, o: o is not t and math.hypot(t['x'] - o['x'], t['y'] - o['y']) < .20 and (o['n'], id(o)) > (t['n'], id(t))        # one thing with two names: the one seen more often
            return sorted((t for t in all_ if not any(same(t, o) for o in all_)), key=lambda t: math.hypot(t['x'] - s.pose[0], t['y'] - s.pose[1]))

    def floor_at(s, u, v):
        """the place on the map of a point in the camera picture, or None. A thing standing there counts before the floor behind it"""
        with s.lock:
            if not s.m or not s.up: return None
            lean = s.m.roll, s.m.pitch, s.m.height
            if s.cloud is not None and len(s.cloud):
                a, b, z = sight.shares(s.cloud, *lean); near = np.hypot((a - u) * 4 / 3, b - v); i = near < .03
                if i.sum() > 3: x, y = np.median(s.cloud[i, :2], 0); return ahead(s.pose, float(x), float(y))
            at = sight.floor_at(u, v, *lean); return at and ahead(s.pose, *at)

    def scene(s):
        """what it knows, in words, for a person or a language model"""
        with s.lock:
            x, y, a = s.pose; tell = lambda t: '%s at x %.2f, y %.2f (%s)' % (t['name'], t['x'], t['y'], where(s.pose, t['x'], t['y'])); out = [f'The robot is at x {x:.2f}, y {y:.2f}, heading {math.degrees(a):.0f} degrees, {math.hypot(x, y):.1f} m from the start.']
            out.append('Seen right now: ' + ('; '.join('%s, %.0f%% sure, %s' % (t['name'], 100 * t['sure'], f"{t['away']:.1f} m away, {side(t['angle'])}" if t['how'] != 'direction' else side(t['angle']) + ', distance unknown') for t in s.now_seen) or 'nothing it recognises') + '.')
            out.append('Things on the map: ' + ('; '.join(map(tell, s.known())) or 'none yet') + '.'); s.names and out.append('Named places: ' + '; '.join(tell(dict(name=n, x=p[0], y=p[1])) for n, p in s.names.items()) + '.')
            d = s.map.room(); out.append(f'Straight ahead: {"free for at least %.1f m" % d if d >= places.FAR else "something %.1f m away" % d}. Floor seen so far: {s.map.floor.sum() * places.CELL ** 2:.1f} square metres.')
            if s.air.here: out.append('Gas sensor: ' + s.smells())
            if s.blind: out.append('The camera recognition is not working.')
            return '\n'.join(out)

    def smells(s):
        """the gas sensor in words"""
        a = s.air; why = a.missing()
        if why: return why + '.'
        r = a.lately(8); x, y, most = a.most; return f'about {nose.about(a.ppm)} ppm of methane, {"ALARM" if a.alarm else "no alarm" if a.ppm < nose.FAINT else "there is some gas"}' + (', rising' if r and r[1] > .04 else ', falling' if r and r[1] < -.02 else '') + (f'. The most so far was {nose.about(most)} ppm at x {x:.2f}, y {y:.2f}' if most > nose.FAINT else '') + '. An estimate: it does not show that a place is safe.'

    def note(s, title, details='', grade='info', jpeg=None, at=None):
        """into the inspection report, with the place and the gas there"""
        with s.lock: return s.notes.add(title, details, grade, at or s.pose[:2], s.air.ppm, jpeg)
    def newest(s): return s.jpeg[0] if s.jpeg and s.fresh('status') else None

    # stuck?
    def _match(s, now):
        """'still', 'nearer' or '': has it moved on the map as far as its legs walked?"""
        p = [q for q in s.placed if now - q[0] < 2.1]
        if len(p) < 6 or sum(q[3] for q in p) < .7 * len(p): return ''
        (_, a, b, _), (_, c, d, _) = p[0], p[-1]; x, y = behind(b, *d[:2]); u, v = behind(a, *c[:2]); told = math.hypot(x, y)
        if told < .08: return ''
        share = (u * x + v * y) / told ** 2; return 'still' if share < .35 else 'nearer' if share > .7 else ''

    def _notice(s, now):
        """with every gyro message"""
        w = s.watcher; state = w.look(now, s._match(now))
        if w.looked != now: return
        if state != 'stuck': s.held = None
        else:                                   # it has not come as far as its legs walked: the map must not believe that
            s.held = s.held or next((p[1][:2] for p in s.placed if now - p[0] < free.SPAN + 1.), s.pose[:2]); x, y, a = s.track.pose; u, v, b = s.pose; f = wrap(b - a); c, q = math.cos(f), math.sin(f); s.map.fix = s.held[0] - c * x + q * y, s.held[1] - q * x - c * y, f; u, v = s.doubt[0] + u - s.held[0], s.doubt[1] + v - s.held[1]; k = min(1., .3 / (math.hypot(u, v) + 1e-6)); s.doubt = k * u, k * v
        if s.job: return
        s.calm = s.calm + 1 if state == 'moving' and any(s.track.v) else 0 if state == 'stuck' else s.calm
        if s.calm > 4: s.stuck = ''             # not as soon as the stick is let go
        elif state == 'stuck' and not s.stuck: s.stuck = w.why; s.note('Stuck while steered by hand', w.why.capitalize() + '.', 'watch', s.newest())

    def open(s, angle, most):
        """how far it can go in this direction, as Map.open says. Also in case it was not held when it seemed to be: then it stands further on than it believes"""
        x, y, a = s.pose; u, v = s.doubt; return min(s.map.open((x + k * u, y + k * v, a), angle, most) for k in (0., .5, 1.)[:3 if math.hypot(u, v) > .02 else 1])

    def get_free(s):
        """a person's button: at once, whatever the signs say. Inside the task that is running, which then goes on, or as one of its own. Returns its number"""
        with s.lock:
            if not s.job or s.task == 'free' or s.cannot(): return s.start('free')
            if not s.rescue: s._begin_rescue(s.watcher.why or 'asked to get free')
            return s.job_n

    def _begin_rescue(s, why):
        """the task waits meanwhile"""
        s.want_then = s.want if s.want and any(s.want) else s.toward; at, f = s.pose, s.freed; first = f[2] if f and math.hypot(at[0] - f[0], at[1] - f[1]) < .30 and s.clock() - f[3] < 30 else 0          # the same place again: go on with the next way
        s.rescue = free.free(s, s.want_then, first, why); s.trouble = at, why, s.clock(), s.doing; s.doing = 'Stuck. Getting free'

    def _got_free(s, n):
        at, why, began, doing = s.trouble; took = s.clock() - began; s.freed = *at[:2], n, s.clock(); s.careful = s.clock() + free.CAREFUL; s.anew += 1; s.stuck = ''; s.watcher.clear()
        s.note('Was stuck, got free', f'{why.capitalize()}. Free after {took:.0f} s, with try {n} of {free.TRIES}.', 'info', s.newest(), at[:2]); return doing, took

    def _gave_up(s, why):
        at, first, began, _ = s.trouble; f, l, _ = s.want_then; a = math.atan2(l, f) if math.hypot(f, l) > .02 else 0.; at = s.pose[:2] + (at[2] + a,)
        with s.lock: s.map.shun(at, .22); s.stuck = ''
        s.freed = None; text = f'It is stuck at x {at[0]:.1f}, y {at[1]:.1f}: {why}. {free.TRIES} ways did not get it free. The place is marked on the map, and it will plan its ways around it'; s.note('Stuck', text + '.', 'urgent', s.newest(), at[:2]); return text

    def _in_the_way(s, unseen=''):
        """while it tried to get free, the obstacle stop saw something ahead, or it could not see the floor there. Returns what a task of its own says; any other task looks for a way around"""
        seen = s.m.obstacle_distance; at, why, began, doing = s.trouble
        with s.lock:
            if unseen: s.map.shut(ahead(s.pose, .3, 0.), s.pose)
            else: s.map.bump(s.pose, (seen if seen == seen else .3) + places.LENS[0])
            s.anew += 1; s.stuck = ''; s.watcher.clear(); s.freed = *s.pose[:2], s.freed[2] + 1 if s.freed else 1, s.clock()
        s.note('Was stuck, something in the way', f'{why.capitalize()}. Then ' + (unseen.replace('cannot', 'could not') or 'the obstacle stop saw something ahead') + ', and it looked for another way.', 'info', s.newest(), at[:2]); return f'It stopped: {unseen}. Steer another way' if unseen else 'It stopped: there is something ahead that is too high to step over. Steer another way'

    def _free(s):
        """a person, the assistant or a program asked for it: at once, whatever the signs say"""
        s.trouble = s.pose, s.stuck or s.watcher.why or 'asked to get free', s.clock(), s.doing; s.stuck = ''; s.want_then = s.toward; n = yield from free.free(s, s.toward, 0, s.trouble[1]); _, took = s._got_free(n); return f'It is free again after {took:.0f} s, with try {n} of {free.TRIES}'

    # tasks
    def start(s, task, *a):
        """begins one of TASKS and ends the one before. Returns its number, for wait()"""
        with s.lock:
            s.cancel('Something else was asked'); s.job_n += 1; s.result = ''; s.ok = False; why = s.cannot()
            if why: s.result = why; s.doing = ''; return s.job_n
            s.task = task; s.job = getattr(s, '_go_to' if task == 'go' else '_' + task)(*a); s.doing = TASKS[task].capitalize(); return s.job_n

    def cannot(s):
        """why it cannot drive now, or ''"""
        if not s.m: return 'The robot is not connected'
        if s.fresh('status') and (s.m.stop_reason not in ('', LOST) or not s.up): return 'The robot must be standing first'
        if s.fresh('status') and s.m.emote: return 'It is playing an emote'
        return s.missing()

    def missing(s):
        """what does not come at the moment and may come back by itself, or ''"""
        if not s.fresh('status'): return 'The robot is not connected'
        if s.m.stop_reason == LOST: return 'The robot does not hear the commands'
        for k, n in (('imu', 'motion sensor'), ('depth', 'depth sensor')):
            if not s.fresh(k): return f'Nothing comes from the {n}, so it would be walking blind'
        return ''

    def cancel(s, why='Stopped', ok=False):
        with s.lock:
            if getattr(s, 'job', None): s.result = why; s.ok = ok
            s.job = s.rescue = s.want = s.how = None; s.doing = s.task = ''; s.path = []; s.careful = 0.

    def wait(s, n, timeout=600, stop=lambda: False):
        end = time.monotonic() + timeout
        while s.job_n == n and s.job and time.monotonic() < end:
            if stop(): s.cancel()
            time.sleep(.05)
        if s.job_n == n and s.job: s.cancel('It took too long')
        return s.result if s.job_n == n else 'Something else was asked'

    def clock(s):
        """like monotonic(), but it stands still while a task waits for the robot, so that no time limit runs out meanwhile"""
        return time.monotonic() - s.paused

    def _drive(s):
        while not s.closed.wait(.1): s._step()

    def _step(s):
        """ten times a second"""
        with s.lock: job, n = s.job, s.job_n
        if not job: s.since = 0.; return
        why, now = s.cannot(), time.monotonic()
        if why and why == s.missing():              # a gap in the radio link: stand still, and go on when it is over
            s.since = s.since or now; s.paused += now - s.last if s.last > s.since else 0.; s.last = now
            if now - s.since < PATIENCE:
                with s.lock:
                    if s.job is job and s.since != now: s.want, s.how = (0., 0., 0.), None; s.doing = s.doing if s.doing.endswith(WAITS) else s.doing + WAITS
                return
        if why: s.cancel(why); s.since = 0.; return
        if s.since:
            s.since = 0.
            with s.lock:
                if s.job is job: s.doing = s.doing.removesuffix(WAITS)
        with s.lock:
            if s.recover and not s.rescue and s.job is job and s.task != 'free' and s.watcher.state == 'stuck' and s.want and any(s.want): s._begin_rescue(s.watcher.why)
            rescue = s.rescue
        done, ok, got = None, False, 0
        try: want = next(rescue or job)             # without the lock: planning takes a moment, and the senses must go on
        except StopIteration as e:
            if rescue: got = e.value
            else: done = e.value or 'Done'; ok = True
        except Failed as e: done = str(e)
        except free.Stuck as e: done = s._gave_up(str(e))
        except free.InTheWay as e:
            done = s._in_the_way(str(e))
            if rescue: done, got = None, -1
        except Exception as e: import traceback; traceback.print_exc(); done = f'Something went wrong: {e}'
        with s.lock:
            if s.job_n != n or s.job is not job: return
            if done: s.cancel(done, ok)
            elif got < 0: s.rescue = None; s.doing = s.trouble[3]; took = s.clock() - s.trouble[2]; s.paused += took; s.freed = (*s.freed[:3], s.clock())
            elif got: s.rescue = None; s.doing, took = s._got_free(got); s.paused += took; s.careful -= took; s.freed = (*s.freed[:3], s.clock())
            else: s.want, s.how = want[:3], want[3] if len(want) > 3 else free.RIPPLE if s.clock() < s.careful and any(want) else None

    def _think(s, f, *a):
        """runs slow planning beside the driving. What it wanted before goes on until the answer is there"""
        out = []; t = threading.Thread(target=lambda: out.append(_try(f, *a)), daemon=True); t.start()
        while t.is_alive(): yield s.want and (s.want[0] * .5, 0., s.want[2] * .5) or (0., 0., 0.); t.join(.02)
        if isinstance(out[0], Exception): raise out[0]
        return out[0]

    def _go(s, x, y, near=.12, face=None, until=lambda: False, seconds=None):
        """walks to x, y on the map. near: how close is close enough. seconds: normally enough for a detour of twice the way"""
        path, planned, stuck, unsure, tries, anew, end = None, 0., 0., 0., 0, s.anew, s.clock() + (seconds or 40 + 30 * math.hypot(x - s.pose[0], y - s.pose[1]))
        while True:
            now, at = s.clock(), s.pose; d = math.hypot(x - at[0], y - at[1])
            if until(): return True
            if d < near: break
            if now > end: raise Failed('It could not get there in time')
            if path is None or now - planned > 3 or anew != s.anew or now - planned > .5 and s.map.blocked(path):           # a new way may be blocked too, if it stands too close to something. Then it takes some steps before it plans again
                anew = s.anew; new = yield from s._think(s.map.path, at, x, y, max(.35, near)); planned = s.clock()
                if not new:
                    tries += 1
                    if tries > 4: raise Failed('There is no way there that the robot can see')
                    yield from s._turn(math.radians(50)); path = None; continue            # a look around often finds one
                path = s.path = new; continue
            if math.hypot(path[-1][0] - at[0], path[-1][1] - at[1]) < max(.10, near - math.hypot(path[-1][0] - x, path[-1][1] - y)): break      # as near as it gets
            want = places.steer(path, at, s.speed, SPIN); stuck = stuck or now if s.m.forward_blocked and want[0] > 0 else 0
            if stuck and now - stuck > .8:
                if d < near + .30: break                # the thing it was walking to is what stops it
                tries += 1; stuck = 0
                if tries > 4: raise Failed('Something is in the way')
                seen = s.m.obstacle_distance; s.map.bump(at, (seen if seen == seen else .1) + places.LENS[0]); yield from s._back(.13); path = None; continue
            hole = s._hole(path, at) if want[0] > 0 else None
            if hole and s.map.down[s.map.cell(*hole)]:             # a slope or an edge: look at it from here
                if not (yield from s._make_sure(hole)):
                    tries += 1; s.map.shut(hole, s.pose)
                    if tries > 6: raise Failed('It cannot see whether the ground goes on there')
                path = None; continue
            if hole:                        # never onto floor it has not seen
                unsure = unsure or now; yield 0., 0., 0.
                if now - unsure > 1.2: unsure = 0.; tries += 1; s.map.bump((*hole, at[2]), 0.); path = None
                if tries > 6: raise Failed('It cannot see the floor there')
                continue
            unsure = 0.; yield want
        s.path = []
        if face: yield from s._turn(wrap(math.atan2(face[1] - s.pose[1], face[0] - s.pose[0]) - s.pose[2]))
        yield 0., 0., 0.
        return True

    def _hole(s, path, at):
        """the first place ahead where it never saw floor. While it takes itself for held, its place on the map stays. In case that is wrong, only the floor it sees now counts, then and until the map is put right"""
        return s.map.unseen(path, at) or (ahead(at, .3, 0.) if (s.held or math.hypot(*s.doubt) > .02) and np.median(s.map.clear[35:55]) < .33 else None)

    def _make_sure(s, hole):
        """faces a place where the ground goes down out of sight. True if it is floor after all"""
        i, x, y = s.map.cell(*hole), *behind(s.pose, *hole); was, s.doing = s.doing, 'Looking whether the ground goes on'; yield from s._turn(math.atan2(y, x)); end = s.clock() + 1.2
        while s.map.down[i] and s.map.sure[i] <= .5 and s.clock() < end: yield 0., 0., 0.
        s.doing = was; return not s.map.down[i]

    def _go_to(s, x, y): yield from s._go(x, y); return 'Arrived'
    def _near(s, x, y, d=.5): yield from s._go(x, y, near=max(.3, d), face=(x, y)); return 'There'
    def _face(s, degrees): yield from s._turn(wrap(math.radians(degrees) - s.pose[2])); return 'Turned'

    def _back(s, d):
        """only over floor that it has seen"""
        at = s.track.pose; end = s.clock() + 4
        while math.hypot(s.track.x - at[0], s.track.y - at[1]) < d and s.clock() < end and s.open(math.pi, .04) >= .04: yield -.06, 0., 0.
        yield 0., 0., 0.

    def _turn(s, angle, until=lambda: False):
        last, left, end = s.track.yaw, angle, s.clock() + 3 + 3 * abs(angle)
        while abs(left) > .06 and s.clock() < end and not until(): yield 0., 0., max(-SPIN, min(SPIN, 2.2 * left + math.copysign(.1, left))); now = s.track.yaw; left -= wrap(now - last); last = now
        yield 0., 0., 0.

    def _look_round(s, until=lambda: False):
        for _ in range(6):
            yield from s._turn(math.pi / 3, until)
            if until(): return
            end = s.clock() + .5
            while s.clock() < end and not until(): yield 0., 0., 0.              # still, so that the picture is sharp

    def _around(s): yield from s._look_round(); return 'It looked around'

    def _move(s, forward=0., turn=0.):
        """m and degrees, turned first"""
        if turn: yield from s._turn(math.radians(turn))
        if forward < 0:
            if s.open(math.pi, .04) < .04: raise Failed('It has not seen the floor behind it, and does not back up there. Turn it round first')
            yield from s._back(min(.3, -forward))               # it cannot see behind itself
        elif forward: at = s.pose; yield from s._go(*ahead(at, forward, 0.), near=.08)
        return 'Done'

    def _search(s, until=lambda: False, seconds=600., stop=lambda: None):
        """looks around, then goes where the map ends, until nothing is left within ROUND or until() is true. stop() is called wherever it has arrived and stands still"""
        yield from s._look_round(until); skip, end, x0, y0 = [], s.clock() + seconds, *s.pose[:2]
        while not until():
            if s.clock() > end: return 'It ran out of time'
            left = [e for e in (yield from s._think(s.map.edges, s.pose, list(skip))) if math.hypot(e[1] - x0, e[2] - y0) < ROUND]
            if not left: return ''
            _, x, y, path = left[0]; skip.append((x, y))
            try: yield from s._go(*path[-1], near=.15, face=(x, y), until=until, seconds=60)
            except Failed: continue
            stay = s.clock() + .6
            while s.clock() < stay and not until(): yield 0., 0., 0.
            stop()
        return ''

    def _explore(s):
        late = yield from s._search(); return (late or 'It has seen everything it can reach') + f": {s.map.floor.sum() * places.CELL ** 2:.1f} square metres" + (', with ' + ', '.join(sorted({t['name'] for t in s.known()})) if s.known() else '')

    def _inspect(s, minutes=5.):
        """the robot's own round, without a language model: sees everything it can reach, takes a photo every metre, follows gas if there is some, and comes back"""
        shots, name = [], TASKS['inspect'].capitalize()
        def shot():
            names = sorted({t['name'] for t in s.now_seen if t['sure'] > CLEAR})
            if all(math.hypot(s.pose[0] - x, s.pose[1] - y) > 1. for x, y in shots): shots.append(s.pose[:2]); s.note(f'Stop {len(shots)}', 'It recognised: ' + ', '.join(names) if names else '', 'photo', s.newest())
        yield 0., 0., 0.; shot(); late = yield from s._search(seconds=60. * minutes, stop=shot); gas = ''
        if s.air.ready and s.air.most[2] > 2 * nose.FAINT:
            try: yield from s._go(*s.air.most[:2], near=.2)
            except Failed: pass
            try: gas = yield from s._leak()
            except Failed as e: gas = str(e)
        elif s.air.ready: gas = 'It smelled no gas. That does not show that there is none'
        s.doing = name + ', on the way back'
        try: yield from s._home(); back = ''
        except Failed as e: back = f'. It did not get back to the start: {e}'
        return f'Inspected {s.map.floor.sum() * places.CELL ** 2:.0f} square metres with {len(shots)} photos' + (', until its time was over' if late else '') + (f'. {gas}' if gas else '') + back

    def _home(s): yield from s._go(0., 0.); yield from s._turn(wrap(-s.pose[2])); return 'Back at the start'

    def _find(s, thing):
        if thing in s.names: yield from s._go(*s.names[thing]); return f'At {thing}'
        name = sight.known(thing)
        if not name: raise Failed(f'It does not know what a {thing} looks like')
        yield 0., 0., 0.
        if s.blind: raise Failed('Recognising things does not work on this device: ' + s.blind[:80])
        found = lambda: next(iter(s.known(name)), None); glimpse = lambda: next((t for t in s.now_seen if t['name'] == name), None); seen = lambda: found() or glimpse()
        for _ in range(8):
            if not found():
                late = yield from s._search(seen)
                if not seen(): raise Failed(f'It looked everywhere it can reach and saw no {name}' if not late else f'{late} and saw no {name}')
                end = s.clock() + 3
                while not found() and s.clock() < end: g = glimpse(); yield 0., 0., max(-.4, min(.4, 1.2 * g['angle'])) if g else 0.
                g = glimpse()
                if not found() and g:           # seen, but too far away to know where: a little that way
                    try: yield from s._go(*ahead(s.pose, .6 * math.cos(g['angle']), .6 * math.sin(g['angle'])), until=lambda: bool(found()), seconds=20)
                    except Failed: pass
                if not found(): continue
            t = found()
            try: yield from s._go(t['x'], t['y'], near=CLOSE, face=(t['x'], t['y']))
            except Failed as e: raise Failed(f'It found the {name}, but cannot get there: {e}')
            n, end = s.seen_n, s.clock() + 4
            while s.seen_n < n + 3 and s.clock() < end: yield 0., 0., 0.
            now = found()
            if now and math.hypot(now['x'] - s.pose[0], now['y'] - s.pose[1]) < CLOSE + .35: return f"Found the {name}, {math.hypot(now['x'] - s.pose[0], now['y'] - s.pose[1]):.1f} m in front of it"
        raise Failed(f'It lost sight of the {name}')

    def _follow(s, name='person', seconds=1800.):
        yield 0., 0., 0.; last, seen_n, angle, end, x, y = 0., -1, 0., s.clock() + seconds, None, None; began = s.clock()
        while s.clock() < end:
            now = s.clock()
            if s.seen_n != seen_n:
                seen_n = s.seen_n; c = [t for t in s.now_seen if t['name'] == name]
                if c: t = min(c, key=lambda t: math.hypot(t['x'] - x, t['y'] - y) if x is not None else abs(t['angle'])); last, how, x, y, away = now, t['how'], t['x'], t['y'], t['away']
            if s.blind: raise Failed('Recognising things does not work on this device: ' + s.blind[:80])
            felt = x is not None and .3 < now - last < LEGS and s._still_there(x, y)
            if felt: x, y = felt; how = 'depth'
            if x is None or now - last > 1.5 and not felt:       # lost: look where they went, then all around
                if now - max(last, began) > 14: raise Failed(f'It lost the {name}' if last else f'It sees no {name}')
                s.doing = f'Looking for the {name}'; yield 0., 0., math.copysign(.6, angle or 1); continue
            s.doing = f'Following the {name}'; bx, by = behind(s.pose, x, y); angle = math.atan2(by, bx); away = math.hypot(bx, by) if how != 'direction' else 1.5
            free = min(s.map.room(), float(np.median(s.map.clear[35:55])) + .2) - .40; go = max(0., min(s.speed, .5 * (away - KEEP), .5 * free)) if abs(angle) < .5 else 0.; yield go if go > .02 else 0., 0., max(-SPIN, min(SPIN, 1.6 * angle)) if abs(angle) > .08 else 0.
        return 'It followed for half an hour'

    def _smell(s, most=15.):
        """stands still until the reading is steady. Returns ppm"""
        began = s.clock()
        while True:
            yield 0., 0., 0.
            t, r = s.clock() - began, s.air.lately(4.)
            if t > 4 and r and (abs(r[1]) < .03 or t > most): return r[0]
            if t > most + 5: raise Failed(s.air.missing() or 'The gas sensor stopped sending')

    def _sniff(s):
        yield 0., 0., 0.; why = s.air.missing()
        if why: raise Failed(why)
        return f'About {nose.about((yield from s._smell()))} ppm'

    def _leak(s):
        yield 0., 0., 0.; why = s.air.missing()
        if why: raise Failed(why)
        level = lambda: s.air.ppm or 0.
        if (yield from s._smell()) < nose.FAINT:
            s.doing = 'Looking for gas'; late = yield from s._search(lambda: level() > 1.5 * nose.FAINT)
            if level() <= 1.5 * nose.FAINT: raise Failed('It smelled no gas ' + ('before its time was over' if late else 'anywhere it can reach') + '. That does not show that there is none')
        s.doing = TASKS['leak'].capitalize(); h, no, looked, rounds = nose.Hunt(), [], False, 0; near = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])
        for _ in range(SNIFFS):
            at = ahead(s.pose, *nose.AT)
            if not h.at or min(near(at, p) for p in h.at) > .12: v = yield from s._smell(); h.add(*at, v)
            x, y, off = h.source()
            if level() > nose.TOO_MUCH or len(h.at) > 3 and off < .35 and near(at, (x, y)) < .45: break
            dist, _ = yield from s._think(s.map.reach, s.pose)
            if dist is not None: dist[s.map.no_place(dist)] = math.inf
            def way(x, y):
                i, j = s.map.cell(x, y); d = float(dist[i, j]) if dist is not None and 0 <= i < places.SIDE and 0 <= j < places.SIDE else math.inf; return d if d < 2 + 4 * near(at, (x, y)) and all(near((x, y), q) > .25 for q in no) else None           # not the long way round something
            p = h.next(at, way)
            if not p and looked and not h.peak and rounds < 2:             # about the same everywhere: where it comes from is further away
                rounds += 1; looked = False; top = 1.5 * math.exp(h.best[2]); s.doing = 'Looking for more gas'; yield from s._search(lambda: level() > top, seconds=100); s.doing = TASKS['leak'].capitalize(); continue
            if not p:
                if looked or len(h.at) < 2: break
                looked = True; bx, by, _ = h.best; mx, my = (sum(q[i] for q in h.at) / len(h.at) for i in (0, 1)); yield from s._turn(wrap(math.atan2(by - my, bx - mx) - s.pose[2])); end = s.clock() + 1.          # is there a way after all, on the side where it gets more?
                while s.clock() < end: yield 0., 0., 0.
                continue
            looked = False
            try: yield from s._go(*p, until=lambda: level() > nose.TOO_MUCH, seconds=12 + 25 * near(at, p))
            except Failed: no.append(p)
        much = level() > nose.TOO_MUCH; x, y, off = h.source(); bx, by, _ = h.best; top = max(s.air.most[2], math.exp(h.best[2])); off = max(off, .2)
        if not h.peak:
            text = f'There is gas, about {nose.about(top)} ppm at most, but about the same everywhere it could go. It did not find where it comes from'; s.note('Gas, source not found', text + '.', 'watch', s.newest(), (bx, by)); raise Failed(text)
        if off > .6: x, y, off = bx, by, 1.         # it cannot say on which side it is, only where the most gas was
        if not much and near(s.pose, (bx, by)) > .4:
            try: yield from s._go(bx, by, seconds=60)
            except Failed: pass
        if near(s.pose, (x, y)) > .2: yield from s._turn(wrap(math.atan2(y - s.pose[1], x - s.pose[0]) - s.pose[2]))
        end = s.clock() + .8
        while s.clock() < end: yield 0., 0., 0.         # for a sharp picture
        with s.lock: s.names[LEAK] = x, y
        text = f'give or take {off:.1f} m. The most it measured was about {nose.about(top)} ppm' + (', a tenth of what can explode, so it went no nearer' if much else ''); s.note('Gas leak', 'The gas comes from about here, ' + text + '.', 'urgent', s.newest(), (x, y)); return f'The gas comes from about x {x:.2f}, y {y:.2f}, {where(s.pose, x, y)}, {text}'

    def _still_there(s, x, y):
        """where the thing that stood at x, y is now, by the depth sensor alone, or None"""
        with s.lock: at, r = s.pose, s.map.ranges
        a = at[2] + np.linspace(-places.HALF, places.HALF, places.RAYS); X, Y = at[0] + r * np.cos(a), at[1] + r * np.sin(a); ok = np.hypot(X - x, Y - y) < .30; return (float(X[ok].mean()), float(Y[ok].mean())) if ok.sum() > 1 else None

    def close(s): s.closed.set(); s.cancel(); [t.join(2) for t in s.threads]


def _try(f, *a):
    try: return f(*a)
    except Exception as e: return e


def side(a): d = math.degrees(a); return 'straight ahead' if abs(d) < 12 else f'{abs(d):.0f} degrees to the {"left" if d > 0 else "right"}'
def where(pose, x, y): x, y = behind(pose, x, y); return f'{math.hypot(x, y):.1f} m from the robot, {side(math.atan2(y, x))}'
