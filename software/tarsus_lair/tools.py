"""What the assistant can do: its tools, and the functions its own programs may call (class Hands). Body-level only, like everything
outside the robot: where to walk, how high to stand, which fixed move to play, how bright its light is. Never a joint, never the
servo power, no other settings.

To give it another ability, add a function with @tool, or a method to Hands for its programs. a is the agent.Agent.
"""
import inspect, json, math, time
import guide, places, script, shapes, sight
from script import Failed, Halt, Mistake, Program

TOOLS = {}
SAME = {'smell': 'gas', 'finish_report': 'report', 'go_to': 'go', 'come_back': 'home', 'follow_person': 'follow', 'take_photo': 'photo', 'where_is': 'nearest'}          # tools that have another name in programs
KINDS = {'number': float, 'whole': int, 'string': str, 'boolean': bool, 'list': list, 'object': dict}
EMOTES = 'hello, bow, wiggle, pushups, threat, ripple, hula, twist, stomp or dance'
QUICK = {'smell', 'light', 'note', 'finish_report', 'look', 'point', 'scan', 'map', 'status', 'plan', 'step_done', 'remember', 'forget', 'save_place', 'read_program', 'learn_routine', 'later', 'say', 'body', 'take_photo', 'video', 'ask_person', 'read_routine', 'history'}          # over in a moment, or they talk to the person themselves
AGAIN = {'smell', 'look', 'point', 'scan', 'status', 'wait', 'wait_until', 'step_done', 'say', 'map', 'take_photo'}              # may be called again and again


def tool(text, /, **needs):
    """makes a function a tool. needs: name=(kind, meaning); a name ending in _ may be left out"""
    def add(f):
        kind = lambda t: {'list': dict(type='array', items=dict(type='string'))}.get(t) or dict(type={'whole': 'integer'}.get(t, t))
        TOOLS[f.__name__] = f, {'type': 'function', 'function': dict(name=f.__name__, description=text, parameters=dict(type='object', properties={k.rstrip('_'): dict(kind(t), description=d) for k, (t, d) in needs.items()}, required=[k for k in needs if not k.endswith('_')]))}, needs; return f
    return add


# looking
@tool('What the robot sees, knows and where it is, in words, with a camera picture if you can read pictures.')
def look(a): a.show = True; return a.guide.scene()
@tool('What the depth sensor (a point cloud) measures ahead, 35 degrees to each side: distances, things with width and height, openings and whether the robot fits through, slope and roughness of the ground, edges, holes, headroom. Exact where the camera only guesses.')
def scan(a):
    g = a.guide
    with g.lock: p, near, clear, over = g.cloud if g.fresh('depth') else None, g.map.ranges.copy(), g.map.clear.copy(), g.map.above
    return shapes.tell(p, near, clear, over)
@tool('Point at something in the last camera picture. The depth sensor then tells how far it is, how high and where on the map, for go_near, and you get that part of the picture enlarged. For everything it has no name for, and to read signs, labels and dials.', across=('number', 'percent from the left edge of the picture, 0 to 100'), down=('number', 'percent from the top edge, 0 to 100'))
def point(a, across, down):
    j = a.shown or a.guide.jpeg
    if not j or not j[2]: return 'There is no camera picture. Call look first.'
    u, v = max(0., min(100., across)) / 100, max(0., min(100., down)) / 100; x, y, up, how = sight.spot(u, v, j[3], *j[2]); X, Y = places.ahead(j[1], x, y); a.show = (u, v); angle = guide.side(math.atan2(y, x))
    if how == 'direction': return f'Seen from where that picture was taken it is {angle}, heading {math.degrees(j[1][2] + math.atan2(y, x)):.0f}. Its distance is unknown: the depth sensor sees 2 m far, 35 degrees to each side and 30 up. ' + ('It is too high from so near: step back 20 cm to measure it. ' if v < .25 and abs(y) < .7 * x else 'Turn to it or go nearer, then look and point again. ') + 'The enlarged picture shows it anyway.'
    return f'{math.hypot(x, y):.2f} m from where that picture was taken, {angle}, ' + (f'{100 * up:.0f} cm above the floor' if how == 'depth' else 'if it is on the floor') + f'. On the map: x {X:.2f}, y {Y:.2f}. To see it better: go_near with these numbers, then look and point again. If it is a sign or dial seen from the side, walk round to its front first.'
@tool('The map so far, drawn in letters: walls, floor, what is still unknown, things and named places. For planning a route.')
def map(a):
    g = a.guide
    with g.lock: sure, at, path = g.map.sure.copy(), g.pose, list(g.path)
    left = a.guide.map.edges(at)[:4]; return shapes.sketch(sure, at, g.known(), g.names) + ('\nNot yet explored, nearest first: ' + '; '.join(f'x {x:.1f}, y {y:.1f}' for _, x, y, _ in left) if left else '\nNothing reachable is left to explore.')
@tool('Turn around once to look at everything nearby, then report what is there.')
def look_around(a): return f"{a.run('around')}\n{a.guide.scene()}"
@tool('Read the gas sensor at the front of the robot (methane, natural gas): how much here, rising or falling, and where the most was. It needs some seconds to react and longer to recover. An estimate, never proof that a place is safe.')
def smell(a): return a.guide.smells()
@tool('Battery, posture, tilt, faults and time of the robot.')
def status(a):
    m = a.guide.m
    if not m or not a.guide.fresh('status'): return 'The robot is not connected.'
    v = getattr(m, 'battery_voltage', math.nan); f = getattr(m, 'faults', 0); return f"{'It stands and can walk' if a.guide.up else 'It does not stand'}. " + (f"Battery {v:.1f} V{' and low: finish soon' if f & 8 else ' and empty' if f & 16 else ''} (full is 8.4, it sits down at 6.6). " if v == v else '') + f"Body {1000 * m.height:.0f} mm high, nose {'up' if m.pitch < 0 else 'down'} {abs(math.degrees(m.pitch)):.0f}, {'right' if m.roll > 0 else 'left'} side down {abs(math.degrees(m.roll)):.0f} degrees. Time {time.strftime('%A %H:%M')}. {a.guide.cannot() or 'No problem'}."

# walking
@tool('Walk to a place on the map, around obstacles.', x=('number', 'metres'), y=('number', 'metres'))
def go_to(a, x, y): return a.run('go', x, y)
@tool('Walk until this close to a place, and face it. For things you want to look at.', x=('number', 'metres'), y=('number', 'metres'), distance_=('number', 'metres, 0.3 to 2, normally 0.5'))
def go_near(a, x, y, distance=.5): return a.run('near', x, y, max(.3, min(2., distance)))
@tool('Turn on the spot, then walk straight on. For small moves.', turn_=('number', 'degrees, left is positive, at most 360'), forward_=('number', 'metres, -0.3 to 3'))
def move(a, turn=0., forward=0.): return a.run('move', max(-.3, min(3., forward)), max(-360., min(360., turn)))
@tool('Turn to a direction on the map.', heading=('number', 'degrees; 0 is the direction it looked at the start, 90 is left of that'))
def face(a, heading): return a.run('face', heading)
@tool('Search for a thing and walk up to it, or go to a place saved by name. It explores by itself until it sees the thing. Knows: ' + ', '.join(sight.NAMES), thing=('string', 'one of these names, or a saved place'))
def find(a, thing): return a.run('find', thing if thing in a.guide.names else sight.known(thing) or thing)
@tool('Walk around until everything reachable has been seen and mapped. Takes minutes.')
def explore(a): return a.run('explore')
@tool('Follow the nearest person. Ends when it loses them, or after the given time.', seconds_=('number', '5 to 1800, normally 60'))
def follow_person(a, seconds=60.): return a.run('follow', 'person', max(5., min(1800., seconds)))
@tool('Follow the gas to where it comes from. The robot measures at several places, compares them, goes to the leak as near as it can, saves it on the map as gas leak and writes it into the report. Takes 2 to 6 minutes. Explores first if it smells nothing.')
def find_leak(a): return a.run('leak')
@tool('The robot\'s own inspection round: it visits everything it can reach, takes a photo every metre for the report, follows gas to its leak and comes back. Takes 5 to 15 minutes. Good as the first step of an inspection: afterwards go to what deserves a closer look, write findings with note, and call finish_report.', minutes_=('number', 'most minutes for looking around, 1 to 20, normally 5'))
def inspection_round(a, minutes=5.): return f"{a.run('inspect', max(1., min(20., minutes)))}\n{a.guide.scene()}"
@tool('Get free when the robot is stuck: it stands level, backs up, lifts its feet higher, and tries straight on and to the side. It does this by itself when it notices, so use this only if it seems stuck all the same. If it does not work, the place is marked on the map and you should go another way.')
def get_free(a): return a.run('free')
@tool('Walk back to where the robot started.')
def come_back(a): return a.run('home')

# body and camera
@tool('Play a short move. The robot needs half a metre of room.', name=('string', EMOTES))
def emote(a, name):
    if not a.emote: return 'There is no emote control here'
    ok, why = a.emote(name)
    if not ok: return f'Not possible: {why}'
    began = time.monotonic()
    while time.monotonic() - began < 40 and not a.rest(.2):
        if time.monotonic() - began > 1 and not (a.guide.m and a.guide.m.emote): break
    return 'Done'
@tool('How it stands and walks from now on. It goes back to normal when your work is done.', height_=('number', 'mm from the floor to the body, 50 to 100, normally 66. Low for under furniture, high for rough ground'), nose_up_=('number', 'degrees, -12 to 12, to look up or down'), lean_right_=('number', 'degrees, -12 to 12'), gait_=('string', 'robot setting, tripod (fast), ripple, or wave (slow and steady)'), speed_=('number', 'cm a second, 3 to 12, normally 10'))
def body(a, height=None, nose_up=None, lean_right=None, gait=None, speed=None):
    if not a.body: return 'The posture cannot be changed from here'
    if gait is not None and gait not in ('robot setting', 'tripod', 'ripple', 'wave'): return 'gait must be robot setting, tripod, ripple or wave'
    keep = lambda v, lo, hi: None if v is None else max(lo, min(hi, v)); h = keep(height, 50, 100); a.body(height=h and h / 1000, pitch=keep(nose_up, -12, 12), roll=keep(lean_right, -12, 12), gait=gait); a.moved = True
    if speed is not None: a.guide.speed = keep(speed, 3, 12) / 100
    a.rest(1.); return 'Done'
@tool('The light beside the camera. Normally auto: as bright as the picture needs.', mode=('string', 'auto, on or off'), brightness_=('number', 'percent, 1 to 100: how bright when on, the most in auto'))
def light(a, mode, brightness=None):
    if not a.light: return 'The light cannot be changed from here'
    if mode not in ('auto', 'on', 'off'): return 'mode must be auto, on or off'
    ok, why = a.light(mode, None if brightness is None else max(1, min(100, brightness))); return 'Done' if ok else f'Not possible: {why}'
@tool('Take a photo with the camera and save it for the person. It also goes into the inspection report.')
def take_photo(a): return f'Saved in {a.camera.photo()}' if a.camera else 'Photos can only be taken from the app'
@tool('Start or stop recording a video for the person. It goes on while you do other things; stop it when the job is done.', what=('string', 'start or stop'))
def video(a, what):
    if not a.camera: return 'Videos can only be recorded from the app'
    if what not in ('start', 'stop'): return 'what must be start or stop'
    r = getattr(a.camera, what)(); return 'Recording' if what == 'start' else f'Saved in {r}'

# the inspection report
@tool('Write a finding into the inspection report: what it is, and the place where the robot stands or the given one. A photo of what the camera sees now is added, so look at the thing first. Use it for every defect, leak or reading the person should know of.', title=('string', 'a few words, such as Crack in the wall'), details_=('string', 'one to three sentences: size, state, numbers you read or measured, and how sure you are'), grade_=('string', 'urgent (act now), watch (keep an eye on it) or info'), x_=('number', 'metres, if it is not where the robot stands'), y_=('number', 'metres'), photo_=('boolean', 'false: without a photo'))
def note(a, title, details='', grade='info', x=None, y=None, photo=True):
    if grade not in ('urgent', 'watch', 'info'): return 'grade must be urgent, watch or info'
    n = a.guide.note(title, details, grade, a.guide.newest() if photo else None, None if x is None or y is None else (x, y)); a.unreported |= n > 0; return f'Number {n} in the report' if n else 'The report is full. Finish it'
@tool('Make the inspection report at the end of an inspection: a file with your findings, photos, the map and the gas readings. Only what note, take_photo and find_leak have written down is in it.', title=('string', 'such as Gas station 7, north side'), summary=('string', 'two to five sentences for the person who reads only this: what was inspected, what was found, what could not be checked'))
def finish_report(a, title, summary):
    if not a.report: return 'Reports can only be made from the app'
    at = a.report(title[:120], summary[:2000]); a.unreported = False; return f'Saved in {at}'

# time
@tool('Wait before the next step.', seconds=('number', '1 to 3600'))
def wait(a, seconds): a.rest(max(1, min(3600, seconds))); return 'Waited'
@tool('Stand still until something happens, then go on. Better than looking again and again.', what=('string', 'a thing it can recognise such as person or cat, or: gas, way free, way blocked, something moves, battery low'), seconds_=('number', 'give up after this many, 5 to 3600, normally 300'))
def wait_until(a, what, seconds=300.):
    test = until(a, what)
    if not test: return f'It cannot watch for {what}. Use a thing it recognises, gas, way free, way blocked, something moves or battery low'
    began = time.monotonic(); seconds = max(5., min(3600., seconds))
    while time.monotonic() - began < seconds:
        if r := test(): return f'{r}, after {time.monotonic() - began:.0f} seconds'
        if a.rest(.3): return 'Interrupted'
    return f'Nothing of that in {seconds:.0f} seconds'
def until(a, what):
    g = a.guide; w = what.lower().strip(); thing = sight.known(w)
    if thing:
        n = [g.seen_n, 0]
        def seen():             # in two pictures, so that one mistake does not count
            if g.seen_n != n[0]: n[0] = g.seen_n; n[1] = n[1] + 1 if any(t['name'] == thing for t in g.now_seen) else 0
            return n[1] >= 2 and f'It sees a {thing}'
        return seen
    if w == 'battery low': return lambda: g.m and getattr(g.m, 'faults', 0) & 24 and 'The battery is low'
    if w == 'gas': return lambda: g.air.ppm is not None and g.air.ppm > 100 and f'It smells gas, about {guide.nose.about(g.air.ppm)} ppm'
    if w in ('way free', 'way blocked'): want = w == 'way free'; return lambda: g.fresh('depth') and (g.map.room() > 1.) == want and (f'Ahead it is now {"free" if want else "blocked"}')
    if w == 'something moves':
        first = [None]
        def moved():
            if not g.fresh('depth'): return
            r = places.np.where(places.np.isfinite(g.map.ranges), g.map.ranges, places.FAR)
            if first[0] is None: first[0] = r.copy(); return
            off = abs(r - first[0]) > .25; hit = (off & places.np.roll(off, 1) & places.np.roll(off, 2)).any(); return hit and 'Something moved in front of it'
        return moved
@tool('Do something later, or again and again, while the app stays open. The person is told, and the robot must be standing then.', task=('string', 'what to do then, in words, as the person would say it'), minutes=('number', 'from now, 0.5 to 1440'), repeat_=('boolean', 'true: again every so many minutes'))
def later(a, task, minutes, repeat=False): return a.schedule(task, max(.5, min(1440., minutes)), repeat)
@tool('End what was planned with later.', number=('whole', 'its number, or 0 for all'))
def not_later(a, number): return a.unschedule(number)

# planning and talking
@tool('Write down your steps before a job with more than two of them. The person sees the list. Call it again to change it.', steps=('list', 'short steps in order, 2 to 12'))
def plan(a, steps):
    old = {p['step'] for p in a.plan if p['done']}; steps = [str(t).strip()[:120] for t in steps if str(t).strip()][:12]
    if not steps: return 'Give the steps as a list'
    a.plan = [dict(step=t, done=t in old) for t in steps]; a.told(a.checklist(), 'plan'); return 'Noted:\n' + a.checklist()
@tool('Tick off a step of your plan as soon as it is done.', number=('whole', 'its number, from 1'), note_=('string', 'what came out, if it matters later'))
def step_done(a, number, note=''):
    if not 1 <= number <= len(a.plan): return f'The plan has {len(a.plan)} steps'
    a.plan[number - 1].update(done=True, note=note[:200]); a.told(a.checklist(), 'plan'); left = [p['step'] for p in a.plan if not p['done']]; return f'Next: {left[0]}' if left else 'All steps are done. Check that the result is what the person asked for, then tell them.'
@tool('Tell the person something while you go on working, such as a find or a delay.', text=('string', 'one short sentence'))
def say(a, text): a.told(text[:500], 'say'); return 'Told'
@tool('Ask the person something you cannot find out yourself, and wait for the answer.', question=('string', 'one short question'), minutes_=('number', 'how long to wait, normally 5'))
def ask_person(a, question, minutes=5.): return a.question(question[:500], 60 * max(.5, min(60., minutes)))

# memory
@tool('Save the place where the robot stands, or the given one, under a name, on this map.', name=('string', 'short name'), x_=('number', 'metres'), y_=('number', 'metres'))
def save_place(a, name, x=None, y=None):
    at = a.guide.pose[:2] if x is None or y is None else (x, y)
    with a.guide.lock: a.guide.names[name[:40]] = float(at[0]), float(at[1])
    return f'Saved {name[:40]}'
@tool('Keep one short fact for later days.', fact=('string', 'one sentence'))
def remember(a, fact): m = a.memory(); m['facts'] = ([f for f in m['facts'] if f != fact[:300]] + [fact[:300]])[-50:]; a.save(m); return 'Saved'
@tool('Forget facts, a routine or a program that contain these words.', words=('string', 'part of the text, or the name'))
def forget(a, words):
    m = a.memory(); w = words.lower().strip(); count = lambda: sum(len(m[k]) for k in ('facts', 'routines', 'programs')); before = count()
    if len(w) < 3: return 'Too short to know what is meant'
    m['facts'] = [f for f in m['facts'] if w not in f.lower()]
    for k in ('routines', 'programs'): m[k] = {n: v for n, v in m[k].items() if w not in n.lower()}
    a.save(m); return f'Forgot {before - count()}'
@tool('Save a routine the person taught you, to repeat it when they say its name.', name=('string', 'short name'), steps=('string', 'what to do, in words'))
def learn_routine(a, name, steps):
    m = a.memory()
    if len(m['routines']) >= 30 and name not in m['routines']: return 'There are 30 routines already. Forget one first'
    m['routines'][name[:40]] = steps[:1500]; a.save(m); return 'Saved'


# programs
class Hands:
    """What a program may call. Each returns a value, or raises Failed when the robot could not do it"""
    def __init__(s, agent): s._a = agent; s._began = time.monotonic(); s._asked = 0
    def _do(s, *task):
        ok, r = s._a.do(*task)
        if s._a.stopped(): raise Halt('Stopped')
        if not ok: raise Failed(r)
        return r
    @property
    def _g(s): return s._a.guide
    def go(s, x, y): "walk to a place, around obstacles"; s._do('go', _n(x), _n(y)); return True
    def go_near(s, x, y, distance=.5): "walk until this close, then face it"; s._do('near', _n(x), _n(y), max(.3, _n(distance))); return True
    def walk(s, metres): "straight on, -0.3 to 3"; s._do('move', max(-.3, min(3., _n(metres))), 0.); return True
    def turn(s, degrees): "left is positive"; s._do('move', 0., max(-720., min(720., _n(degrees)))); return True
    def face(s, heading): "turn to a direction of the map, 0 is the start's forward"; s._do('face', _n(heading)); return True
    def face_point(s, x, y): "turn to a place"; at = s._g.pose; s._do('face', math.degrees(math.atan2(_n(y) - at[1], _n(x) - at[0]))); return True
    def home(s): "back to the start"; s._do('home'); return True
    def get_free(s): "when it is stuck. It does this by itself when it notices"; return s._do('free')
    def explore(s): "see everything reachable, takes minutes"; return s._do('explore')
    def look_around(s): "turn once"; s._do('around'); return s.things()
    def find(s, thing): "search a thing and walk up to it"; return s._do('find', str(thing) if thing in s._g.names else sight.known(str(thing)) or str(thing))
    def find_leak(s): "follow the gas to where it comes from, then it is place('gas leak')"; return s._do('leak')
    def follow(s, seconds=60): "follow a person"; return s._do('follow', 'person', max(5., min(1800., _n(seconds))))
    def x(s): "metres forward of the start"; return s._g.pose[0]
    def y(s): "metres left of the start"; return s._g.pose[1]
    def heading(s): "degrees, left is positive"; return math.degrees(s._g.pose[2])
    def distance_ahead(s): "metres free ahead, 2 at most"; s._senses(); return s._g.map.room()
    def distance(s, angle=0): "metres to an obstacle at this angle, -35 to 35; 2 if free, None if unknown"; p, o = s._cloud(); return shapes.distance(p, _n(angle), over=o)
    def objects(s): "from the depth sensor, nearest first: .away .angle .width .height .bottom .shape .x .y (map)"; (p, o), at = s._cloud(), s._g.pose; return [{**o, **dict(zip(('x', 'y'), places.ahead(at, o['x'], o['y'])))} for o in shapes.objects(p, over=o)]
    def gaps(s): "openings, widest first: .angle .width .deep .fits"; s._senses(); return shapes.gaps(s._g.map.ranges, s._g.map.clear)
    def ground(s): "ahead: .slope .side .rough .step .hole .down (metres ahead, or None; down: it goes down out of sight there, a slope or an edge)"; return shapes.ground(*s._cloud())
    def headroom(s): "metres under what hangs over the way, or None"; p, o = s._cloud(); return shapes.headroom(p, over=o)
    def things(s, name=None): "recognised and on the map, nearest first: .name .x .y .away"; at = s._g.pose; return [dict(name=t['name'], x=t['x'], y=t['y'], away=math.hypot(t['x'] - at[0], t['y'] - at[1])) for t in s._g.known(name and (sight.known(str(name)) or str(name)))]
    def nearest(s, name=None): "the first of things(name), or None"; return next(iter(s.things(name)), None)
    def sees(s, name): "is it in the camera picture now"; n = sight.known(str(name)); return any(t['name'] == n for t in s._g.now_seen)
    def is_free(s, x, y): "True if floor was seen there"; c = s._g.map.cell(_n(x), _n(y)); return all(0 <= k < places.SIDE for k in c) and bool(s._g.map.floor[c])
    def way(s, x, y): "metres to walk to a place, or None if there is no way"; p = s._g.map.path(s._g.pose, _n(x), _n(y)); return p and sum(math.dist(a, b) for a, b in zip(p, p[1:]))
    def unexplored(s): "places at the edge of the unknown, nearest first: .x .y"; return [dict(x=x, y=y) for _, x, y, _ in s._g.map.edges(s._g.pose)]
    def battery(s): "volts, full is 8.4"; return float(getattr(s._g.m, 'battery_voltage', math.nan))
    def gas(s): "ppm of methane, estimated; waits for a steady reading, up to 15 s. Fails without a sensor"; return s._do('sniff') and s._g.air.ppm
    def gas_now(s): "the same at once, without waiting, or None"; return s._g.air.ppm
    def tilt(s): "degrees: .nose_up .right_down"; m = s._g.m; return dict(nose_up=-math.degrees(m.pitch), right_down=math.degrees(m.roll))
    def clock(s): "seconds since the program began"; return time.monotonic() - s._began
    def time_now(s): "text like 14:05"; return time.strftime('%H:%M')
    def wait(s, seconds): "stand still"; s._a.rest(max(0., min(3600., _n(seconds)))); return True
    def wait_until(s, what, seconds=60): "a thing's name, 'way free', 'way blocked' or 'something moves'. True, or False after that time"; test = until(s._a, str(what)) or _no(f'It cannot watch for {what}'); return s._until(test, _n(seconds))
    def _until(s, test, seconds):
        end = time.monotonic() + min(3600., seconds)
        while time.monotonic() < end:
            if test(): return True
            if s._a.rest(.2): raise Halt('Stopped')
        return False
    def say(s, text): "tell the person"; s._a.told(script._text(text)[:500], 'say'); return True
    def ask(s, question): "ask the person, returns the answer"; return s._a.question(str(question)[:500], 300)
    def describe(s, question): "a language model looks at the camera picture and answers, slow; 'Is the door open? yes or no'"; s._asked += 1; return s._a.eyes(str(question)) if s._asked <= 40 else _no('It has looked 40 times already')
    def emote(s, name): "hello, bow, dance..."; r = TOOLS['emote'][0](s._a, str(name)); return r == 'Done' or _no(r)
    def photo(s): "saves one, returns where"; return s._a.camera.photo() if s._a.camera else _no('No camera here')
    def video(s, what): "'start' or 'stop'"; return TOOLS['video'][0](s._a, what)
    def body(s, height=None, nose_up=None, lean_right=None, gait=None, speed=None): "as the tool body"; r = TOOLS['body'][0](s._a, height, nose_up, lean_right, gait, speed); return r == 'Done' or _no(r)
    def light(s, mode, brightness=None): "'auto', 'on' or 'off'; brightness 1 to 100"; r = TOOLS['light'][0](s._a, mode, brightness); return r == 'Done' or _no(r)
    def note(s, title, details='', grade='info', photo=True): "a finding for the inspection report, here; grade urgent, watch or info"; r = TOOLS['note'][0](s._a, script._text(title), script._text(details), grade, photo=photo); return r.startswith('Number') or _no(r)
    def report(s, title, summary): "make the inspection report, returns where it is"; return s._a.report(str(title)[:120], str(summary)[:2000]) if s._a.report else _no('No reports here')
    def save_place(s, name, x=None, y=None): "name a place on the map"; TOOLS['save_place'][0](s._a, str(name), x, y); return True
    def place(s, name): "a named place: .x .y, or None"; p = s._g.names.get(name); return p and dict(x=p[0], y=p[1])
    def keep(s, name, value): "a number, text or list for later programs and days"; m = s._a.memory(); m['kept'][str(name)[:40]] = json.loads(json.dumps(value)) if len(json.dumps(value)) < 4000 else _no('Too much to keep'); m['kept'] = dict(list(m['kept'].items())[-60:]); s._a.save(m); return True
    def kept(s, name, otherwise=None): "what keep saved"; return s._a.memory()['kept'].get(str(name), otherwise)
    def _senses(s):
        if not s._g.fresh('depth') and not s._a.ready()[0]: raise Failed('Nothing comes from the depth sensor')
    def _cloud(s):
        """and what places.above said about it"""
        s._senses()
        with s._g.lock: return s._g.cloud, s._g.map.above


class Ghost(Hands):
    """The same, but nothing moves: for a rehearsal that finds mistakes before the robot walks"""
    def __init__(s, agent): super().__init__(agent); s._at = list(agent.guide.pose); s._time = 0.; s._n = 0; s._more = []
    def _do(s, task, *a):
        s._n += 1; s._time += 5
        if task in ('go', 'near'): s._at[:2] = a[0] - (a[2] if task == 'near' else 0), a[1]
        elif task == 'move': s._at[2] = places.wrap(s._at[2] + math.radians(a[1])); s._at[0] += a[0] * math.cos(s._at[2]); s._at[1] += a[0] * math.sin(s._at[2])
        elif task == 'face': s._at[2] = math.radians(a[0])
        elif task == 'home': s._at[:] = 0., 0., 0.
        elif task == 'leak': s.save_place('gas leak')
        elif task == 'find': s._more.append(dict(name=a[0], x=s._at[0] + .4, y=s._at[1]))
        return 'Done'
    def x(s): return s._at[0]
    def y(s): return s._at[1]
    def heading(s): return math.degrees(s._at[2])
    def things(s, name=None): n = name and (sight.known(str(name)) or str(name)); return [t for t in super().things(name)] + [dict(t, away=.4) for t in s._more if n in (None, t['name'])]
    def clock(s): s._time += .05; return s._time
    def wait(s, seconds): s._time += _n(seconds); return True
    def wait_until(s, what, seconds=60): s._time += 5; return bool(until(s._a, str(what))) or _no(f'It cannot watch for {what}')
    def say(s, text): return True
    def ask(s, question): return 'yes'
    def describe(s, question): return 'yes'
    def emote(s, name): return name in EMOTES.replace(' or', ',').replace(',', '').split() or _no(f'There is no emote {name}. There are {EMOTES}')
    def photo(s): return 'photo.jpg'
    def gas(s): return s._g.air.ppm or 0.
    def gas_now(s): return s._g.air.ppm or 0.
    def light(s, mode, brightness=None): return mode in ('auto', 'on', 'off') or _no('light takes auto, on or off')
    def note(s, title, details='', grade='info', photo=True): return grade in ('urgent', 'watch', 'info') or _no('grade must be urgent, watch or info')
    def report(s, title, summary): return 'report.html'
    def video(s, what): return what in ('start', 'stop') or _no("video takes 'start' or 'stop'")
    def body(s, height=None, nose_up=None, lean_right=None, gait=None, speed=None): return True
    def save_place(s, name, x=None, y=None): s._names = {**getattr(s, '_names', {}), name: dict(x=s._at[0] if x is None else x, y=s._at[1] if y is None else y)}; return True
    def place(s, name): return getattr(s, '_names', {}).get(name) or super().place(name)
    def keep(s, name, value): json.dumps(value); return True
    def _senses(s): pass


def _n(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v): raise Mistake(f'this must be a number, not {script._text(v)}')
    return math.degrees(v) if isinstance(v, script.Rad) else float(v)
def _no(why): raise Failed(why)
def functions(): return {k: f for k, f in inspect.getmembers(Hands, inspect.isfunction) if not k.startswith('_')}
def names(): return {k: (sum(p.default is p.empty for p in list(inspect.signature(f).parameters.values())[1:]), tuple(inspect.signature(f).parameters)[1:]) for k, f in functions().items()} | {'inputs': None}
def handbook():
    """every function with its meaning, for the model"""
    sign = lambda f: ', '.join(p.name + ('' if p.default is p.empty else f'={p.default!r}') for p in list(inspect.signature(f).parameters.values())[1:]); return '\n'.join(f'{k}({sign(f)}): {inspect.getdoc(f)}' for k, f in sorted(functions().items(), key=lambda q: q[1].__code__.co_firstlineno))


def rehearse(a, p, inputs):
    """'' if the program runs through without a mistake, as far as that can be told without walking"""
    g = Ghost(a); f = {k: getattr(g, k) for k in functions()} | {'print': lambda t: None, 'inputs': lambda: inputs}; end = time.monotonic() + 1.5
    try: p.run(f, stop=lambda: a.stopped() or time.monotonic() > end or g._n > 200, steps=60_000)
    except Mistake as e: return str(e)
    except (Failed, Halt): pass             # that depends on what the robot will meet
    return ''


@tool('Run a robot program you write. The right choice when a job repeats, counts, measures, compares, searches in a pattern or decides while walking. The language looks like Python: variables, if, while, for, def, lists, dicts, f-strings, try/except (catches what the robot could not do), sqrt, hypot, sin, cos, atan2 (angles are degrees everywhere), min, max, sorted, range, len. No import, files or classes. '
      'print(...) and return give you results. It is checked and rehearsed first, and nothing moves if there is a mistake. The functions; metres and degrees, left is positive:\n' + handbook() + '\ninputs(): the inputs given to run it',
      code=('string', 'the program'), save_as_=('string', 'a short name, to keep it for another time'), about_=('string', 'one line on what it does and which inputs it takes, if you save it'), inputs_=('object', 'values for inputs()'), minutes_=('number', 'most minutes it may take, normally 20'), sure_=('boolean', 'true: run it although the rehearsal found a mistake that cannot happen'))
def run_program(a, code, save_as='', about='', inputs=None, minutes=20., sure=False):
    p = Program(code, names(), SAME); bad = p.check()
    if bad: return 'Nothing moved. Mistakes in the program:\n' + '\n'.join(bad)
    if not sure and (why := rehearse(a, p, inputs or {})): return f'Nothing moved. In the rehearsal: {why}. Correct it and run it again.'
    kept = ''
    if save_as.strip():
        m = a.memory()
        if len(m['programs']) >= 40 and save_as not in m['programs']: kept = ' Not saved: there are 40 programs already.'
        else: m['programs'][save_as.strip()[:40]] = dict(about=(about or save_as)[:200], code=p.code[:12000]); a.save(m); kept = f' Saved as {save_as.strip()[:40]}.'
    return act(a, p, inputs or {}, minutes) + kept
@tool('Run a program that was saved before.', name=('string', 'its name'), inputs_=('object', 'values for inputs()'), minutes_=('number', 'most minutes it may take, normally 20'))
def run_saved(a, name, inputs=None, minutes=20.):
    q = a.memory()['programs'].get(name)
    if not q: return f"There is no program {name}. There are: {', '.join(a.memory()['programs']) or 'none'}"
    p = Program(q['code'], names(), SAME); bad = p.check(); return 'Nothing moved. Mistakes in the program:\n' + '\n'.join(bad) if bad else act(a, p, inputs or {}, minutes)
@tool('Read a saved program or routine, to change it or to carry it out.', name=('string', 'its name'))
def read_program(a, name): m = a.memory(); q = m['programs'].get(name); return q['code'] if q else m['routines'].get(name) or 'There is nothing with this name'


def act(a, p, inputs, minutes=20.):
    out, h, end = [], Hands(a), time.monotonic() + 60 * max(.5, min(180., minutes)); f = {k: getattr(h, k) for k in functions()} | {'inputs': lambda: inputs}
    def note(t):
        if len(out) < 200: out.append(t[:300])
        a.told(t[:300], 'print')
    f['print'] = note; how = ''; began = time.monotonic()
    try: r = p.run(f, stop=lambda: a.stopped() or time.monotonic() > end); how = 'The program is finished' + (f' and returned {script._text(r)[:1500]}' if r is not None else '')
    except Mistake as e: how = f'The program has a mistake and stopped: {e}. Then: {p.values()}'
    except Failed as e: how = f'The program stopped at line {p.line}, because the robot could not go on: {e}. Then: {p.values()}'
    except Halt as e: how = ('Its time was over' if time.monotonic() > end else f'It was ended: {e}') + f', at line {p.line}. Then: {p.values()}'
    log = '\n'.join(out); x, y, t = a.guide.pose; return (f'It printed:\n{log[:1500] + (" ... " + log[-1500:] if len(log) > 3000 else log[1500:])}\n' if out else '') + f'{how}. It took {time.monotonic() - began:.0f} s. {a.here()}'
