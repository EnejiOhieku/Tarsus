"""The real app window against the simulated robot. Needs a display: xvfb-run -s "-screen 0 1280x720x24" pytest ...
LAIR_SHOTS=folder saves pictures of each page."""
import math, os, pathlib, sys, threading, time
import pytest
from conftest import free_port
os.environ['KIVY_NO_CONSOLELOG'] = '1'; os.environ['KIVY_NO_ARGS'] = '1'; os.environ.setdefault('MUJOCO_GL', 'egl')
if sys.platform == 'linux' and not os.environ.get('DISPLAY'): pytest.skip('needs a display', allow_module_level=True)
from core import SimRobot
from robot import Networked, run
from rosz import ZenohLink
from kivy.base import EventLoop
from kivy.config import Config
Config.set('graphics', 'width', '1280'); Config.set('graphics', 'height', '720')
from kivy.core.window import Window
from kivy.uix.scrollview import ScrollView
from kivy.tests.common import UnitTestTouch
from main import LairApp, brief
from test_tilt import held, spin


class Hand:
    """steps the app and touches it"""
    def __init__(s, app): s.app = app
    def go(s, seconds=0, until=None, timeout=15):
        end = time.time() + (timeout if until else seconds)
        while time.time() < end:
            EventLoop.idle(); time.sleep(.005)
            if until and until(): return
        assert not until, f'timed out: {s.app.headline} / {s.app.detail} / {s.app.message} / {s.app.where}'
    def touch(s, kind, pos, t=None):
        t = t or UnitTestTouch(*pos)
        if kind == 'begin': t.touch_down()
        elif kind == 'update': t.touch_move(*pos)
        else: t.touch_up()
        return t
    def tap(s, w): p = w.to_window(*w.center); t = s.touch('begin', p); s.go(.05); s.touch('end', p, t); s.go(.05)
    def find(s, text): return next(w for w in s.app.view.walk() if getattr(w, 'text', None) == text and w.__class__.__name__ in ('Press', 'Main', 'Choice', 'Place', 'Tab', 'Emote') and 0 <= w.to_window(*w.center)[0] <= Window.width and w.opacity)
    def shot(s, name):
        if os.environ.get('LAIR_SHOTS'): s.go(.2); Window.screenshot(str(pathlib.Path(os.environ['LAIR_SHOTS']) / f'{name}.png'))


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); at = f'127.0.0.1:{free_port()}'; x.at = at; x.router = ZenohLink(listen=at); app = LairApp(at, free_port()); x.app = app
    app.file = lambda f=tmp_path_factory.mktemp('app') / 'lair.json': f
    app._run_prepare(); x.h = Hand(app); x.h.go(1); x.h.shot('0_splash'); x.h.go(until=lambda: len(Window.children) == 1); x.h.go(until=lambda: app.links == '127.0.0.1'); x.h.shot('1_no_robot'); assert app.headline == 'No robot' and not app.steering and not app.action
    x.sim = SimRobot('obstacles'); x.net = Networked(x.sim, at); x.net.start(); t = threading.Thread(target=run, args=(x.sim, x.net)); t.start()
    try: x.h.go(until=lambda: app.connected and app.video and app.depth and app.pilot.status.vision_ok); yield x
    finally: x.net.stop.set(); t.join(); app.on_stop(); x.net.close(); x.router.close()


def test_drive(w):
    a, h, i = w.app, w.h, w.app.view.ids; h.shot('2_off'); assert a.headline == 'Servos off' and a.battery.endswith(' V')
    h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering)
    c = i.move.to_window(*i.move.center); t = h.touch('begin', c); h.touch('update', (c[0], c[1] + 200), t); h.go(until=lambda: a.headline == 'Walking'); h.go(2.0); h.shot('3_walking')
    assert a.pilot.status.vx == pytest.approx(.12, abs=.005) and w.sim.position()[1] > .1
    h.touch('end', c, t); h.go(until=lambda: a.pilot.status.vx == 0, timeout=2)                 # letting go stops it
    c = i.turn.to_window(*i.turn.center); t = h.touch('begin', c); h.touch('update', (c[0] - 60, c[1]), t); h.go(1.5); assert a.pilot.status.wz > .2; h.touch('end', c, t)
    a._key_down(None, 119, 0, 'w', []); h.go(1); assert a.pilot.status.vx > .05; a._key_up(None, 119); h.go(1)


def test_nothing_covers_stop(w):
    a = w.app
    for page in ('drive', 'guide', 'posture', 'emotes', 'chat', 'assistant', 'network', 'tarsus', 'connection'): a.open(page); w.h.go(.2); assert [b for b in overlaps(a, page) if 'Stop' in b] == [], page
    a.open('drive')


def test_stop_and_continue(w):
    a, h = w.app, w.h; a._key_down(None, 115, 0, 's', []); h.go(until=lambda: a.pilot.status.vx < -.05); h.tap(h.find('Stop')); assert a.message in ('Stopping', 'Stopped'), a.message; a._key_down(None, 115, 0, 's', []); h.go(1.5)
    assert a.pilot.status.vx == 0 and not a.steering and 'Stopped by the operator' in a.detail; h.shot('4_stopped'); a._key_up(None, 115)
    h.tap(h.find('Continue')); h.go(until=lambda: a.steering)
    a._key_down(None, 115, 0, 's', []); h.go(until=lambda: a.pilot.status.vx < -.05); a.look_away(); h.go(until=lambda: a.pilot.status.vx == 0 and not a.steering)       # another window in front
    h.tap(h.find('Continue')); h.go(until=lambda: a.steering); h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


def test_posture_page(w):
    a, h, i = w.app, w.h, w.app.view.ids; h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering); (h.tap(h.find('Body')), h.tap(h.find('Posture'))); h.tap(h.find('Zero yaw')); assert abs(a.pilot.angles()[0]) < 1
    i.pitch.value, i.roll.value, i.height.value = 10, -6, 80; h.go(3); assert a.pitch == pytest.approx(10, abs=1.5) and a.roll == pytest.approx(-6, abs=1.5) and a.pilot.status.height == pytest.approx(.08, abs=.002); h.shot('11_posture')
    R = w.sim.d.body('base_link').xmat.reshape(3, 3); assert R[2, 1] > .1 and R[2, 0] > .05                # in the simulated body too: the nose, +Y, is up, and so is the right side, +X
    before = w.sim.heading(); a.page = 'drive'; a._key_down(None, 113, 0, 'q', []); h.go(1.5); a._key_up(None, 113); a.page = 'posture'; h.go(1); assert a.yaw == pytest.approx(math.degrees(w.sim.heading() - before), abs=4) and a.yaw > 15
    h.tap(h.find('Level')); i.height.value = 66; h.go(2); assert abs(a.pitch) < 1.5 and abs(a.roll) < 1.5; h.tap(h.find('Drive')); h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


class Phone:
    """stands in for the phone's motion sensor: a phone in two hands, turned by yaw, pitch, roll"""
    has_yaw, silent, on = True, False, False
    def __init__(s): s.at = (0, 0, 0)
    def start(s): s.on = True
    def stop(s): s.on = False
    def right(s): return (0, -1, 0)
    def read(s): return (spin([0, 0, 1], s.at[0]) @ spin([1, 0, 0], s.at[1]) @ spin([0, 1, 0], s.at[2]) @ held(1, 40, 0)).tolist() if s.on and not s.silent else None


def test_phone_tilt(w):
    a, h, i = w.app, w.h, w.app.view.ids; a.can_tilt = True; m = a.motion = Phone(); st = lambda: a.pilot.status; still = lambda: st().vx == st().vy == st().wz == 0
    h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering); a.page = 'drive'; assert not m.on; h.go(.3); h.tap(i.tilting); assert m.on and a.tilting
    m.at = (0, -30, 10); h.go(.6); assert still()                                          # tilted, but no finger on the stick
    c = i.move.to_window(*i.move.center); t = h.touch('begin', c); h.go(.6); assert still()          # as it is held now counts as level
    m.at = (0, -60, 10); h.go(1.2); assert st().vx > .1 and st().wz == 0 and st().vy == 0; h.shot('12_tilt')          # far edge down: forward
    m.at = (0, -30, 30); h.go(until=lambda: st().wz < -.3 and abs(st().vx) < .02, timeout=5); assert abs(st().vx) < .02                # right edge down: turns right
    m.silent = True; h.go(until=still, timeout=2); m.silent = False; h.go(.6); assert still()         # a sensor that stops, and comes back
    m.at = (0, -50, 30); h.go(1); assert st().vx > .05; h.touch('end', c, t); h.go(until=still, timeout=2)
    t = h.touch('begin', c); h.go(.2); m.at = (0, -80, 30); h.go(1); assert st().vx > .05; a.look_away(); h.go(until=lambda: still() and not a.steering); a.ask('stand'); h.go(until=lambda: a.steering); h.go(.6); assert still(); h.touch('end', c, t)   # another app in front, finger still down
    h.tap(i.tilting); assert not m.on and not i.move.tilt
    (h.tap(h.find('Body')), h.tap(h.find('Posture'))); assert m.on; b = i.mirror; c = b.to_window(*b.center); m.at = (0, 0, 0); i.height.value = 80; h.go(1); t = h.touch('begin', c); h.go(.2); yaw = w.sim.heading(); m.at = (25, 8, -6); h.go(5); h.shot('13_mirror')
    assert a.pitch == pytest.approx(8, abs=2) and a.roll == pytest.approx(-6, abs=2) and math.degrees(w.sim.heading() - yaw) == pytest.approx(25, abs=6) and st().wz == 0
    m.at = (25, 0, 0); i.height.value = 66; h.go(1.5); assert not a.at_limit; m.at = (25, 9, -7); h.go(2); assert a.at_limit and a.pitch > 3 and a.roll < -2; h.shot('14_reach')          # low down the legs reach less far, but it leans
    m.at = (90, 50, -6); h.go(.6); assert i.pitch.value == 15 and st().wz > .2; h.touch('end', c, t); h.go(until=still, timeout=2); m.at = (0, 0, 0); h.go(.6); assert i.pitch.value == 15 and still()         # let go: it stays as it is
    h.tap(h.find('Level')); a.page = 'drive'; h.go(1); assert not m.on and not a.at_limit and abs(a.pitch) < 1.5; h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off'); a.can_tilt = False; a.motion = None


def test_network_page(w, monkeypatch, tmp_path):
    import network
    a, h = w.app, w.h; good = network.BUILT_IN.read_bytes(); (h.tap(h.find('AI')), h.tap(h.find('Walking'))); assert a.net_from == 'Came with the app' and '227-192-96-11' in a.net_about and not a.smart; h.tap(a.view.ids.smarter); h.go(until=lambda: a.smart); assert a.smart and not a.pilot.smart          # on, but the robot does not stand yet
    h.go(until=lambda: a.auto.heard['feet'] > 0); monkeypatch.setattr(network, 'fetch', lambda text: good if not text else b'nonsense'); h.tap(h.find('Get the newest')); h.go(until=lambda: 'already' in a.net_note); assert 'already' in a.net_note and a.net_from.startswith('Downloaded') and a.weights_file().read_bytes() == good
    a.view.ids.weights.text = 'https://example.com/x.npz'; h.go(.1); h.tap(h.find('Load')); h.go(until=lambda: 'changed' in a.net_note); assert 'not a weights file' in a.net_note and 'has not changed' in a.net_note and a.weights_file().read_bytes() == good
    a.auto = None; a.load_weights(); assert a.net_from.startswith('Downloaded')           # as after a restart
    a.weights_file().write_bytes(b'broken'); a.load_weights(); assert a.net_from == 'Came with the app'; h.tap(h.find('Use the built-in')); h.go(.4); assert a.weights_file().read_bytes() == good
    h.tap(h.find('Switch servos on') if a.page == 'drive' else h.find('Drive')); h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering); h.go(until=lambda: a.pilot.chose)
    a._key_down(None, 115, 0, 's', []); h.go(3); assert a.pilot.status.vx < -.05 and a.pilot.status.height > .07 and a.net_doing.startswith(('Tripod', 'Ripple', 'Wave')); h.shot('15_ai_drive'); a.page = 'network'; h.go(.2); h.shot('16_ai'); a._key_up(None, 115)
    a.page = 'posture'; a.view.ids.height.value = 60; h.go(until=lambda: abs(a.pilot.status.height - .06) < .003 and a.pilot.chose is None, timeout=5); a.view.ids.height.value = 66          # the sliders work as usual there
    h.tap(h.find('Drive')); h.go(until=lambda: a.pilot.chose); h.tap(h.find('Stop')); h.go(1); assert not a.steering and a.pilot.chose is None; h.tap(h.find('Continue')); h.go(until=lambda: a.steering); h.tap(a.view.ids.smart); h.go(until=lambda: not a.smart); h.go(.3); assert a.pilot.chose is None
    h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


def test_emotes_page(w):
    a, h = w.app, w.h; (h.tap(h.find('Body')), h.tap(h.find('Emotes'))); h.shot('9_emotes_off'); assert h.find('Hula').disabled
    h.tap(h.find('Drive')); h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering); (h.tap(h.find('Body')), h.tap(h.find('Emotes')))
    h.tap(h.find('Spider threat')); h.go(until=lambda: a.emote == 'threat' and a.headline == 'Spider threat'); h.go(1.5); h.shot('10_emote'); h.tap(h.find('Spider threat')); h.go(until=lambda: not a.emote, timeout=2)       # again: ends it
    h.tap(h.find('Full dance')); h.go(until=lambda: a.emote == 'dance'); h.go(1); h.tap(h.find('Stop')); h.go(until=lambda: not a.emote and not a.steering, timeout=2); h.tap(h.find('Drive')); h.tap(h.find('Continue')); h.go(until=lambda: a.steering)
    h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


def test_settings_page(w):
    a, h = w.app, w.h; h.tap(h.find('Settings')); h.tap(h.find('Robot')); box = a.view.ids.settings; h.go(until=lambda: len(box.children) > 25); h.shot('5_settings'); row = {r.name: r for r in box.children}
    h.go(.5); assert all(r.note == '' for r in box.children), [r.name for r in box.children if r.note]           # opening the page changes nothing
    row['gait.type'].apply('wave'); h.go(until=lambda: row['gait.type'].note == 'Saved'); assert w.sim.main.robot.gait_type == 3
    row['limits.forward'].apply('9'); h.go(until=lambda: row['limits.forward'].note not in ('', 'Saving')); assert row['limits.forward'].value == '0.12' and row['limits.forward'].note != 'Saved'
    row['limits.forward'].apply('fast'); assert row['limits.forward'].note == 'That is not a number'
    row['stabilise.enabled'].apply(False); h.go(until=lambda: row['stabilise.enabled'].note == 'Saved'); assert not w.sim.main.robot.level.enabled
    row['stabilise.enabled'].apply(True); row['gait.type'].apply('tripod'); h.go(until=lambda: w.sim.main.robot.gait_type == 1 and w.sim.main.robot.level.enabled)
    (h.tap(h.find('Settings')), h.tap(h.find('Camera'))); h.go(until=lambda: any(r.name == 'depth.binning' for r in box.children)); h.shot('6_vision'); (h.tap(h.find('Settings')), h.tap(h.find('Connection'))); h.shot('7_connection'); h.tap(h.find('Drive'))


def test_switch_linking_off_and_on(w):
    a, h = w.app, w.h; (h.tap(h.find('Settings')), h.tap(h.find('Connection'))); old = a.pilot; a.use_router('', False); h.go(until=lambda: a.pilot and a.pilot is not old); h.go(3); assert a.links == '' and not a.connected       # alone: the robot is at the other router
    a.use_router(w.at, True); h.go(until=lambda: a.connected and a.links == '127.0.0.1'); h.tap(h.find('Drive'))


def test_record_on_the_drive_page(w, tmp_path):
    a, h = w.app, w.h; a.page = 'drive'; old, a.camera_.folder = a.camera_.folder, tmp_path; h.go(until=lambda: a.video)
    shot = lambda icon: next(b for b in a.view.walk() if getattr(b, 'icon', '') == icon and 0 < b.to_window(*b.center)[0] < Window.width)
    try:
        h.tap(shot('camera')); h.go(until=lambda: 'Photo saved' in a.message); h.shot('9_record'); h.tap(shot('video')); h.go(until=lambda: a.filming == '0:01'); h.shot('9_recording')
        h.tap(shot('stop')); h.go(until=lambda: 'Video saved' in a.message); assert {x.suffix for x in tmp_path.iterdir()} in ({'.jpg', '.mp4'}, {'.jpg', '.avi'})
    finally: a.end_film(); a.camera_.folder = old


def test_gas_light_and_report(w, tmp_path, monkeypatch):
    """the reading, the alarm, the light's button, and a report with a photo"""
    a, h = w.app, w.h; a.page = 'drive'; h.go(until=lambda: a.gas.endswith(' ppm') and a.lamp); assert not a.gas_alarm and a.lamp_mode == 'auto' and 'Simulated robot' in a.detail
    button = lambda *icons: next(b for b in a.view.walk() if getattr(b, 'icon', '') in icons and 0 < b.to_window(*b.center)[0] < Window.width and b.width > 1)
    h.tap(button('lightbulb-auto')); h.go(until=lambda: a.lamp_mode == 'on' and w.sim.light == 1); h.shot('10_light'); h.tap(button('lightbulb-on')); h.go(until=lambda: a.lamp_mode == 'off' and w.sim.light == 0); h.tap(button('lightbulb-off')); h.go(until=lambda: a.lamp_mode == 'auto')
    x, y, _ = w.sim.position(); w.sim.air.leaks = [((x + .1, y + .3, .1), 1200., (0., 0.))]; h.go(until=lambda: a.gas_alarm, timeout=25); h.shot('10_gas'); assert 'Gas!' in a.detail
    opened = []; import webbrowser; monkeypatch.setattr(webbrowser, 'open', opened.append); monkeypatch.setattr(a, 'reports', tmp_path); old, a.camera_.folder = a.camera_.folder, tmp_path / 'photos'
    try:
        h.tap(button('camera')); h.go(until=lambda: 'Photo saved' in a.message); a.page = 'guide'; h.go(.4); h.shot('10_map'); h.tap(h.find('Report')); h.go(.5); h.shot('10_report_menu'); next(m for m in Window.children if hasattr(m, 'dismiss')).dismiss(); h.go(.4); a.more('Make the inspection report'); h.go(until=lambda: opened)
        f, = tmp_path.glob('*.html'); t = f.read_text(encoding='utf-8'); assert opened == [f.as_uri()] and '<b>simulated</b>' in t and 'Gas along the way' in t and t.count('data:image/jpeg') >= 1; n = len(a.guide.notes.items); assert n; a.more('Start a new map and report'); assert not a.guide.notes.items
    finally: a.camera_.folder = old; w.sim.air.leaks = []; a.page = 'drive'


def test_robot_disappears(w):
    a, h = w.app, w.h; w.net.stop.set(); h.go(until=lambda: not a.connected); h.go(.2); assert a.headline == 'No robot' and a.video is None and not a.action; h.shot('8_lost')


PHONE = 804, 360        # dp: the first phone it ran on, whole screen, rounded so that screenshots come out straight. This display has one pixel per dp


def overlaps(app, page):
    """widgets on this page that a person touches or reads, and that leave the window or cover each other"""
    seen = []
    def visit(x, clip):
        if not x.opacity: return                                # and all that is in it
        if x is app.view.ids.toast.__self__: return           # lies over the page on purpose, for five seconds
        if isinstance(x, ScrollView):
            a, b = x.to_window(x.x, x.y); clip = (a, b, a + x.width, b + x.height)
        if getattr(x, 'text', '') or x.__class__.__name__ in ('Stick', 'Glide', 'Turnable', 'Field', 'Plain'):
            if x.opacity and x.width > 1 and x.height > 1:
                a, b = x.to_window(x.x, x.y); r = (max(a, clip[0]), max(b, clip[1]), min(a + x.width, clip[2]), min(b + x.height, clip[3])) if clip else (a, b, a + x.width, b + x.height)
                if r[2] - r[0] > 1 and r[3] - r[1] > 1 and -1 < a < Window.width * 2: seen.append((getattr(x, 'text', '')[:20] or x.__class__.__name__, r))
        else: [visit(c, clip) for c in x.children]
    visit(app.view, None); bad = [(n, tuple(map(round, r))) for n, r in seen if r[0] < -1 or r[1] < -1 or r[2] > Window.width + 1 or r[3] > Window.height + 1]
    for i, (n, a) in enumerate(seen):
        for m, b in seen[i + 1:]:
            if min(a[2], b[2]) - max(a[0], b[0]) > 2 and min(a[3], b[3]) - max(a[1], b[1]) > 2: bad.append((page, n, m))
    return bad


def test_everything_fits_on_a_phone(w):
    a, h = w.app, w.h; old = Window.size; Window.size = PHONE; h.go(.6); assert a.small and tuple(Window.size) == PHONE, Window.size
    a.where = 'Could not start the connection. Press Connect on the Connection page to try again.'; a.say(brief('JVM exception occurred: ' + 'java.lang.ClassNotFoundException: no such class on path ' * 6 + '\nmore')); bad = []
    a.can_tilt, a.motion, a.tilting = True, Phone(), True; a.view.ids.reach.text = 'This is as far as the legs reach. Another body height may allow more.'
    a.camera = [40, 0]      # the hole beside the screen, as on that phone
    for page in ('drive', 'guide', 'posture', 'network', 'chat', 'assistant', 'emotes', 'tarsus', 'tarsus_vision', 'connection'): a.page = page; h.go(.3); h.shot('phone_' + page); bad += overlaps(a, page)
    a.page = 'drive'; a.say('The robot must stand before it can do that.'); h.go(.3); h.shot('phone_message'); toast = a.view.ids.toast; assert toast.opacity == 1 and toast.is_shortened is False and toast.texture_size[0] <= toast.width and toast.top <= a.view.ids.stop.y; s = a.view.ids.move; assert toast.y > s.to_window(*s.pos)[1] + s.height
    stop = a.view.ids.stop; x, y = stop.to_window(*stop.pos); assert x >= 0 and x + stop.width <= Window.width and stop.width >= 120 and stop.height >= 44
    a.page = 'drive'; h.go(.2); assert min(a.view.ids.move.size) >= 100 and a.view.ids.move.to_window(*a.view.ids.move.pos)[0] >= 40; a.camera = [0, 0]; a.tilting = a.can_tilt = False; a.motion = None; Window.size = old; h.go(.3); assert not bad, bad


def test_hold_a_finger_on_a_field_to_paste_a_key(w, monkeypatch):
    from kivy.core.clipboard import Clipboard
    from kivy.uix.textinput import TextInputCutCopyPaste as Menu
    a, h = w.app, w.h; monkeypatch.setattr(type(Clipboard), 'paste', lambda s: 'key-123'); a.open('assistant'); h.go(.5); f = a.view.ids.key; f.use_bubble = True; f.text = ''; menu = lambda: next((c for c in Window.children if isinstance(c, Menu)), None)
    try:
        a.into_view(f); h.go(.3); p = f.to_window(*f.center); t = h.touch('begin', p); h.go(.9); h.touch('end', p, t); h.go(.3); assert menu()
        p = menu().matrix.transform_point(*menu().but_paste.center, 0)[:2]; t = h.touch('begin', p); h.go(.05); h.touch('end', p, t); h.go(.3); assert f.text == 'key-123'          # Kivy draws it through the field's own matrix
    finally: f.use_bubble = False; f.text = ''; f.focus = False; menu() and Window.remove_widget(menu()); a.page = 'drive'; h.go(.3)


class Keys:
    """Android's keyboard: it comes when the app asks for a field that is being written in, and the person can close it without the app being told"""
    def __init__(s, lazy=0): s.up = s.asked = 0; s.lazy, s.skip = lazy, lazy
    def keyboard(s, on):
        s.asked += on
        if on and s.skip: s.skip -= 1           # some phones drop a request now and then
        else: s.up, s.skip = on, s.lazy
    def keyboard_again(s): s.up = 1
    def keyboard_height(s): return 180 if s.up or s.wrong else 0
    wrong = False               # says that it is up when it is not


@pytest.mark.parametrize('closed', ['button', 'back'])
@pytest.mark.parametrize('page,name', [('chat', 'talk_words'), ('assistant', 'key')])
def test_the_keyboard_opens_every_time(w, monkeypatch, page, name, closed):
    import main; a, h = w.app, w.h; k = Keys(); old = Window.size; Window.size = PHONE; monkeypatch.setattr(main, 'platform', 'android'); [monkeypatch.setattr(main.android, n, getattr(k, n), raising=False) for n in ('keyboard', 'keyboard_again', 'keyboard_height')]; a.open(page); h.go(.5); f = a.view.ids[name]
    try:
        for n in range(4):
            h.tap(f); h.go(until=lambda: k.up and a.typing and f.focus, timeout=3); h.go(.8); assert k.up and f.focus and f.to_window(*f.pos)[1] >= 180, n
            k.up = 0; closed == 'back' and Window._win.hide_keyboard()              # only Back tells SDL
            h.go((.02, .1, .3, 1.)[n])                          # and tapped again at once, or later
        h.tap(f); h.go(until=lambda: k.up and a.typing, timeout=3); h.go(.8); k.up, k.wrong = 0, True; h.tap(f); h.go(.1); assert k.up; k.up, k.wrong = 0, False; h.go(until=lambda: a.view.height == Window.height and not f.focus, timeout=3)          # the page comes down again
    finally: f.focus = False; h.go(.2); monkeypatch.undo(); a.keyboard = 0; a.page = 'drive'; Window.size = old; h.go(.3)


def test_slow_frames_do_not_throw_a_page_away(w):
    a, h = w.app, w.h; old = Window.size; Window.size = PHONE; a.open('assistant'); h.go(.4); v = next(x for x in a.view.walk() if isinstance(x, ScrollView) and x.parent and x.to_window(*x.pos)[0] < Window.width and x.children and x.children[0].height > x.height > 100); e = v.effect_y; e.value = max(e.min, e.max) + 20; e.trigger_velocity_update(); seen = []
    try:
        for _ in range(4): time.sleep(1.2); EventLoop.idle(); seen.append(v.scroll_y)
    finally: a.page = 'drive'; Window.size = old; h.go(.3)
    assert all(0 <= y <= 1 for y in seen), seen


@pytest.mark.parametrize('height', [150, 210])
def test_the_keyboard_never_covers_what_is_written(w, height):
    """stands in for Android's keyboard, which covers more than half of a phone held sideways"""
    a, h, i = w.app, w.h, w.app.view.ids; old = Window.size; Window.size = PHONE; h.go(.5); bad = []
    try:
        for page, name in (('chat', 'talk_words'), ('guide', 'words'), ('assistant', 'address'), ('assistant', 'key'), ('assistant', 'model'), ('network', 'weights'), ('connection', 'router')):
            a.open(page); h.go(.3); f = i[name]; f.focus = True; a.keyboard = height; h.go(.2); at = lambda: f.to_window(*f.pos)[1]; top = lambda: i.stop.to_window(*i.stop.pos)[1]; h.go(until=lambda: at() >= height and at() + f.height <= top() + 1, timeout=2.5); h.go(.3); y, stop = at(), top()
            assert y >= height and y + f.height <= stop + 1 and stop > height and a.typing, (page, name, y, stop); bad += overlaps(a, page); h.shot(f'keyboard_{page}_{name}'); f.focus = False; h.go(.2); assert a.view.height == Window.height and a.view.y == 0 and not a.typing
    finally: a.keyboard = 0; a.page = 'drive'; Window.size = old; h.go(.3)
    assert not bad, bad


@pytest.mark.parametrize('service', ['works', 'missing', 'silent'])
def test_phone_router_survives_a_broken_service(w, monkeypatch, service):
    """stands in for Android: the service starts, or its class is not found, or it never answers"""
    import main, threading; a, h = w.app, w.h; ran, made, port = [], [], free_port(); old = a.port; a.port = port
    def start(partner, join):
        ran.append(threading.current_thread() is threading.main_thread())
        if service == 'missing': raise RuntimeError("Didn't find class ServiceRouter")
        if service == 'works': made.append(ZenohLink(listen=f'127.0.0.1:{port}'))
    monkeypatch.setattr(main.android, 'start_router', start); out = []; t = threading.Thread(target=lambda: out.append(a.phone_router('', False, False))); t.start(); h.go(until=lambda: out); a.port = old; link, where = out[0]
    assert ran == [True] and link.is_router == (service != 'works') and where == ('This phone is a router' if service == 'works' else 'This phone is a router while the app is open'); link.close(); [m.close() for m in made]


def test_no_technical_words_when_nothing_works(w, monkeypatch):
    import main; a, h = w.app, w.h; old = a.pilot; a.pilot = None
    def broken(*k): raise RuntimeError("JVM exception occurred: Didn't find class")
    monkeypatch.setattr(main, 'own_router', broken); a.connect(); h.go(until=lambda: not a.trying); assert a.where.startswith('Could not start') and 'JVM' not in a.where; a.pilot = old


def test_missing_motion_sensor_is_mentioned_only_if_asked_for(w, monkeypatch):
    import main; a, h = w.app, w.h; monkeypatch.setattr(main.android, 'Motion', lambda: 1 / 0, raising=False)
    try:
        a.page, a.motion, a.message = 'drive', None, ''; a.can_tilt = True; a.page = 'posture'; h.go(.3); assert not a.can_tilt and not a.message
        a.page = 'drive'; a.can_tilt = True; a.use_tilt(True); h.go(.3); assert not a.tilting and a.message == 'No motion sensor on this phone'; box = a.view.ids.toast; assert box.height < 40 and box.width < .35 * Window.width; h.shot('9_message')
    finally: a.can_tilt = a.tilting = False; a.message = ''; a.page = 'drive'


def test_back_does_not_close_the_app_by_accident(w):
    a, h = w.app, w.h; back = lambda: (Window.dispatch('on_keyboard', 27, 0, None, []), h.go(.3)); gone = []; Window.bind(on_request_close=lambda *_, **k: gone.append(1) or True)
    try:
        a.page = 'assistant'; h.go(.3); a.view.ids.key.focus = True; h.go(.1); back(); assert not a.view.ids.key.focus and a.page == 'assistant'
        a.view.ids.provider.dispatch('on_release'); h.go(.5); assert len(Window.children) == 2; back(); h.go(.5); assert len(Window.children) == 1 and a.page == 'assistant'
        back(); assert a.page == 'drive' and not gone; back(); assert 'once more' in a.message and not gone; back(); assert gone         # leaving takes two in a row
    finally: a.page = 'drive'; a.backed = -9.


def test_an_error_does_not_close_the_app(w):
    from kivy.clock import Clock
    a, h = w.app, w.h; a.store['assistant']['providers'].setdefault('Token Harbor', {})['key'] = 'secret-key-1'
    try:
        a.trouble.times = []; Clock.schedule_once(lambda _: {}['secret-key-1']); h.go(.5); assert 'KeyError' in a.report and 'secret-key-1' not in a.report and 'went wrong' in a.message and 'KeyError' in a.trouble.file.read_text()
        a.open('connection'); h.go(.4); h.shot('9_report'); h.tap(h.find('Delete it')); assert not a.report and not a.trouble.file.exists(); h.go(.2); assert overlaps(a, 'connection') == []
        time.sleep(5.5); h.go(.2); assert 'The screen froze here' in a.trouble.text and 'time.sleep(5.5)' in a.trouble.text
        a.trouble.times = []; e = ValueError('x'); assert all(a.trouble.error(e) for _ in range(19)) and not a.trouble.error(e)              # endless errors do end it
    finally: a.store['assistant']['providers']['Token Harbor'].pop('key', None); a.clear_report(); a.trouble.times = []; a.page = 'drive'; a.message = ''


def test_version_is_the_same_everywhere():
    import main; spec = (pathlib.Path(main.__file__).parent / 'buildozer.spec').read_text(); assert f'\nversion = {main.VERSION}\n' in spec
