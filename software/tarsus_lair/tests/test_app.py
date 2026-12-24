"""The real app window against the simulated robot. Needs a display: xvfb-run -s "-screen 0 1280x720x24" pytest ...
LAIR_SHOTS=folder saves pictures of each page."""
import os, pathlib, sys, threading, time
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
from kivy.tests.common import UnitTestTouch
from main import LairApp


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
    def find(s, text): return next(w for w in s.app.view.walk() if getattr(w, 'text', None) == text and w.__class__.__name__ in ('Press', 'Tab', 'Emote'))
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
    stop = w.app.view.ids.stop; others = [x for x in w.app.view.walk() if getattr(x, 'text', '') != 'Stop' and not x.children and x.collide_widget(stop)]; assert not others, others


def test_stop_and_continue(w):
    a, h = w.app, w.h; a._key_down(None, 115, 0, 's', []); h.go(until=lambda: a.pilot.status.vx < -.05); h.tap(h.find('Stop')); assert a.message in ('Stopping', 'Stopped'), a.message; a._key_down(None, 115, 0, 's', []); h.go(1.5)
    assert a.pilot.status.vx == 0 and not a.steering and 'Stopped by the operator' in a.detail; h.shot('4_stopped'); a._key_up(None, 115)
    h.tap(h.find('Continue')); h.go(until=lambda: a.steering)
    a._key_down(None, 115, 0, 's', []); h.go(until=lambda: a.pilot.status.vx < -.05); a.look_away(); h.go(until=lambda: a.pilot.status.vx == 0 and not a.steering)       # another window in front
    h.tap(h.find('Continue')); h.go(until=lambda: a.steering); h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


def test_emotes_page(w):
    a, h = w.app, w.h; h.tap(h.find('Emotes')); h.shot('9_emotes_off'); assert h.find('Hula').disabled
    h.tap(h.find('Drive')); h.tap(h.find('Switch servos on')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Stand up')); h.go(until=lambda: a.steering); h.tap(h.find('Emotes'))
    h.tap(h.find('Spider threat')); h.go(until=lambda: a.emote == 'threat' and a.headline == 'Spider threat'); h.go(1.5); h.shot('10_emote'); h.tap(h.find('Spider threat')); h.go(until=lambda: not a.emote, timeout=2)       # again: ends it
    h.tap(h.find('Full dance')); h.go(until=lambda: a.emote == 'dance'); h.go(1); h.tap(h.find('Stop')); h.go(until=lambda: not a.emote and not a.steering, timeout=2); h.tap(h.find('Drive')); h.tap(h.find('Continue')); h.go(until=lambda: a.steering)
    h.tap(h.find('Sit down')); h.go(until=lambda: a.headline == 'Seated'); h.tap(h.find('Switch servos off')); h.go(until=lambda: a.headline == 'Servos off')


def test_settings_page(w):
    a, h = w.app, w.h; h.tap(h.find('Robot settings')); box = a.view.ids.settings; h.go(until=lambda: len(box.children) > 25); h.shot('5_settings'); row = {r.name: r for r in box.children}
    h.go(.5); assert all(r.note == '' for r in box.children), [r.name for r in box.children if r.note]           # opening the page changes nothing
    row['gait.type'].apply('wave'); h.go(until=lambda: row['gait.type'].note == 'Saved'); assert w.sim.main.robot.gait_type == 3
    row['limits.forward'].apply('9'); h.go(until=lambda: row['limits.forward'].note not in ('', 'Saving')); assert row['limits.forward'].value == '0.12' and row['limits.forward'].note != 'Saved'
    row['limits.forward'].apply('fast'); assert row['limits.forward'].note == 'That is not a number'
    row['stabilise.enabled'].apply(False); h.go(until=lambda: row['stabilise.enabled'].note == 'Saved'); assert not w.sim.main.robot.level.enabled
    row['stabilise.enabled'].apply(True); row['gait.type'].apply('tripod'); h.go(until=lambda: w.sim.main.robot.gait_type == 1 and w.sim.main.robot.level.enabled)
    h.tap(h.find('Camera and depth')); h.go(until=lambda: any(r.name == 'depth.binning' for r in box.children)); h.shot('6_vision'); h.tap(h.find('Connection')); h.shot('7_connection'); h.tap(h.find('Drive'))


def test_switch_linking_off_and_on(w):
    a, h = w.app, w.h; h.tap(h.find('Connection')); old = a.pilot; a.use_router('', False); h.go(until=lambda: a.pilot and a.pilot is not old); h.go(3); assert a.links == '' and not a.connected       # alone: the robot is at the other router
    a.use_router(w.at, True); h.go(until=lambda: a.connected and a.links == '127.0.0.1'); h.tap(h.find('Drive'))


def test_robot_disappears(w):
    a, h = w.app, w.h; w.net.stop.set(); h.go(until=lambda: not a.connected); h.go(.2); assert a.headline == 'No robot' and a.video is None and not a.action; h.shot('8_lost')
