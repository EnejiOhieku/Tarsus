"""The window on a computer, against the simulated robot and a pretend language model. Needs a display, see test_app.py"""
import json, os, subprocess, sys, threading
import pytest
from test_app import Hand, LairApp, Networked, SimRobot, Window, ZenohLink, free_port, overlaps, run
from test_agent import Service, use
SIZES = (1280, 800), (1000, 640)
CHILD = 'LAIR_DESK_CHILD'
inside = pytest.mark.skipif(CHILD not in os.environ, reason='Kivy allows one app in a process: test_in_a_process_of_its_own runs this')


@pytest.mark.skipif(CHILD in os.environ, reason='this is that process')
def test_in_a_process_of_its_own():
    r = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', __file__], env={**os.environ, CHILD: '1'}, capture_output=True, text=True, timeout=240); assert r.returncode == 0 and '4 passed' in r.stdout, r.stdout[-4000:]


@pytest.fixture(scope='module')
def d(tmp_path_factory):
    class World: pass
    x = World(); at = f'127.0.0.1:{free_port()}'; x.router = ZenohLink(listen=at); app = x.app = LairApp(at, free_port(), desk=True); f = tmp_path_factory.mktemp('desk') / 'lair.json'; app.file = lambda: f; Window.size = SIZES[0]
    app._run_prepare(); x.h = Hand(app); x.sim = SimRobot('parlour'); x.net = Networked(x.sim, at); x.net.start(); t = threading.Thread(target=run, args=(x.sim, x.net)); t.start()
    try: x.h.go(until=lambda: app.connected and app.video and app.depth and len(Window.children) == 1); yield x
    finally: x.net.stop.set(); t.join(); app.on_stop(); x.net.close(); x.router.close()
def up(a, h): a.ask('arm'); h.go(until=lambda: a.headline == 'Seated'); a.ask('stand'); h.go(until=lambda: a.steering)


@inside
def test_everything_fits(d):
    a, h = d.app, d.h; up(a, h); bad = []
    for size in SIZES:
        Window.size = size; h.go(.4)
        for page in ('drive', 'guide', 'posture', 'emotes', 'assistant', 'network', 'tarsus', 'tarsus_vision', 'connection'): a.open(page); h.go(.5 if 'tarsus' in page else .2); bad += [(size, b) for b in overlaps(a, page)]; h.shot(f'desk_{size[0]}_{page}')
    Window.size = SIZES[0]; a.open('drive'); a.guide.stuck = 'its legs walk but the ground ahead does not come nearer, and the right front foot hangs in the air'; h.go(.4); h.shot('desk_stuck'); assert overlaps(a, 'drive') == []; a.guide.stuck = ''; h.go(.3); assert not bad, bad
    video = max((x for x in a.view.walk() if getattr(x, 'texture', None) is a.video and x.__class__.__name__ == 'Image'), key=lambda x: x.width); assert video.norm_image_size[0] * video.norm_image_size[1] > .3 * Window.width * Window.height             # the picture is the largest thing


@inside
def test_mouse_and_keys(d):
    a, h, i = d.app, d.h, d.app.view.ids; key = {k.key: k for k in a.view.walk() if k.__class__.__name__ == 'Key'}; assert [key[k].text for k in 'qweasd'] == list('QWEASD')
    c = key['w'].to_window(*key['w'].center); t = h.touch('begin', c); h.go(1.); assert a.pilot.status.vx > .05 and key['w'].lit; h.touch('end', c, t); h.go(until=lambda: a.pilot.status.vx == 0, timeout=3)
    a._key_down(None, 113, 0, 'q', []); h.go(.8); assert a.pilot.status.wz > .2 and key['q'].lit; a._key_up(None, 113); h.go(until=lambda: a.pilot.status.wz == 0, timeout=3)
    a._key_down(None, 50, 0, '2', ['ctrl']); assert a.page == 'guide'; a._key_down(None, 49, 0, '1', ['ctrl']); assert a.page == 'drive'; assert not a._key_down(None, 119, 0, 'w', ['ctrl']) and not a.keys
    b = i.stop; a.hover(None, b.to_window(*b.center)); assert b.over; a.hover(None, (1, 1)); assert not b.over
    a._key_down(None, 106, 0, 'j', ['ctrl']); assert not a.beside; h.go(.2); assert overlaps(a, 'drive') == []; a._key_down(None, 106, 0, 'j', ['ctrl']); h.go(.2); assert a.beside and i.talk_words.focus; a._key_down(None, 119, 0, 'w', []); assert not a.keys; i.talk_words.focus = False


@inside
def test_a_job_from_the_talk(d):
    a, h, i = d.app, d.h, d.app.view.ids; a.open('drive'); v = Service([use('plan', steps=['Walk', 'Wave']), use('run_program', code='walk(0.3)\nprint(f"at {x():.1f}")\nreturn 1'), use('step_done', number=1), use('body', height=80), use('ask_person', question='Shall I wave?'), use('emote', name='hello'), use('step_done', number=2), 'Walked and waved.'])
    a.set_agent(address=v.at, key='good', model='m'); start = d.sim.position()[1]; i.talk_words.text = 'Walk a little, then wave'; h.tap(next(b for b in a.view.walk() if getattr(b, 'text', '') == 'Send' and b.to_window(*b.center)[0] > 900)); assert a.thinking and not i.talk_words.text
    Window.dispatch('on_key_up', 0, 0); a.look_away(near=True); h.go(until=lambda: any(b.kind == 'question' for b in i.talk.children), timeout=40); assert a.thinking and d.sim.position()[1] > start + .1          # another window in front does not end it
    assert a.pilot.status.height == pytest.approx(.08, abs=.004); h.shot('desk_job'); a.tell('Yes please'); h.go(until=lambda: a.emote == 'hello'); h.go(until=lambda: not a.thinking, timeout=30); said = [(b.kind, b.text) for b in i.talk.children[::-1]]; kinds = [k for k, _ in said]
    assert kinds == ['you', 'plan', 'steps', 'question', 'you', 'steps', 'answer'] and said[-1][1] == 'Walked and waved.' and said[1][1].count('done') == 2 and 'At 0.' in said[2][1] and 'person answered: Yes please' in str(v.asked[5]), said
    h.go(1.5); assert a.pilot.status.height == pytest.approx(.066, abs=.004) and json.loads(a.file().with_name('talk.json').read_text())[-1] == ['answer', 'Walked and waved.']            # the posture is as before


@inside
def test_stop_and_go_on(d):
    a, h, i = d.app, d.h, d.app.view.ids; v = Service([use('wait', seconds=100), 'I went on.']); a.set_agent(address=v.at, key='good', model='m'); a.tell('Wait for me'); h.go(1.); assert a.thinking; a.tell('stop'); h.go(until=lambda: not a.thinking, timeout=5); h.go(until=lambda: not a.steering); assert a.unfinished
    a.ask('stand'); h.go(until=lambda: a.steering); a.tell('go on'); h.go(until=lambda: not a.thinking); assert not a.unfinished and a.log[-1] == ('answer', 'I went on.') and 'Wait for me' in str(v.asked[-1]); h.tap(next(b for b in a.view.walk() if getattr(b, 'text', '') == 'New talk')); assert {b.kind for b in i.talk.children} == {'hint', 'idea'} and not a.talked
    b = next(b for b in i.talk.children if b.kind == 'idea'); h.go(.3); h.tap(b); h.go(until=lambda: i.talk_words.text == b.text and i.talk_words.focus, timeout=2); i.talk_words.text = ''; i.talk_words.focus = False
    a.set_agent(address='https://example.com/v1'); a.tell('hello'); assert 'need a key' in a.log[-1][1] and not a.thinking
