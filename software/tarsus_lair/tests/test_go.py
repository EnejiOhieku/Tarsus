"""The Go page and the assistant, in the real app window against the simulated parlour. Kivy allows one app in a process, so this
one gets its own. Needs a display and onnxruntime, see test_app.py"""
import math, os, subprocess, sys, threading
import pytest
pytest.importorskip('onnxruntime')
from test_app import Hand, LairApp, Networked, SimRobot, Window, ZenohLink, free_port, run
from test_agent import Service, use
CHILD = 'LAIR_GO_CHILD'


@pytest.mark.skipif(CHILD in os.environ, reason='this is that process')
def test_in_a_process_of_its_own():
    r = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', __file__], env={**os.environ, CHILD: '1'}, capture_output=True, text=True, timeout=200); assert r.returncode == 0 and '1 passed' in r.stdout, r.stdout[-4000:]


@pytest.mark.skipif(CHILD not in os.environ, reason='runs in the process below')
def test_goes_by_itself_and_listens(tmp_path_factory):
    """in the parlour: find the ball by what the camera sees, told in words through a pretend service"""
    v = Service([use('find', thing='ball'), use('emote', name='hello'), 'Here is the ball.', use('explore'), 'never'])
    at = f'127.0.0.1:{free_port()}'; router = ZenohLink(listen=at); app = LairApp(at, free_port()); f = tmp_path_factory.mktemp('go') / 'lair.json'; app.file = lambda: f; app._run_prepare(); h = Hand(app); h.go(until=lambda: len(Window.children) == 1)
    sim = SimRobot('parlour'); net = Networked(sim, at); net.start(); t = threading.Thread(target=run, args=(sim, net)); t.start(); i = app.view.ids
    try:
        h.go(until=lambda: app.connected and app.video); h.tap(h.find('Go')); h.tap(h.find('Send')); assert not app.thinking; app.tell('hello'); assert 'needs a key' in app.chat; h.tap(h.find('Explore')); assert app.guide.job is None
        assert app.ai_provider == 'Token Harbor' and app.ai_address == 'https://tokenharbor.ai/v1'
        app.set_agent(key='harbor'); app.use_provider('DeepSeek'); assert not app.has_key and app.ai_address.startswith('https://api.deepseek.com') and not app.ai_model; app.use_provider('Token Harbor'); assert app.agent.key == 'harbor'         # each keeps its own
        app.add_provider(''); assert 'name first' in app.ai_note; app.add_provider(' My  server '); assert app.ai_provider == 'My server' and app.ai_own and 'enter the address' in app.ai_note
        app.set_agent(address=v.at, model='zzz'); app.set_agent(key='good'); assert oct(f.stat().st_mode)[-3:] == '600'; app.try_agent(); h.go(until=lambda: 'no model called zzz' in app.ai_note); app.set_agent(model='a'); app.open('assistant'); h.go(.3); h.shot('g1_assistant'); assert 'good' not in i.key.text
        app.page = 'drive'; h.go(until=lambda: app.action == 'arm'); app.ask('arm'); h.go(until=lambda: app.headline == 'Seated'); app.ask('stand'); h.go(until=lambda: app.steering); h.go(1); h.tap(h.find('Go'))
        app.camera_.folder = f.parent / 'shots'; shot = lambda icon: next(b for b in app.view.walk() if getattr(b, 'icon', '') == icon and 0 < b.to_window(*b.center)[0] < Window.width); h.tap(shot('camera')); h.go(until=lambda: 'Photo saved' in app.message); assert app.guide.job is None         # the button, not the picture behind it
        h.tap(shot('video')); h.go(until=lambda: app.filming == '0:01'); h.shot('g4_filming'); h.tap(shot('stop')); h.go(until=lambda: 'Video saved' in app.message); assert sorted(x.suffix for x in app.camera_.folder.iterdir())[0] == '.jpg' and len(list(app.camera_.folder.iterdir())) == 2
        i.words.text = 'find the ball and greet it'; h.tap(h.find('Send')); assert app.thinking and i.words.text == ''; h.go(until=lambda: app.guide.doing.startswith('Find')); h.go(until=lambda: any(t['name'] == 'ball' for t in app.guide.now_seen), timeout=60); h.shot('g2_sees_ball'); size = Window.size
        h.go(until=lambda: not app.thinking, timeout=90); assert app.chat.endswith('Here is the ball.') and 'Found the ball' in v.asked[1]['messages'][-1]['content']; ball = sim.d.body(sim.m.geom_bodyid[-1]).xpos; x, y, _ = sim.position(); h.shot('g3_found')
        assert math.hypot(x + .45, y - .55) < .65 and app.guide.result.startswith('Found')
        app.tell('explore'); h.go(until=lambda: app.guide.job); h.go(1.5); app.stop_robot(); h.go(until=lambda: not app.thinking, timeout=5); assert app.chat.endswith('Stopped.') and v.replies == ['never'] and app.guide.want is None
        h.go(until=lambda: app.pilot.status.stop_reason); app.ask('stand'); h.go(until=lambda: app.steering); x0, y0, _ = app.guide.pose
        app.go_to(0., 0.); h.go(until=lambda: app.pilot.status.vx > .02, timeout=20); app.page = 'drive'; app._key_down(None, 97, 0, 'a', []); h.go(.3); app._key_up(None, 97); assert app.guide.job is None and app.guide.result == 'You took over'
        g = app.guide; h.go(until=lambda: app.pilot.status.vx == 0); g.stuck = 'its legs walk but the ground ahead does not come nearer'; h.go(.3); h.shot('g5_stuck'); assert app.stuck and any(b.__class__.__name__ == 'Label' and b.text.startswith('I am stuck: its legs') for b in app.view.walk())
        h.tap(shot('lifebuoy')); h.go(until=lambda: g.how and math.hypot(app.pilot.status.vx, app.pilot.status.vy) > .05, timeout=5); assert app.pilot.status.gait == 2 and app.pilot.status.height > .08 and not app.stuck; h.shot('g6_getting_free')
        app._key_down(None, 97, 0, 'a', []); h.go(.3); app._key_up(None, 97); assert g.job is g.want is g.how is None; h.go(until=lambda: app.pilot.status.vx == 0); app.pilot.drive(); h.tap(shot('lifebuoy')); h.go(until=lambda: 'free again' in app.message, timeout=20); assert [n['title'] for n in g.notes.items][-1] == 'Was stuck, got free'
        app.set_agent(address='https://example.com/v1'); assert not app.has_key and 'key' not in app.provider(); app.load_agent(); assert app.ai_provider == 'My server'; app.remove_provider(); assert app.ai_provider == 'Token Harbor' and app.agent.key == 'harbor' and 'My server' not in f.read_text()
        app.store['assistant'] = dict(key='old', model='m', pictures=False); app.load_agent(); assert (app.ai_provider, app.agent.key, app.ai_model, app.agent.pictures) == ('Token Harbor', 'old', 'm', False)           # as 0.7.0 kept it
    finally: net.stop.set(); t.join(); app.on_stop(); net.close(); router.close()
