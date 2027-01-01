"""The assistant, against a pretend service that also does everything wrong that real ones do, and with a made-up robot"""
import http.server, json, math, threading, time
from types import SimpleNamespace as N
import numpy as np, pytest
import agent, guide, places, shapes, tools
from test_guide import BOX, World, look, room


class Service:
    """replies: a text, a message, a number (refused with it), 'gone' (hangs up), bytes (sent as they are), or a function of the request that returns one of these"""
    def __init__(s, replies, sees=True, models=('b', 'a')):
        s.asked, s.replies, s.sees, s.keys = [], list(replies), sees, []; me = s
        class H(http.server.BaseHTTPRequestHandler):
            def log_message(s, *a): pass
            def out(s, code, body): b = body if isinstance(body, bytes) else json.dumps(body).encode(); s.send_response(code); s.send_header('Content-Length', str(len(b))); s.end_headers(); s.wfile.write(b)
            def do_GET(s): s.out(200, dict(data=[dict(id=m) for m in models]))
            def do_POST(s):
                q = json.loads(s.rfile.read(int(s.headers['Content-Length']))); me.keys.append(s.headers['Authorization']); me.asked.append(q)
                if s.headers['Authorization'] != 'Bearer good': s.out(401, dict(error=dict(message='bad key secret-key'))); return
                if not me.sees and any(isinstance(m['content'], list) for m in q['messages'] if 'content' in m): s.out(400, dict(error=dict(message='text only'))); return
                if (why := sound(q['messages'])): s.out(400, dict(error=dict(message=why))); return
                r = me.replies.pop(0) if me.replies else 'ok'; r = r(q) if callable(r) else r
                if r == 'gone': s.connection.close()
                elif isinstance(r, tuple): s.out(r[0], dict(error=dict(message=r[1])))
                elif isinstance(r, int): s.out(r, dict(error=dict(message='no')))
                elif isinstance(r, bytes): s.out(200, r)
                else: s.out(200, dict(choices=[dict(message=r if isinstance(r, dict) else dict(role='assistant', content=r))], usage=dict(total_tokens=10)))
        s.web = http.server.ThreadingHTTPServer(('127.0.0.1', 0), H); s.web.handle_error = lambda *a: None; threading.Thread(target=s.web.serve_forever, daemon=True).start(); s.at = f'http://127.0.0.1:{s.web.server_port}/v1'

def sound(messages):
    """what strict services check: every call has its result right after it, and arguments are JSON"""
    waiting = []
    for m in messages:
        if set(m) - {'role', 'content', 'tool_calls', 'tool_call_id', 'reasoning_content'}: return f'unknown field in {m}'
        if m['role'] == 'tool':
            if m['tool_call_id'] not in waiting: return 'a result without a call'
            waiting.remove(m['tool_call_id']); continue
        if waiting: return 'a call without a result'
        for c in m.get('tool_calls') or []: json.loads(c['function']['arguments']); waiting.append(c['id'])
    return 'a call without a result' if waiting else ''

def use(name, /, **a): return dict(role='assistant', content=None, reasoning_content='hm', tool_calls=[dict(id='c1', type='function', function=dict(name=name, arguments=json.dumps(a)))])
def said(q): return [m.get('content') for m in q['messages'][1:]]

class FakeGuide:
    def __init__(s): s.did, s.names, s.lock, s.jpeg, s.m, s.pose, s.ok, s.why, s.doing, s.takes = [], {}, threading.RLock(), (b'jpg',), N(emote='', height=.066, roll=0., pitch=0.), (0., 0., 0.), True, '', '', 0; s.up = True; s.map = places.Map(); s.cloud = None; s.now_seen = []; s.seen_n = 0
    def scene(s): return 'a scene'
    def cannot(s): return s.why
    def fresh(s, what): return not s.why
    def known(s, name=None): return []
    def start(s, *a): s.did.append(a); return 1
    def wait(s, n, timeout=600, stop=lambda: False):
        end = time.time() + s.takes
        while time.time() < end and not stop(): time.sleep(.02)
        return 'Stopped' if stop() else 'Arrived'
    def cancel(s, *a): s.did.append('cancel')

@pytest.fixture(autouse=True)
def quickly(monkeypatch): real = threading.Event.wait; monkeypatch.setattr(agent, 'READY', 3.)
def make(tmp_path, replies, key='good', guide=None, **k):
    v = Service(replies, k.pop('sees', True), k.pop('models', ('b', 'a'))); g = guide or FakeGuide(); a = agent.Agent(g, tmp_path, key, v.at, k.pop('model', 'm'), **k); a.stopping = Hurry(); return v, g, a
class Hurry(threading.Event):
    """waits between two tries are ten times shorter here"""
    def wait(s, t=None): return super().wait(t if t is None or t < 1 else t / 10)


def test_uses_tools(tmp_path):
    steps = []; v, g, a = make(tmp_path, [use('find', thing='the couch'), use('come_back'), 'I found it.'], told=lambda t, kind: steps.append(t)); assert a.ask('find the sofa and come back') == 'I found it.'
    assert g.did[:2] == [('find', 'sofa'), ('home',)] and steps == ['find: the couch', 'come back'] and v.asked[1]['messages'][-1]['content'].startswith('Arrived') and v.asked[1]['messages'][-2]['reasoning_content'] == 'hm'
    v.replies.append('Yes.'); a.ask('sure?'); assert said(v.asked[-1]) == ['find the sofa and come back', 'I found it.', 'sure?'] and a.models() == ['a', 'b']

@pytest.mark.parametrize('call,why', [(use('go_to', x='far', y=1), 'must be a number'), (use('go_to', x=1), 'y is missing'), (use('go_to', x=float('nan'), y=1), 'must be a number'), (use('arm'), 'no tool'), (use('look_arund'), 'Did you mean look_around'), (dict(role='assistant', tool_calls=[dict(id='1', function=dict(name='go_to', arguments='far away'))]), 'x is missing')])
def test_refuses_nonsense(tmp_path, call, why): v, g, a = make(tmp_path, [call, 'done']); a.ask('x'); assert why in v.asked[1]['messages'][-1]['content'] and g.did == ['cancel']

@pytest.mark.parametrize('m', [
    dict(content='<tool_call>\n{"name": "go_to", "arguments": {"x": 1, "y": 2}}\n</tool_call>'), dict(content='```json\n{"name": "go-to", "parameters": {"x": 1, "y": "2 m",}}\n```'), dict(content='<｜tool▁calls▁begin｜><｜tool▁call▁begin｜>function<｜tool▁sep｜>go_to\n```json\n{"x":1,"y":2}\n```<｜tool▁call▁end｜><｜tool▁calls▁end｜>'),
    dict(content='<function=go_to><parameter=x>1</parameter><parameter=y>2</parameter></function>'), dict(content='go_to(1, y=2)'), dict(content='{"name": "go_to", "arguments": "{\\"x\\": 1, \\"y\\": 2}"}'), dict(content=[dict(type='text', text='go_to(x=1, y=2)')]), dict(content=None, function_call=dict(name='go_to', arguments='{"x": 1, "y": 2')),
    dict(content='', tool_calls=[dict(id=None, function=dict(name='functions.go_to', arguments="{'x': '1', 'y': '2'}"))]), dict(content='', tool_calls=[dict(id='a', function=dict(name='Go To', arguments=dict(arguments=dict(x=1, y=2))))])])
def test_understands_garbled_calls(tmp_path, m): v, g, a = make(tmp_path, [m, 'There.']); assert a.ask('x') == 'There.' and g.did[0] == ('go', 1., 2.)

def test_pictures(tmp_path):
    v, g, a = make(tmp_path, [use('look'), 'done']); a.ask('x'); assert v.asked[1]['messages'][-1]['content'][1]['image_url']['url'].startswith('data:image/jpeg;base64,')
    v, g, a = make(tmp_path, [use('look'), 'done', use('look'), 'done'], sees=False); assert a.ask('x') == 'done' and not a.sees; a.ask('y'); assert len(v.asked) == 5           # it learns that this model only reads text
    v, g, a = make(tmp_path, [use('look'), 'done'], pictures=False); a.ask('x'); assert not any(isinstance(m.get('content'), list) for q in v.asked for m in q['messages'])

def test_points_at_things_in_the_picture(tmp_path):
    import base64, io, sight; from PIL import Image; b = io.BytesIO(); im = Image.new('RGB', (640, 480), (40, 90, 40)); im.paste((250, 20, 20), (300, 180, 340, 220)); im.save(b, 'JPEG', quality=95)
    lean = (0., 0., .066); cloud = places.points(100, 100, look((0, 0, 0), [((1., -.1), (1., .1)), ((1.6, -1), (1.6, 1))]), 9, *lean); g = FakeGuide(); g.jpeg = b.getvalue(), (1., 0., math.pi / 2), lean, cloud
    v, _, a = make(tmp_path, [use('look'), use('point', across=50, down=46), use('point', across=1, down=3), use('go_near', x=1., y=1.), 'done'], guide=g); a.ask('x'); r = [m['content'] for m in v.asked[-1]['messages'] if m['role'] == 'tool']
    assert '0.99 m' in r[1] or '1.00 m' in r[1] or '1.01 m' in r[1]; assert 'straight ahead' in r[1] and 'x 1.00, y 1.0' in r[1].replace('y 0.99', 'y 1.0') and 'cm above the floor' in r[1] and 'distance is unknown' in r[2] and 'left' in r[2], r          # the near board, not the wall behind it
    p = v.asked[2]['messages'][-1]['content']; assert 'enlarged' in p[0]['text']; big = Image.open(io.BytesIO(base64.b64decode(p[1]['image_url']['url'].split(',')[1]))).convert('RGB'); assert big.size == (639, 480) and big.getpixel((320, 200))[0] > 200 and big.getpixel((30, 30))[1] > 70 and sum(isinstance(m.get('content'), list) for m in v.asked[2]['messages']) == 1
    import sys; from unittest import mock; whole = np.asarray(im)
    with mock.patch.object(sight, 'pixels', lambda j: whole), mock.patch.dict(sys.modules, {'PIL': None}): u = sight.enlarged(b'', .5, .4167)          # as on Android
    assert u.startswith('data:image/png') and Image.open(io.BytesIO(base64.b64decode(u.split(',')[1]))).convert('RGB').getpixel((320, 240)) == (250, 20, 20)
    assert sight.spot(.5, .95, None, *lean)[3] == 'floor' and sight.spot(.5, .1, None, *lean)[3] == 'direction'

def test_memory(tmp_path):
    v, g, a = make(tmp_path, [use('learn_routine', name='patrol', steps='explore, come back'), use('remember', fact='The door is red'), use('run_program', code='go(1, 2)\nreturn x()', save_as='walk there', about='goes to 1, 2'), 'done']); a.ask('x'); b = agent.Agent(g, tmp_path, 'good', v.at); v.replies.append('done'); b.ask('patrol')
    head = v.asked[-1]['messages'][0]['content']; assert 'explore, come back' in head and 'The door is red' in head and 'walk there: goes to 1, 2' in head and ('go', 1., 2.) in g.did
    v.replies += [use('run_saved', name='walk there'), use('forget', words='patrol'), use('forget', words='walk there'), 'done']; b.ask('x'); assert b.memory() == dict(facts=['The door is red'], routines={}, programs={}, kept={}) and g.did.count(('go', 1., 2.)) == 2

def test_trouble(tmp_path):
    v, g, a = make(tmp_path, [], key='secret-key')
    with pytest.raises(agent.Trouble, match='does not accept') as e: a.ask('x')
    assert 'secret-key' not in str(e.value) and not a.busy.locked()
    a.key = ''
    a.address = 'https://127.0.0.1:1/v1'
    with pytest.raises(agent.Trouble, match='needs a key'): a.ask('x')
    a.address, a.model = v.at, ''
    with pytest.raises(agent.Trouble, match='Choose a model'): a.ask('x')
    a.model = 'm'; assert [agent.at_home(u) for u in ('http://192.168.1.5:11434/v1', 'http://localhost:1/v1', 'http://8.8.8.8/v1', 'http://10.example.com/v1', 'https://x.org')] == [True, True, False, False, False]
    a.key, a.address = 'good', 'http://example.com/v1'
    with pytest.raises(agent.Trouble, match='https'): a.ask('x')


# what goes wrong on the way
def test_a_rough_day_at_the_service(tmp_path):
    v, g, a = make(tmp_path, [503, 'gone', use('come_back'), 'gone', 'gone', 429, '', use('find', thing='ball'), b'{"choices": []}', dict(role='assistant', content=None), 'Found it.']); assert a.ask('x') == 'Found it.' and g.did[:2] == [('home',), ('find', 'ball')]          # and nothing is done twice

def test_no_internet_for_long(tmp_path, monkeypatch):
    monkeypatch.setattr(agent, 'OFFLINE', 12.); heard = []; v, g, a = make(tmp_path, [use('come_back')] + ['gone'] * 50, told=lambda t, kind: heard.append(kind))
    with pytest.raises(agent.Trouble, match='on the internet'): a.ask('go home and wave')
    assert 'wait' in heard and a.left['request'] == 'go home and wave' and not a.busy.locked()
    b = agent.Agent(g, tmp_path, 'good', v.at, 'm'); v.replies = ['Back, and waved.']; assert b.resume() == 'Back, and waved.' and b.left is None             # a new start of the app goes on where it was
    q = v.asked[-1]['messages']; assert q[1]['content'] == 'go home and wave' and q[3]['content'].startswith('Arrived') and 'interrupted' in q[-1]['content']

def test_a_free_model_stands_in_and_never_one_that_costs(tmp_path):
    v = [429] * 4 + [use('come_back'), 'Done it.']; v, g, a = make(tmp_path, v, model='x:free', models=('dear', 'y:free', 'x:free', 'embed:free')); assert a.ask('x') == 'Done it.' and [q['model'] for q in v.asked] == ['x:free'] * 4 + ['y:free'] * 2
    v, g, a = make(tmp_path, [404], models=('dear', 'other'))
    with pytest.raises(agent.Trouble, match='no such model'): a.ask('x')
    assert [q['model'] for q in v.asked] == ['m']
    v, g, a = make(tmp_path, [404, 'Hi.'], models=('dear', 'other')); a.spare = 'other'; assert a.ask('x') == 'Hi.' and v.asked[-1]['model'] == 'other'            # the person chose it

def test_too_much_talk_is_summed_up(tmp_path):
    n = [0]
    def worker(q):
        if 'tools' not in q: return 'Done: walked. Found: ball at 1.0, 2.0.'
        n[0] += 1; return use('go_to', x=n[0], y=0) if n[0] < 60 else 'All 59 places seen.'
    v, g, a = make(tmp_path, [worker] * 200); a.room = 3000; g.wait = lambda *k, **q: 'Arrived ' + 'and saw many things ' * 30; assert a.ask('visit 59 places') == 'All 59 places seen.' and len(g.did) == 60
    assert max(agent.size(q['messages']) for q in v.asked if 'tools' in q) < 6000 and all('visit 59 places' in said(q) for q in v.asked if 'tools' in q) and 'ball at 1.0, 2.0' in str(v.asked[-1])
    v, g, a = make(tmp_path / '..', [use('go_to', x=k, y=0) for k in range(12)] + [(400, "This model's maximum context length is 4096 tokens"), 'Summary.', 'Fine.']); assert a.ask('y') == 'Fine.' and a.room < agent.ROOM

def test_going_in_circles(tmp_path):
    v, g, a = make(tmp_path, [use('go_to', x=1, y=1)] * 9 + ['I give up.']); assert a.ask('x') == 'I give up.' and g.did.count(('go', 1., 1.)) == agent.SAME[1] - 1; r = [q['messages'][-1]['content'] for q in v.asked[1:]]; assert 'third time' in r[2] and 'third time' not in r[1] and r[7].startswith('Not done')

def test_an_inspection_ends_in_a_report(tmp_path, monkeypatch):
    """also when the model forgets it, or runs out of steps"""
    made = []; report = lambda title, summary: made.append((title, summary)) or 'report.html'; g = FakeGuide(); g.note = lambda *k: 1; g.newest = lambda: None; finding = use('note', title='Rust', details='On the flange.')
    v, g, a = make(tmp_path, [finding, 'There is rust.', use('finish_report', title='Yard', summary='Rust.'), 'Done.'], guide=g, report=report); assert a.ask('inspect') == 'Done.' and made == [('Yard', 'Rust.')] and 'no report' in v.asked[2]['messages'][-1]['content']
    v, g, a = make(tmp_path, [finding, 'Noted.', 'Noted.'], guide=g, report=report); assert a.ask('write that down') == 'Noted.' and len(made) == 1
    monkeypatch.setattr(agent, 'LONG', 0); v, g, a = make(tmp_path, [finding, use('finish_report', title='Yard', summary='Rust.'), 'Done.'], guide=g, report=report); a.ask('inspect'); assert 'the battery empties' in v.asked[1]['messages'][-1]['content']; made.pop()
    monkeypatch.setattr(agent, 'STEPS', 9); v, g, a = make(tmp_path, [finding] + [use('look_around')] * 8, guide=g, report=report); r = a.ask('inspect'); assert 'more than 9 steps' in r and 'report.html' in r and len(made) == 2
    assert any('8 steps left' in str(m.get('content')) for m in v.asked[1]['messages'])


def test_a_plan_is_finished(tmp_path):
    heard = []; v, g, a = make(tmp_path, [use('plan', steps=['Go home', 'Wave']), use('come_back'), use('step_done', number=1), 'I am home.', use('emote', name='hello'), use('step_done', number=2), 'Home, and waved.'], told=lambda t, kind: kind == 'plan' and heard.append(t), emote=lambda n: (True, '')); assert a.ask('x') == 'Home, and waved.'
    assert 'open steps: Wave' in v.asked[4]['messages'][-1]['content'] and heard[-1] == '[x] 1. Go home\n[x] 2. Wave'
    v, g, a = make(tmp_path, ['I will now look for the ball.', use('find', thing='ball'), 'It is here.']); assert a.ask('x') == 'It is here.' and g.did[0] == ('find', 'ball')
    v, g, a = make(tmp_path, [use('plan', steps='1. a\n2. b'), 'Cannot.', 'Still cannot, sorry.']); assert a.ask('x') == 'Still cannot, sorry.'          # reminded once, not for ever


# the person, while it works
def test_stops_at_once(tmp_path):
    v, g, a = make(tmp_path, [use('wait', seconds=600), 'never']); out = []; t = threading.Thread(target=lambda: out.append(a.ask('x'))); t.start(); time.sleep(.5)
    with pytest.raises(agent.Trouble, match='busy'): a.ask('y')
    a.stop(); t.join(3); assert out == ['Stopped.'] and v.replies == ['never'] and a.left['request'] == 'x'
    v, g, a = make(tmp_path, [lambda q: time.sleep(5) or 'late']); t = threading.Thread(target=lambda: out.append(a.ask('x'))); t.start(); time.sleep(.4); s = time.time(); a.stop(); t.join(3); assert out[1:] == ['Stopped.'] and time.time() - s < .5            # also while the service thinks

def test_listens_while_it_works(tmp_path):
    heard = []; v, g, a = make(tmp_path, [use('explore'), 'It is going well.', 'INTERRUPT: Coming back.', use('come_back'), 'Here I am.'], told=lambda t, kind: kind == 'answer' and heard.append(t)); g.takes = 3.; out = []; t = threading.Thread(target=lambda: (out.append(a.ask('explore')))); t.start(); time.sleep(.8)
    assert a.say('how is it going?'); time.sleep(.6); g.takes = 0; assert t.is_alive() and g.did == [('explore',)]; a.say('come back now'); t.join(5); assert out == ['Here I am.'] and heard == ['It is going well.', 'Coming back.'] and g.did[1] == ('home',) and not a.say('hello')
    r = v.asked[3]['messages'][-1]['content']; assert 'how is it going?' in r and 'come back now' in r

def test_asks_the_person(tmp_path):
    asked = []; v, g, a = make(tmp_path, [use('ask_person', question='Red or blue?'), lambda q: q['messages'][-1]['content']], told=lambda t, kind: kind == 'question' and (asked.append(t), threading.Timer(.2, a.say, ['Blue']).start())); assert a.ask('x') == 'The person answered: Blue' and asked == ['Red or blue?']

def test_waits_for_the_robot(tmp_path, monkeypatch):
    heard = []; v, g, a = make(tmp_path, [use('come_back'), 'Home.'], told=lambda t, kind: kind == 'wait' and heard.append(t)); g.why = 'The robot must be standing first'; monkeypatch.setattr(agent, 'READY', 30.); threading.Timer(2.5, lambda: setattr(g, 'why', '')).start(); assert a.ask('x') == 'Home.' and g.did[0] == ('home',) and 'orange button' in heard[0]
    monkeypatch.setattr(agent, 'READY', .5); v.replies += [use('come_back'), 'Please stand me up.']; g.why = 'The robot must be standing first'; g.did.clear(); assert a.ask('x') == 'Please stand me up.' and g.did == ['cancel'] and 'standing first' in v.asked[-1]['messages'][-1]['content']

def test_later(tmp_path):
    due = []; v, g, a = make(tmp_path, [use('later', task='wave', minutes=.5), 'I will do it.']); a.on_due = due.append; a.ask('x'); assert a.jobs[0]['task'] == 'wave'; a.jobs[0]['at'] = time.time(); time.sleep(1.2); assert due == ['wave'] and not a.jobs
    a.schedule('look', 5, True); a.jobs[0]['at'] = 0; time.sleep(.8); assert due[-1] == 'look' and a.jobs[0]['at'] > time.time() + 200 and a.unschedule(0) == '1 ended'


# programs
def test_programs_are_rehearsed(tmp_path):
    code = 'a = nearest("ball")\nwalk(0.5)\nprint(a.x)'; v, g, a = make(tmp_path, [use('run_program', code='walk(0.5'), use('run_program', code='wlak(1)'), use('run_program', code=code), 'ok then']); a.ask('x'); r = [q['messages'][-1]['content'] for q in v.asked[1:]]; assert g.did == ['cancel'] and 'line 1' in r[0] and 'Did you mean walk' in r[1] and 'line 3' in r[2] and 'None' in r[2]
    assert tools.rehearse(a, _p('while distance_ahead() > 0.5: walk(0.1)'), {}) == '' and tools.rehearse(a, _p('find("ball")\nb = nearest("ball")\nprint(b.away)\nfor o in objects(): print(o.width)\nif distance(20) < 1: turn(20)'), {}) == '' and 'number' in tools.rehearse(a, _p('go("a", 1)'), {})
def _p(code): p = tools.Program(code, tools.names()); assert not p.check(), p.check(); return p

def test_a_program_walks_a_square(tmp_path):
    w = World([]); v, g, a = make(tmp_path, [use('run_program', code='''
        side = inputs().side
        corners = 0
        for k in range(4):
            walk(side)
            turn(90)
            corners += 1
            print(f"corner {corners} at {x():.1f}, {y():.1f}")
        try: go(50, 50)
        except: say("too far")
        return round(hypot(x(), y()), 1)''', inputs=dict(side=.4)), lambda q: q['messages'][-1]['content']], guide=w.g, told=lambda t, kind: kind == 'say' and heard.append(t)); heard = []
    try: r = a.ask('x'); assert 'returned 0' in r and 'corner 2 at 0.' in r and heard == ['too far'] and math.hypot(*w.at[:2]) < .25, r
    finally: w.close()

def test_a_program_stops_with_the_person(tmp_path):
    w = World([]); v, g, a = make(tmp_path, [use('run_program', code='while True:\n    try: walk(0.3)\n    except: pass')], guide=w.g); threading.Timer(3, a.stop).start()
    try: t = time.time(); assert a.ask('x') == 'Stopped.' and time.time() - t < 4.5 and w.g.want is None
    finally: w.close()

def test_only_the_body_can_be_moved():
    assert not {k for k in [*tools.functions(), *tools.TOOLS] if any(w in k for w in ('servo', 'joint', 'arm', 'femur', 'coxa', 'tibia', 'param', 'setting', 'clear_fault'))}


# the point cloud
def cloud(walls, hole=None): return places.points(100, 100, look((0, 0, 0), walls, hole=hole), 9, 0, 0, .066)
def test_shapes():
    p = cloud([((1., -.2), (1., .1)), ((1.5, .4), (1.5, .5))]); o = shapes.objects(p); assert len(o) == 2 and o[0]['away'] == pytest.approx(1., abs=.03) and o[0]['width'] == pytest.approx(.3, abs=.04) and o[0]['height'] == pytest.approx(.2, abs=.02) and o[0]['angle'] == pytest.approx(-2.9, abs=2) and o[1]['angle'] > 10
    assert shapes.distance(p, 0) == pytest.approx(1., abs=.03) and shapes.distance(p, 30) == places.FAR and shapes.distance(p, 80) is None and shapes.headroom(p) is None
    a = shapes.gaps(*places.Map.rays(cloud([((1., -.8), (1., -.25)), ((1., .25), (1., .8))]))); assert a[0]['fits'] and a[0]['width'] == pytest.approx(.5, abs=.12) and abs(a[0]['angle']) < 3; assert not any(q['fits'] for q in shapes.gaps(*places.Map.rays(cloud([((1., -.8), (1., -.1)), ((1., .1), (1., .8))]))))
    assert shapes.ground(cloud([], hole=.38))['hole'] == pytest.approx(.36, abs=.05) and shapes.ground(p)['hole'] is None and abs(shapes.ground(p)['slope']) < 1 and 'hole' in shapes.tell(cloud([], hole=.38), *places.Map.rays(cloud([], hole=.38)))
    m = room(); t = shapes.sketch(m.sure, (0, 0, 0), [dict(name='ball', x=.5, y=.5)], dict(door=(-.5, 0))); assert 'A ball' in t and 'B door' in t and t.count('R') >= 1 and '#' in t and max(map(len, t.split('\n')[1:])) <= 45
