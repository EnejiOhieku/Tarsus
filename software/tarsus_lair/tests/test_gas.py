"""Following gas to a leak, and the inspection report. The gas is the simulator's: a cloud with wind and puffs, and a slow sensor."""
import html, math, re, struct, time, types, zlib
import numpy as np, pytest
import conftest, guide, nose, places, report, tools          # conftest first: it finds the simulator
from core import C, SimRobot, ffi, gas

N = types.SimpleNamespace
def reading(ppm, state=nose.CLEAR): return N(state=state, ppm=ppm, alarm=1000., voltage=1., ratio=.8)


def hunt(seed, pipe):
    """guide.py's way of measuring, in simulated time. Returns (how far the answer is off, how far it says it may be off, did it find a peak)"""
    rng = np.random.default_rng(seed); a, d, w, b = rng.uniform(0, 7), rng.uniform(1, 2.2), rng.uniform(0, .2), rng.uniform(0, 7); leak = np.array([rng.uniform(-.5, 2.5), .46, rng.uniform(.1, .8)] if pipe else [d * math.cos(a), d * math.sin(a), rng.uniform(.05, .6)])
    air, m, g, cfg = gas.Air([(leak, rng.uniform(600, 2000), (w * math.cos(b), w * math.sin(b)))], rng), gas.MQ4(rng), ffi.new('struct tc_gas *'), ffi.new('struct tc_gas_config *', dict(alarm=1000)); at, h = np.zeros(2), nose.Hunt()
    def smell(n, clean=False):
        out = []
        for _ in range(n): C.tc_gas_update(g, cfg, .1, m.volts(0 if clean else air.ppm((*at, .094), .1), .1)); out.append(g.ppm)
        return out
    smell(1000, True)
    for _ in range(guide.SNIFFS):
        for _ in range(4):
            v = np.log(np.maximum(smell(40), 10))
            if abs(np.polyfit(np.arange(40) * .1, v, 1)[0]) < .03: break
        h.add(*at, math.exp(v.mean())); x, y, off = h.source()
        if len(h.at) > 3 and off < .35 and math.hypot(at[0] - x, at[1] - y) < .45: break
        p = h.next(at, lambda x, y: 0. if math.hypot(x - leak[0], y - leak[1]) > .3 and (not pipe or abs(y) < .12) else None)
        if not p: break
        p = np.array(p); steps = max(1, round(np.linalg.norm(p - at) / .01)); way = (p - at) / steps
        for _ in range(steps): at += way; smell(1)
    if off > .6: x, y, _ = h.best; off = 1.
    return math.hypot(x - leak[0], y - leak[1]), off, h.peak


@pytest.mark.parametrize('pipe', (False, True))
def test_finds_leaks(pipe):
    r = [hunt(k, pipe) for k in range(14)]; off = np.array([q[0] for q in r]); print(np.round(off, 2)); assert np.median(off) < (.65 if pipe else .4) and (off < 1.2).mean() > .85 and sum(q[2] for q in r) > 8          # in a pipe it cannot get beside the leak


def test_air():
    a = nose.Air(); assert not a.here and 'no gas sensor' in a.missing(); a.reading(reading(math.nan, nose.WARMING), (0., 0., 0.)); assert 'warming up' in a.missing() and a.ppm is None and not a.spots
    a.reading(reading(300.), (1., 0., math.pi / 2)); (x, y, p), = a.spots.values(); assert (x, y) == pytest.approx((1.026, .066)) and p == 300          # the sensor is at the front right
    a.reading(reading(2000., nose.ALARM), (1., 0., math.pi / 2)); assert a.alarm and a.most[2] == 2000 and len(a.spots) == 1 and 300 < list(a.spots.values())[0][2] < 2000
    a.heard -= 5; assert not a.ready and not a.alarm and a.ppm is None
    assert [nose.about(v) for v in (4.2, 47, 123, 1575, 9999)] == ['0', '50', '120', '1600', '10000']


def test_sensor_is_where_the_simulated_robot_has_it():
    s = SimRobot('flat'); d = s.d.xpos[s.nose] - s.d.xpos[1]; assert (d[1], -d[0]) == pytest.approx(nose.AT, abs=.002)


def test_follows_the_gas_by_itself():
    """with the made-up robot of test_guide.py: the reading grows towards a place, and there is too much of it there"""
    from test_guide import World
    w = World([]); g = w.g; leak = (1., .5)
    try:
        n = g.start('leak'); assert 'no gas sensor' in g.wait(n, 5)
        go = [True]; import threading
        def smell():
            while go[0]: x, y = places.ahead(w.at, *nose.AT); g.gas(reading(1700 / (math.hypot(x - leak[0], y - leak[1]) + .15))); time.sleep(.1)
        t = threading.Thread(target=smell); t.start(); r = g.wait(g.start('leak'), 150); go[0] = False; t.join(); print(r)
        assert g.ok and 'went no nearer' in r and math.hypot(w.at[0] - leak[0], w.at[1] - leak[1]) < .35 and math.hypot(g.names[guide.LEAK][0] - leak[0], g.names[guide.LEAK][1] - leak[1]) < .5
        i, = g.notes.items; assert i['title'] == 'Gas leak' and i['grade'] == 'urgent' and i['ppm'] > 1000
    finally: w.close()


def test_inspects_without_a_language_model():
    """its own round: looks around, photos on the way, back to the start. No gas sensor here, so nothing about gas"""
    from test_guide import World
    w = World([((1.2, -1.2), (1.2, 1.2)), ((-1.2, 1.2), (1.2, 1.2)), ((-1.2, -1.2), (1.2, -1.2)), ((-1.2, -1.2), (-1.2, 1.2))]); g = w.g
    try: r = g.wait(g.start('inspect', .6), 150); print(r); assert g.ok and r.startswith('Inspected ') and 'gas' not in r and math.hypot(*w.at[:2]) < .3 and g.notes.items and all(i['grade'] == 'photo' for i in g.notes.items)
    finally: w.close()


def test_the_sides_of_a_pipe_are_no_walls():
    """the robot may walk a little up the side of a pipe. A flat floor with walls, or a slope, stays as it is"""
    from core import Eyes
    import mujoco
    s = SimRobot('pipe'); s.d.qpos[2] = .067; mujoco.mj_forward(s.m, s.d); rows, cols, px = s.depth(Eyes(s).packet()); p = places.points(rows, cols, px, 9, 0, 0, .066); assert places.in_pipe(p) is not p
    near, _ = places.Map.rays(p); side = abs(near * np.sin(np.linspace(-places.HALF, places.HALF, places.RAYS))); assert np.nanmin(side[side > .1]) > .25
    from test_guide import H, look
    for walls in ([], *([((.2, w), (2, w)), ((.2, -w), (2, -w))] for w in (.2, .25, .3, .35, .4, .5)), [((.2, .25), (2, .25))], [((.6, -.5), (.6, .5))]): q = places.points(100, 100, look((0, 0, 0), walls), 9, 0, 0, H); assert places.in_pipe(q) is q


def test_never_ends_a_walk_too_near_a_wall():
    m = places.Map(); i, j = m.cell(0, 0); m.sure[i - 20:i + 20, j - 20:j + 20] = -2; m.sure[i + 10, j - 20:j + 20] = 3          # a wall, or the end of the floor, half a metre ahead
    for _ in range(4): at = (m.path((.28, 0., 0.), .45, 0.) or [(0, 0)])[-1]; assert at[0] < .5 - places.BODY + .03


# the report
JPEG = b'\xff\xd8' + bytes(50) + b'\xff\xd9'

def filled():
    g = guide.Guide(lambda: None); g.status(N(vx=0., vy=0., wz=0., roll=0., pitch=0., height=.07, stop_reason='', emote='', battery_voltage=7.6), True)
    for k in range(40): g.air.reading(reading(50. * k), (k * .03, 0., 0.)); g.air.past[-1] = (1000. + 10 * k, 50. * k); g.notes.walked((k * .03, 0., 0.), 7.6 - .01 * k)
    g.map.sure[115:150, 110:130] = -2; g.map.sure[150, 110:130] = 3; return g

def test_report(tmp_path):
    g = filled(); a = N(unreported=False, guide=g); assert 'Number 1' in tools.TOOLS['note'][0](a, 'Crack <b>in</b> the wall', 'About 30 cm & rusty', 'watch', 1., .2); g.note('Photo', grade='photo', jpeg=JPEG); g.note('Hole', grade='urgent', at=(.5, -.3)); assert 'grade must be' in tools.TOOLS['note'][0](a, 'x', grade='bad')
    t = g.notes.page('Pipe P7 & more', '', g); assert 'Crack &lt;b&gt;in&lt;/b&gt; the wall' in t and '30 cm &amp; rusty' in t and '<b>in</b>' not in t and '<title>Pipe P7 &amp; more</title>' in t and '2 findings: 1 to act on now and 1 to keep an eye on.' in t
    assert t.index('>Hole<') < t.index('Crack &lt;'), 'the most urgent comes first'; assert 'simulated' not in t and 'src="http' not in t and 'url(http' not in t and t.count('data:image/jpeg') == 1 and '7.6 to 7.2 V' in t and 'Alarm at 1000 ppm' in t and 'about 2000 ppm' in t and 'does not show that a place is safe' in t
    m = re.search(r'data:image/png;base64,([^"]+)', t)[1]; import base64; b = base64.b64decode(m); w, h = struct.unpack('>II', b[16:24]); assert b[:4] == b'\x89PNG' and len(zlib.decompress(b[41:41 + struct.unpack('>I', b[33:37])[0]])) == h * (1 + 3 * w)
    g.notes.simulated = True; assert '<b>simulated</b> robot' in g.notes.page('', 'All is well.', g) and 'All is well.' in g.notes.page('', 'All is well.', g)
    where, opens = report.save(t, folder=tmp_path / 'new'); assert where == opens and (tmp_path / 'new').is_dir() and open(where, encoding='utf-8').read() == t; took = []; assert report.save(t, N(to_downloads=lambda *a: took.append(a) or 'content://1')) == ('Downloads, in Tarsus', 'content://1') and took[0][1:] == ('text/html', t.encode()) and took[0][0].endswith('.html'); g.close()

def test_report_of_nothing_and_of_much():
    g = guide.Guide(lambda: None); t = g.notes.page('', '', g); assert 'No findings were written down' in t and 'Gas along' not in t and '<svg' in t
    for _ in range(report.MOST): assert g.note('x')
    assert g.note('x') == 0; g.forget(); assert not g.notes.items and not g.air.spots; g.close()


def test_assistant_tools():
    g = filled(); lamp, made = [], []; a = N(guide=g, light=lambda *q: lamp.append(q) or (True, ''), report=lambda *q: made.append(q) or '~/x.html'); t = {k: f[0] for k, f in tools.TOOLS.items()}; assert 'ppm of methane' in t['smell'](a)
    assert t['light'](a, 'on', 250) == 'Done' and lamp == [('on', 100)] and 'mode must' in t['light'](a, 'bright'); a.light = None; assert 'cannot' in t['light'](a, 'on'); assert t['finish_report'](a, 'T', 'S') == 'Saved in ~/x.html' and made == [('T', 'S')]; a.report = None; assert 'only' in t['finish_report'](a, 'T', 'S')
    g.air.heard = time.monotonic(); assert 'smells gas' in tools.until(a, 'gas')(); g.close()
