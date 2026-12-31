"""The walking network inside the app: weights files, downloads, and a drive over steps in the simulator without ROS."""
import http.server, io, math, threading, time, zipfile
import numpy as np, pytest
from conftest import LAIR, free_port, wait
import brain, network
from pilot import Pilot
from rosz import ZenohLink

WALK = LAIR.parent / 'tarsus_ros/src/tarsus_walk/scripts'; GOOD = network.BUILT_IN.read_bytes()


def test_copies_are_the_same():
    for f in ('brain.py', 'policy.npz'): assert (LAIR / f).read_bytes() == (WALK / f).read_bytes(), f'copy {f} from {WALK} again'


def changed(**k):
    w = {**dict(np.load(io.BytesIO(GOOD))), **k}; b = io.BytesIO(); np.savez_compressed(b, **{a: v for a, v in w.items() if v is not None}); return b.getvalue()


def test_only_a_fitting_network_is_accepted():
    p = network.check(GOOD); assert 'Size 227-192-96-11' in network.about(p, GOOD); wide = changed(w0=np.zeros((227, 256), 'f4'), b0=np.zeros(256, 'f4'), w1=np.zeros((256, 96), 'f4'), decisions=np.float32(5e7)); assert 'trained for 50.0 million' in network.about(network.check(wide), wide)
    bomb = io.BytesIO()
    with zipfile.ZipFile(bomb, 'w', zipfile.ZIP_DEFLATED) as z: z.writestr('w0.npy', bytes(90_000_000))
    for bad, why in ((b'', 'not a weights file'), (b'<html>', 'not a weights file'), (GOOD[:5000], 'not a weights file'), (changed(w2=None), 'no walking network'), (changed(w0=np.zeros((226, 192), 'f4')), 'another version'), (changed(b1=np.full(96, np.nan, 'f4')), 'damaged'),
                     (changed(std=np.zeros(227, 'f4')), 'damaged'), (changed(w0=np.array([{}], object)), 'not a weights file'), (bomb.getvalue(), 'too large'), (bytes(network.MOST + 1), 'too large')):
        with pytest.raises(ValueError, match=why): network.check(bad)


def test_addresses():
    raw = 'https://raw.githubusercontent.com/me/robot/main/a/policy.npz'; assert network.address('') == network.NEWEST and network.address(' https://github.com/me/robot/blob/main/a/policy.npz ') == raw == network.address(raw)
    assert network.address('https://drive.google.com/file/d/1aB-_c/view?usp=sharing') == 'https://drive.google.com/uc?export=download&id=1aB-_c'
    for bad in ('http://example.com/policy.npz', 'file:///etc/passwd', 'policy.npz'):
        with pytest.raises(ValueError, match='https'): network.fetch(bad)


@pytest.fixture
def website():
    class H(http.server.BaseHTTPRequestHandler):
        def do_GET(s): ok = s.path == '/policy.npz'; s.send_response(200 if ok else 404); s.end_headers(); s.wfile.write(GOOD if ok else b'no')
        def log_message(s, *a): pass
    x = http.server.ThreadingHTTPServer(('127.0.0.1', 0), H); threading.Thread(target=x.serve_forever, daemon=True).start(); yield f'http://127.0.0.1:{x.server_port}'; x.shutdown()


def test_download(website):
    assert network.fetch(website + '/policy.npz') == GOOD
    with pytest.raises(ValueError, match='no file'): network.fetch(website + '/other')
    with pytest.raises(ValueError, match='Could not download'): network.fetch('http://127.0.0.1:9/policy.npz')


def test_points_are_those_of_ros():
    import importlib.machinery, importlib.util, re
    source = (LAIR.parent / 'tarsus_ros/src/tarsus_depth/scripts/depth').read_text(); space = {'np': np, 'math': math}; [exec(m, space) for m in re.findall(r'^def (?:metres|lens|points)\(.*?(?=^\S|\Z)', source.replace('\n\n\n', '\n#\n'), re.M | re.S)]
    raw = np.random.default_rng(0).integers(0, 256, 10000, np.uint8).tobytes(); p = space['points'](space['metres'](raw, 100, 100, 9.), *space['lens'](100, 100, 70., 60.)); p = p[(p[:, 2] > .12) | (abs(p[:, 0]) < .1 * p[:, 2])]; assert np.allclose(network.cloud(100, 100, raw, 9.), p, atol=1e-5)


def test_walks_over_steps_without_ros():
    """the simulated robot on steps, and only the app's own code. The usual gait gets stuck there"""
    from robot import Networked, rough, run
    at = f'127.0.0.1:{free_port()}'; hub = ZenohLink(listen=at); sim = rough('steps', .9, 1); net = Networked(sim, at); net.start(video=False); t = threading.Thread(target=run, args=(sim, net)); t.start(); p = Pilot(ZenohLink(at))
    try:
        p.auto = network.Autopilot(network.check(GOOD)); wait(lambda: p.connected and p.depth); p.learn_scale(); assert p.auto.unit == 9; assert p.ask('arm')[0]; wait(lambda: p.mode == 'seated'); time.sleep(1); assert p.ask('stand')[0]; wait(lambda: p.mode == 'standing'); assert p.chose is None
        p.smart = True; p.drive(forward=.09); start = sim.position(); time.sleep(15); went = (sim.position() - start)[1]; print(f'\nsimulated: {went:.2f} m of 1.35 m, one decision {1e3 * p.auto.took:.1f} ms, chose {p.chose}'); assert went > .9 and p.mode == 'walking' and p.chose['height'] > .06 and p.status.owner == 2
        p.auto.feet = lambda load: None; wait(lambda: p.chose is None, 3); wait(lambda: p.mode == 'standing', 2); wait(lambda: p.mode in ('sitting', 'seated', 'disarmed'), 8)               # a sense falls silent: no more commands. The robot stands, and after 5 s sits down by itself
    finally: net.stop.set(); t.join(); p.close(); net.close(); hub.close()
