"""The walking network inside the app: where its weights come from, and running it. Only numpy, no learning library.

brain.py and policy.npz are copies of those in tarsus_ros/src/tarsus_walk/scripts; tests/test_network.py checks that they are the same.
"""
import hashlib, io, math, pathlib, re, ssl, threading, time, urllib.request, zipfile
import numpy as np
import brain

HERE = pathlib.Path(__file__).resolve().parent
BUILT_IN = HERE / 'policy.npz'
NEWEST = 'https://raw.githubusercontent.com/EnejiOhieku/Tarsus/main/software/tarsus_ros/src/tarsus_walk/scripts/policy.npz'
MOST = 20_000_000               # bytes
SILENCE = 0.5                   # s
FOV = 70, 60                    # degrees, the A010's


def check(data):
    """bytes of a weights file to a network that fits this robot, or a ValueError that a person can read. Nothing in the file is ever run"""
    if len(data) > MOST: raise ValueError('This file is too large to be a walking network')
    try:
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            if sum(i.file_size for i in z.infolist()) > 4 * MOST: raise ValueError('This file is too large to be a walking network')
        with np.load(io.BytesIO(data), allow_pickle=False) as f: w = {k: f[k] for k in f.files}
    except ValueError as e: raise ValueError(str(e) if 'too large' in str(e) else 'This is not a weights file. It should be a policy.npz')
    except Exception: raise ValueError('This is not a weights file. It should be a policy.npz')
    need = ('w0', 'b0', 'w1', 'b1', 'w2', 'b2', 'mean', 'std')
    if any(k not in w or w[k].dtype.kind != 'f' for k in need): raise ValueError('This file has no walking network in it')
    a, b = w['w0'].shape[-1], w['w1'].shape[-1]; fits = {'w0': (brain.INPUTS, a), 'b0': (a,), 'w1': (a, b), 'b1': (b,), 'w2': (b, brain.CONTINUOUS + 3), 'b2': (brain.CONTINUOUS + 3,), 'mean': (brain.INPUTS,), 'std': (brain.INPUTS,)}
    if any(w[k].shape != fits[k] for k in need): raise ValueError('This network was made for another version of the robot or the app')
    if not all(np.isfinite(w[k]).all() for k in need) or not (w['std'] > 0).all(): raise ValueError('This network is damaged: some of its numbers are not usable')
    return brain.Policy(io.BytesIO(data))


def about(policy, data):
    """one line about a network"""
    n = float(policy.w['decisions']) if 'decisions' in policy.w and policy.w['decisions'].size == 1 else 0; size = '-'.join(str(policy.w[k].shape[0]) for k in ('w0', 'w1', 'w2'))
    return f'Size {size}-{brain.CONTINUOUS + 3}, ' + (f'trained for {n / 1e6:.1f} million decisions, ' if n else '') + f'fingerprint {hashlib.sha256(data).hexdigest()[:8]}'


def address(text):
    """what a person pasted, as the address of the file itself: GitHub's page of a file, or a shared Google Drive file, works too"""
    text = text.strip() or NEWEST
    if m := re.fullmatch(r'https://github\.com/([^/]+/[^/]+)/(?:blob|raw)/([^?]+)(?:\?.*)?', text): return f'https://raw.githubusercontent.com/{m[1]}/{m[2]}'
    if m := re.match(r'https://drive\.google\.com/(?:file/d/|open\?id=|uc\?.*?id=)([\w-]+)', text): return f'https://drive.google.com/uc?export=download&id={m[1]}'
    return text


def fetch(text):
    """downloads weights. Only over https, so that nobody on the way can swap them"""
    url = address(text)
    if not re.match(r'https://|http://127\.0\.0\.1[:/]', url): raise ValueError('The address must start with https://')
    try:
        try: import certifi; safe = ssl.create_default_context(cafile=certifi.where())           # Android's Python does not know the phone's certificates
        except ImportError: safe = ssl.create_default_context()
        with urllib.request.urlopen(url, timeout=20, context=safe if url.startswith('https') else None) as r: data = r.read(MOST + 1)
    except urllib.error.HTTPError as e: raise ValueError('There is no file at this address' if e.code == 404 else f'The website refused: {e.code}')
    except OSError: raise ValueError('Could not download it. Is this phone or computer on the internet?')
    return data


def cloud(rows, cols, raw, unit_mm):
    """the robot's depth bytes as points, the same way tarsus_depth and tarsus_walk do it"""
    a = np.frombuffer(raw, np.uint8).reshape(rows, cols); v, u = np.nonzero((a > 0) & (a < 255)); z = a[v, u].astype(np.float32) * (unit_mm / 1000)
    fx, fy = cols / 2 / math.tan(math.radians(FOV[0]) / 2), rows / 2 / math.tan(math.radians(FOV[1]) / 2); p = np.stack([(u - (cols - 1) / 2) / fx * z, (v - (rows - 1) / 2) / fy * z, z], 1); return p[(z > .12) | (abs(p[:, 0]) < .1 * z)]


class Autopilot:
    """feeds the network with what the robot sends, and turns the speeds a person wants into whole commands. Any thread may call it"""
    def __init__(s, policy): s.lock = threading.Lock(); s.walker = brain.Walker(policy); s.heard = dict.fromkeys(('imu', 'feet', 'status', 'depth'), -9.); s.unit = 9.; s.points = s.fields = None; s.decided = s.took = 0.; s.up = False

    def use(s, policy):
        with s.lock: s.walker = brain.Walker(policy); s.fields = None

    def imu(s, m):
        now = time.monotonic(); q, w, a = m.orientation, m.angular_velocity, m.linear_acceleration; roll, pitch = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)), math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
        with s.lock: dt = min(.1, now - s.heard['imu']) if s.heard['imu'] > 0 else .02; s.heard['imu'] = now; s.walker.senses.imu(roll, pitch, [w.x, w.y, w.z], [a.x, a.y, a.z], dt)
    def feet(s, load):
        with s.lock: s.heard['feet'] = time.monotonic(); s.walker.senses.loads(list(load))
    def depth(s, w, h, raw): s.heard['depth'] = time.monotonic(); s.points = (h, w, raw) if len(raw) == w * h else None
    def status(s, m, up):
        with s.lock:
            if up and not s.up: s.walker.senses = brain.Senses(); s.fields = None               # a new walk starts with an empty map
            s.up = up; s.heard['status'] = time.monotonic(); s.walker.senses.status(m.vx, m.vy, m.wz, m.height)

    def silent(s):
        """the senses that are missing. Without depth it still walks, by feel"""
        now = time.monotonic(); return [k for k, t in s.heard.items() if now - t > SILENCE and k != 'depth']

    def decide(s, want):
        """BodyCommand fields, new every 0.2 s, or None while a sense is missing"""
        with s.lock:
            now = time.monotonic()
            if s.silent(): s.fields = None; return None
            if s.fields is None or now - s.decided >= brain.PERIOD - .01:
                if s.points: s.walker.senses.cloud(cloud(*s.points, s.unit)); s.points = None
                s.fields = s.walker.decide(want); s.decided = now; s.took = time.monotonic() - now
            return s.fields
