"""Recognising things in the camera picture, on this phone or computer, and working out where they are.

The network is YOLOX-Tiny (Megvii, Apache License 2.0, sight.onnx), trained by its makers on photos of 80 everyday things. On a
computer it runs with onnxruntime, on Android with the same library's Java version. Pictures do not leave the device here.
"""
import base64, io, math, pathlib, struct, zlib
import numpy as np
from places import HIGH, leaned

HERE = pathlib.Path(__file__).resolve().parent
SIZE = 416
CAMERA = (.056, 0., .0415)                  # m, the lens in the robot, from tarsus.urdf.xacro
FOVY = math.radians(92.2)                   # of the 4:3 picture
NAMES = ('person,bicycle,car,motorcycle,airplane,bus,train,truck,boat,traffic light,fire hydrant,stop sign,parking meter,bench,bird,cat,dog,horse,sheep,cow,elephant,bear,zebra,giraffe,backpack,umbrella,handbag,tie,suitcase,'
         'frisbee,skis,snowboard,ball,kite,baseball bat,baseball glove,skateboard,surfboard,tennis racket,bottle,wine glass,cup,fork,knife,spoon,bowl,banana,apple,sandwich,orange,broccoli,carrot,hot dog,pizza,donut,cake,'
         'chair,sofa,potted plant,bed,table,toilet,tv,laptop,mouse,remote,keyboard,phone,microwave,oven,toaster,sink,fridge,book,clock,vase,scissors,teddy bear,hair dryer,toothbrush').split(',')
NEVER = set('airplane,bus,train,boat,elephant,bear,zebra,giraffe,kite,skis,snowboard,surfboard,umbrella'.split(','))      # a robot of this size hardly ever stands before these, but the network takes pipes, fences and the wheels of valves for them
SAME = {'couch': 'sofa', 'plant': 'potted plant', 'dining table': 'table', 'desk': 'table', 'television': 'tv', 'football': 'ball', 'sports ball': 'ball', 'human': 'person', 'man': 'person', 'woman': 'person', 'child': 'person', 'people': 'person',
        'cell phone': 'phone', 'mobile': 'phone', 'mug': 'cup', 'glass': 'wine glass', 'refrigerator': 'fridge', 'bag': 'handbag', 'bike': 'bicycle', 'motorbike': 'motorcycle', 'teddy': 'teddy bear', 'armchair': 'chair', 'screen': 'tv'}


def known(word):
    """the name used here for what a person calls it, or None"""
    w = ' '.join(word.lower().replace('_', ' ').split())
    for a in ('the ', 'a ', 'an ', 'my '): w = w.removeprefix(a)
    for v in (w, w.removesuffix('s'), w.removesuffix('es')):
        if v in NAMES: return None if v in NEVER else v
        if v in SAME: return SAME[v]


def _grid():
    g, k = [], []
    for t in (8, 16, 32): n = SIZE // t; y, x = np.mgrid[:n, :n]; g.append(np.stack([x, y], -1).reshape(-1, 2)); k.append(np.full((n * n, 1), t))
    return np.concatenate(g), np.concatenate(k)


class Detector:
    def __init__(s, run=None): s.run = run or session(); s.grid, s.stride = _grid()

    def see(s, jpeg, least=.4):
        """[(name, how sure, (left, top, right, bottom) as shares of the picture)], surest first"""
        im = pixels(jpeg); h, w = im.shape[:2]; k = min(SIZE / w, SIZE / h); im = smaller(im, round(h * k), round(w * k))
        a = np.full((SIZE, SIZE, 3), 114, np.float32); a[:im.shape[0], :im.shape[1]] = im[:, :, ::-1]; p = s.run(np.ascontiguousarray(a.transpose(2, 0, 1)[None]))
        sure = p[:, 4:5] * p[:, 5:]; sure[:, [NAMES.index(n) for n in NEVER]] = 0.; what, sure = sure.argmax(1), sure.max(1); ok = np.nonzero(sure > least)[0]; ok = ok[np.argsort(-sure[ok])]; mid = (p[ok, :2] + s.grid[ok]) * s.stride[ok]; half = np.exp(np.minimum(p[ok, 2:4], 10)) * s.stride[ok] / 2
        box = np.concatenate([mid - half, mid + half], 1) / k; out = []
        for i, b in zip(ok, box):
            if not any(what[i] == j and _overlap(b, c) > .45 for j, _, c in out): out.append((what[i], float(sure[i]), b))
        return [(NAMES[j], q, tuple(float(min(1, max(0, v))) for v in b / (w, h, w, h))) for j, q, b in out]


def pixels(jpeg):
    """height x width x 3. Without Pillow, as on Android, Kivy unpacks it, and nothing of that touches the screen"""
    try: from PIL import Image
    except ImportError: return kivy_pixels(jpeg)
    return np.asarray(Image.open(io.BytesIO(jpeg)).convert('RGB'))


def kivy_pixels(jpeg):
    from kivy.core.image import ImageLoader
    load = next(l for l in ImageLoader.loaders if l.can_load_memory() and 'jpg' in l.extensions()); d = load('sight.jpg', ext='jpg', rawdata=io.BytesIO(jpeg), inline=True, nocache=True)._data[0]; n = len(d.fmt); row = d.rowlength or d.width * n
    a = np.frombuffer(d.data, np.uint8)[:row * d.height].reshape(d.height, row)[:, :d.width * n].reshape(d.height, d.width, n)[:, :, :3]; return a[:, :, ::-1] if d.fmt.startswith('bgr') else a


def smaller(a, h, w):
    """to h x w, each new pixel mixed from the four around its middle"""
    y, x = ((np.arange(n) + .5) * m / n - .5 for n, m in ((h, a.shape[0]), (w, a.shape[1]))); y, x = np.clip(y, 0, a.shape[0] - 1), np.clip(x, 0, a.shape[1] - 1); i, j = np.minimum(y.astype(int), a.shape[0] - 2), np.minimum(x.astype(int), a.shape[1] - 2); fy, fx = (y - i)[:, None, None].astype(np.float32), (x - j)[None, :, None].astype(np.float32)
    a = a.astype(np.float32); t = a[i] * (1 - fy) + a[i + 1] * fy; return t[:, j] * (1 - fx) + t[:, j + 1] * fx


def _overlap(a, b): i = np.maximum(0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod(); return i / ((a[2:] - a[:2]).prod() + (b[2:] - b[:2]).prod() - i + 1e-9)


def session(path=HERE / 'sight.onnx'):
    """a function from the picture, 1 x 3 x 416 x 416, to 3549 x 85 numbers"""
    try: import onnxruntime
    except ImportError: return java_session(path)
    o = onnxruntime.SessionOptions(); o.intra_op_num_threads = 2; r = onnxruntime.InferenceSession(str(path), o, providers=['CPUExecutionProvider']); return lambda a: r.run(None, {'images': a})[0][0]


def java_session(path):
    """the same through ONNX Runtime's Java classes, which is how it comes on Android"""
    from jnius import autoclass, cast
    Env, Tensor, Order, Bytes, Map, Long = (autoclass(c) for c in ('ai.onnxruntime.OrtEnvironment', 'ai.onnxruntime.OnnxTensor', 'java.nio.ByteOrder', 'java.nio.ByteBuffer', 'java.util.HashMap', 'java.lang.Long'))
    Options = autoclass('ai.onnxruntime.OrtSession$SessionOptions'); env = Env.getEnvironment(); o = Options(); o.setIntraOpNumThreads(2); r = env.createSession(str(path), o)
    def run(a):
        b = Bytes.allocateDirect(a.nbytes); b.order(Order.nativeOrder()); b.put(a.astype(np.float32).tobytes()); b.rewind(); t = Tensor.createTensor(env, b.asFloatBuffer(), list(a.shape)); m = Map(); m.put('images', t); out = r.run(m)
        try: q = cast('ai.onnxruntime.OnnxTensor', out.get(0)).getByteBuffer(); n = q.remaining(); raw = bytearray(n); q.get(raw); return np.frombuffer(bytes(raw), np.float32).reshape(-1, 85)
        finally: out.close(); t.close()
    return run


# where things are. u and v are shares of the picture, from its left and top
def ray(u, v, aspect=4 / 3): k = math.tan(FOVY / 2); return np.array([1., (1 - 2 * u) * k * aspect, (1 - 2 * v) * k])


def floor_at(u, v, roll, pitch, height, most=3.):
    """the place on level floor seen at u, v: (forward, left) from the robot, or None if that is above the horizon or too far to tell"""
    R = leaned(roll, pitch); d = R @ ray(u, v); o = R @ CAMERA + [0, 0, height]
    if d[2] > -.02: return None
    p = o + d * (-o[2] / d[2]); return (float(p[0]), float(p[1])) if math.hypot(p[0], p[1]) < most else None


def shares(p, roll, pitch, height, aspect=4 / 3):
    """level points, as places.points gives them, to u, v and distance in the camera picture"""
    q = (p - [0, 0, height]) @ leaned(roll, pitch) - CAMERA; k = math.tan(FOVY / 2); z = np.maximum(q[:, 0], 1e-3); return (1 - q[:, 1] / z / k / aspect) / 2, (1 - q[:, 2] / z / k) / 2, q[:, 0]


def spot(u, v, p, roll, pitch, height):
    """what is at one point of the picture: (forward, left, up, how it is known), as place() says it. The nearest thing there counts, so a thin post does before the wall behind it"""
    if p is not None and len(p):
        a, b, z = shares(p, roll, pitch, height); off = np.hypot((a - u) * 4 / 3, b - v); seen = z > .05
        for wide in (.02, .04):
            q = p[seen & (off < wide)]
            if len(q) > 2: d = np.hypot(q[:, 0], q[:, 1]); x, y, up = np.median(q[d < np.percentile(d, 20) + .05], 0); return float(x), float(y), max(0., float(up)), 'depth'
    if at := floor_at(u, v, roll, pitch, height): return *at, 0., 'floor'
    d = leaned(roll, pitch) @ ray(u, v); a = math.atan2(d[1], d[0]); return math.cos(a), math.sin(a), 0., 'direction'


def enlarged(jpeg, u, v, share=1 / 3):
    """that part of the picture as a data address for a language model, large enough to read"""
    a = pixels(jpeg); h, w = a.shape[:2]; m, n = round(h * share), round(w * share); i, j = (int(min(max(0, c * k - s / 2), k - s)) for c, k, s in ((v, h, m), (u, w, n))); a = a[i:i + m, j:j + n]; k = max(1, round(480 / m)); y, x = (np.minimum(np.arange(s * k) / k, s - 1.001) for s in (m, n)); r, c = y.astype(int), x.astype(int); f, g = (y - r)[:, None, None], (x - c)[None, :, None]
    a = a.astype(np.float32); b = ((a[r][:, c] * (1 - g) + a[r][:, np.minimum(c + 1, n - 1)] * g) * (1 - f) + (a[np.minimum(r + 1, m - 1)][:, c] * (1 - g) + a[np.minimum(r + 1, m - 1)][:, np.minimum(c + 1, n - 1)] * g) * f).round().astype(np.uint8)
    try: from PIL import Image; f = io.BytesIO(); Image.fromarray(b).save(f, 'JPEG', quality=88); return 'data:image/jpeg;base64,' + base64.b64encode(f.getvalue()).decode()
    except ImportError: pass
    chunk = lambda t, d: struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d)); png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', b.shape[1], b.shape[0], 8, 2, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(np.concatenate([np.zeros((len(b), 1), np.uint8), b.reshape(len(b), -1)], 1).tobytes(), 6)) + chunk(b'IEND', b'')          # Android has no Pillow, and a PNG needs none
    return 'data:image/png;base64,' + base64.b64encode(png).decode()


def place(box, p, roll, pitch, height):
    """(forward, left, how it is known) of a thing in the picture: 'depth', 'floor', or 'direction' when only that is certain"""
    l, t, r, b = box; w, h = r - l, b - t
    if p is not None and len(p):
        u, v, z = shares(p, roll, pitch, height); inside = (abs(u - (l + r) / 2) < .3 * w) & (abs(v - (t + b) / 2) < .35 * h) & (z > .05) & (p[:, 2] > .02)
        if inside.sum() >= 6: q = p[inside]; d = np.hypot(q[:, 0], q[:, 1]); near = d < np.percentile(d, 25) + .10; x, y = np.median(q[near, :2], 0); return float(x), float(y), 'depth'
    if b < .985 and (at := floor_at((l + r) / 2, b, roll, pitch, height)): return *at, 'floor'
    d = leaned(roll, pitch) @ ray((l + r) / 2, (t + b) / 2); a = math.atan2(d[1], d[0]); return math.cos(a), math.sin(a), 'direction'
