"""The logo, unfolding its legs and walking. The app shows it while it starts.

    python3 splash.py        writes splash.json, the same animation as a Lottie file, which Android plays while Python loads
"""
import json, math, pathlib

AMBER, SHELL, DEEP, WHITE = (1, .478, .102), (.216, .278, .310), (.129, .169, .192), (1, 1, 1)
# the logo on a 256 x 256 field, seen from the middle, y up. Same shape as icon.png
LEGS = ((60, 101), (0, 97), (-60, 101), (120, 101), (180, 97), (240, 101))          # degrees, length
BODY = ((-23, 48), (23, 48), (42, 0), (23, -48), (-23, -48), (-42, 0)); HEAD = ((-14, 41), (14, 41), (14, 27), (-14, 27))
LINE, FOOT = 11, 11             # leg width, foot radius
UNFOLD, WALK, FOLD = 0.9, 1.4, 0.5; LENGTH = UNFOLD + WALK + FOLD                   # s. It ends as it began, so it can repeat


def _ease(k): k = min(1, max(0, k)); return 1 - (1 - k) ** 3


def legs(t):
    """(x, y, radius) of the six feet, t seconds after the start. The two tripods take turns, as in the robot's own gait"""
    out = []
    for i, (angle, length) in enumerate(LEGS):
        second = i in (0, 2, 4); k = _ease((t - (.3 if second else 0)) / (UNFOLD - .3)) * (1 - _ease((t - UNFOLD - WALK) / FOLD))
        w = (t - UNFOLD) / WALK * 2; swing, lift = 0, 0
        if 0 < w < 2: p = 2 * math.pi * w; fade = min(1, 4 * w, 4 * (2 - w)); side = 1 if second else -1; swing = side * 9 * math.sin(p) * fade; lift = max(0, side * math.cos(p)) * fade
        a = math.radians(angle + swing * (-1 if i > 2 else 1)); r = length * k; out.append((r * math.cos(a), r * math.sin(a), FOOT * min(1, 2 * k) * (1 - .3 * lift)))
    return out


def lottie(fps=30, step=2):
    """drawn frame by frame, so that nothing here has to be written twice"""
    n = round(LENGTH * fps); frames = list(range(0, n, step)) + [n]; poses = [legs(f / fps) for f in frames]; still = lambda v: {'a': 0, 'k': v}; r = lambda *v: [round(x, 1) for x in v]
    def moving(v): return {'a': 1, 'k': [{'t': f, 's': a, 'e': b, 'i': {'x': 1, 'y': 1}, 'o': {'x': 0, 'y': 0}} for f, a, b in zip(frames, v, v[1:])] + [{'t': n, 's': v[-1]}]}       # e: older players need the end value too
    def path(pts, closed): return {'c': closed, 'v': [r(x, -y) for x, y in pts], 'i': [[0, 0]] * len(pts), 'o': [[0, 0]] * len(pts)}
    def group(name, *shapes): return {'ty': 'gr', 'nm': name, 'it': [*shapes, {'ty': 'tr', 'p': still([0, 0]), 'a': still([0, 0]), 's': still([100, 100]), 'r': still(0), 'o': still(100)}]}
    fill = lambda c: {'ty': 'fl', 'c': still([*c, 1]), 'o': still(100), 'r': 1}
    shapes = [group('head', {'ty': 'sh', 'ks': still(path(HEAD, True))}, fill(SHELL)), group('body', {'ty': 'sh', 'ks': still(path(BODY, True))}, fill(AMBER))]       # first is on top
    for i in range(6):
        shapes.append(group(f'foot {i + 1}', {'ty': 'el', 'p': moving([r(p[i][0], -p[i][1]) for p in poses]), 's': moving([r(2 * p[i][2], 2 * p[i][2]) for p in poses])}, fill(WHITE)))
    for i in range(6):
        shapes.append(group(f'leg {i + 1}', {'ty': 'sh', 'ks': moving([[path(((0, 0), p[i][:2]), False)] for p in poses])}, {'ty': 'st', 'c': still([*AMBER, 1]), 'o': still(100), 'w': still(LINE), 'lc': 2, 'lj': 2}))
    layer = {'ddd': 0, 'ind': 1, 'ty': 4, 'nm': 'Tarsus', 'sr': 1, 'ip': 0, 'op': n, 'st': 0, 'bm': 0, 'ao': 0, 'shapes': shapes, 'ks': {'o': still(100), 'r': still(0), 'p': still([256, 256, 0]), 'a': still([0, 0, 0]), 's': still([160, 160, 100])}}
    return {'v': '5.7.4', 'fr': fps, 'ip': 0, 'op': n, 'w': 512, 'h': 512, 'nm': 'Tarsus Lair', 'ddd': 0, 'assets': [], 'layers': [layer]}


if __name__ == '__main__': pathlib.Path(__file__).with_name('splash.json').write_text(json.dumps(lottie(), separators=(',', ':')) + '\n')
