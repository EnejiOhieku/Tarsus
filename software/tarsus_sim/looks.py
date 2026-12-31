"""Pictures for the surfaces in worlds.py, all drawn here: wood, bricks, tiles, cloth, grass, gravel, soil, concrete, rust, signs and
dials. Each is an array of height x width x 3, and those for floors and walls repeat without a seam. Nothing is copied from anywhere."""
import functools, math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

N = 512


def cloud(rng, n=N, rough=4, first=4, wide=1, keep=.55):
    """soft noise from -1 to 1 that repeats: rough layers, the first with that many spots across. wide stretches it along x"""
    out, k, total = np.zeros((n, n)), 1., 0.
    for i in range(rough):
        c = first * 2 ** i; g = rng.uniform(-1, 1, (c, max(1, round(c / wide)))); v, u = np.arange(n) * c / n, np.arange(n) * g.shape[1] / n; a, b = v.astype(int), u.astype(int); s, t = v - a, u - b; s, t = s * s * (3 - 2 * s), t * t * (3 - 2 * t); r = lambda p, q: g[np.ix_(p % c, q % g.shape[1])]
        out += k * ((r(a, b) * (1 - t) + r(a, b + 1) * t) * (1 - s)[:, None] + (r(a + 1, b) * (1 - t) + r(a + 1, b + 1) * t) * s[:, None]); total += k; k *= keep
    return out / total
def tint(color, light): return np.clip(np.array(color)[None, None] * light[..., None] * 255, 0, 255).astype(np.uint8)
def fine(rng, k=1.): return rng.normal(0, k, (N, N))


def planks(rng, color, n=8, long=2):
    """boards along x, each with its own tone and grain"""
    light = np.ones((N, N)); h = N // n; grain = cloud(rng, rough=5, first=16, wide=14); wave = cloud(rng, first=3, wide=4)
    for i in range(n):
        off = int(rng.integers(N))
        for j in range(long): x = (np.arange(N // long) + off + j * N // long) % N; roll = int(rng.integers(N)); light[np.ix_(np.arange(i * h, i * h + h), x)] = rng.uniform(.86, 1.1) + .13 * np.sin(9 * np.roll(wave, roll, 1) + 3 * np.roll(grain, roll, 0))[i * h:i * h + h][:, x] * .6; light[i * h:i * h + h, (off + j * N // long) % N] *= .6
        light[i * h] *= .55; light[i * h + 1] *= .8
    return tint(color, light + .10 * grain)
def wood(rng, color): g = cloud(rng, rough=5, first=8, wide=10); return tint(color, 1 + .16 * np.sin(12 * cloud(rng, first=2, wide=5) + 2 * g) * .5 + .14 * g)
def bricks(rng, color, mortar=(.72, .70, .66), rows=8, across=4):
    a = np.array(tint(mortar, 1 + .06 * cloud(rng, first=32))); h, w = N // rows, N // across; spots = 1 + .10 * cloud(rng, first=16) + .04 * fine(rng)
    for i in range(rows):
        for j in range(across): x = (np.arange(w - 6) + j * w + (i % 2) * w // 2 + 3) % N; y = np.arange(i * h + 3, i * h + h - 3); a[np.ix_(y, x)] = tint(np.array(color) * rng.uniform(.78, 1.14) * rng.uniform(.95, 1.05, 3), spots[np.ix_(y, x)])
    return a
def tiles(rng, color, other=None, n=4, gap=(.62, .62, .60)):
    a = np.array(tint(gap, np.ones((N, N)))); h = N // n; shine = 1 + .04 * cloud(rng, first=3)
    for i in range(n):
        for j in range(n): c = np.array(other if other is not None and (i + j) % 2 else color) * rng.uniform(.96, 1.03); y, x = slice(i * h + 2, i * h + h - 2), slice(j * h + 2, j * h + h - 2); a[y, x] = tint(c, shine[y, x])
    return a
def cloth(rng, color): y, x = np.mgrid[:N, :N]; return tint(color, 1 + .05 * np.sin(x * math.pi / 2) * np.sin(y * math.pi / 2) + .07 * cloud(rng, first=6) + .05 * fine(rng))
def rug(rng):
    """a border, diamonds and fringes; it does not repeat"""
    im = Image.new('RGB', (680, 480), (122, 30, 34)); d = ImageDraw.Draw(im)
    for k, c in ((14, (214, 184, 132)), (22, (38, 52, 84)), (52, (214, 184, 132)), (58, (134, 36, 38))): d.rectangle((k, k, 679 - k, 479 - k), fill=c)
    for x in range(40, 660, 24): [d.polygon([(x, y - 9), (x + 9, y), (x, y + 9), (x - 9, y)], fill=(208, 120, 60)) for y in (37, 443)]
    for y in range(64, 440, 24): [d.polygon([(x, y - 9), (x + 9, y), (x, y + 9), (x - 9, y)], fill=(208, 120, 60)) for x in (37, 643)]
    for i in range(3):
        for j in range(2):
            x, y = 160 + 180 * i, 155 + 170 * j
            for r, c in ((76, (38, 52, 84)), (62, (214, 184, 132)), (52, (134, 36, 38)), (32, (208, 120, 60)), (16, (38, 52, 84))): d.polygon([(x, y - r), (x + r, y), (x, y + r), (x - r, y)], fill=c)
    a = np.asarray(im).astype(float); return np.clip(a * (1 + .06 * rng.normal(0, 1, a.shape[:2])[..., None]), 0, 255).astype(np.uint8)
def grass(rng, color=(.30, .47, .17)):
    light = 1 + .22 * cloud(rng, first=4) + .16 * cloud(rng, first=64, wide=.4, rough=2); a = tint(color, light); im = Image.fromarray(a); d = ImageDraw.Draw(im)
    for _ in range(5200): x, y, k = rng.integers(N), rng.integers(N), rng.uniform(.6, 1.6); d.line((x, y, x + rng.integers(-4, 5), y - rng.integers(4, 11)), fill=tuple(int(min(255, 255 * c * k)) for c in np.array(color) * (1.15, 1, .8)))
    return np.asarray(im)
def pebbles(rng, color, n=1700, big=9, even=.25):
    im = Image.fromarray(tint(np.array(color) * (1 - 1.4 * even), 1 + .12 * cloud(rng, first=16))); d = ImageDraw.Draw(im)
    for _ in range(n):
        x, y, r, q, k = rng.integers(N), rng.integers(N), rng.uniform(2, big), rng.uniform(.6, 1), rng.uniform(1 - even, 1 + even); c = tuple(int(np.clip(255 * v * k, 0, 255)) for v in np.array(color) * rng.uniform(.94, 1.06, 3))
        for u in (0, -N, N):
            for v in (0, -N, N):
                if -big < x + u < N + big and -big < y + v < N + big: d.ellipse((x + u - r, y + v - r * q + 1.4, x + u + r, y + v + r * q + 1.4), fill=tuple(int(v_ * .68) for v_ in c)); d.ellipse((x + u - r, y + v - r * q, x + u + r, y + v + r * q), fill=c)
    return np.asarray(im)
def soil(rng, color=(.46, .33, .22)): a = tint(color, 1 + .24 * cloud(rng, first=4, rough=6) + .10 * fine(rng)); p = pebbles(rng, np.array(color) * 1.25, 160, 5); m = rng.random((N, N)) < .0; a[m] = p[m]; d = ImageDraw.Draw(im := Image.fromarray(a)); [d.ellipse((x, y, x + r, y + r * .8), fill=tuple(int(255 * v * k) for v in (.58, .47, .36))) for x, y, r, k in zip(rng.integers(0, N - 8, 260), rng.integers(0, N - 8, 260), rng.uniform(2, 7, 260), rng.uniform(.6, 1.2, 260))]; return np.asarray(im)
def concrete(rng, color=(.60, .60, .59)):
    a = Image.fromarray(tint(color, 1 + .09 * cloud(rng, first=3, rough=6) + .035 * fine(rng))); d = ImageDraw.Draw(a)
    for _ in range(3):
        x, y, t = *rng.integers(60, N - 60, 2), rng.uniform(0, 6.3)
        for _ in range(26): t += rng.normal(0, .45); u, v = x + 7 * math.cos(t), y + 7 * math.sin(t); d.line((x, y, u, v), fill=tuple(int(255 * c * .62) for c in color)); x, y = u, v
    d.line((0, 0, N, 0), fill=(105, 105, 103), width=3); d.line((0, 0, 0, N), fill=(105, 105, 103), width=3); return np.asarray(a)
def rust(rng, color=(.44, .39, .35)):
    m = np.clip(3 * (cloud(rng, first=4, rough=6) - .05), 0, 1)[..., None]; return (tint(color, 1 + .12 * cloud(rng, first=8, rough=5) + .03 * fine(rng)) * (1 - m) + tint((.46, .28, .17), 1 + .3 * cloud(rng, first=16)) * m).astype(np.uint8)
def ribs(rng, color, n=16): y, x = np.mgrid[:N, :N]; return tint(color, .88 + .16 * np.sin(2 * math.pi * n * x / N) + .04 * cloud(rng, first=4))
def plaster(rng, color): return tint(color, 1 + .025 * cloud(rng, first=8, rough=5) + .012 * fine(rng))
def leaves(rng, color=(.20, .40, .14)):
    im = Image.fromarray(tint(np.array(color) * .6, 1 + .2 * cloud(rng, first=16))); d = ImageDraw.Draw(im)
    for _ in range(3200): x, y, r, k = *rng.integers(-8, N, 2), rng.uniform(5, 13), rng.uniform(.7, 1.7); d.ellipse((x, y, x + r, y + r * rng.uniform(.5, 1)), fill=tuple(int(min(255, 255 * c * k)) for c in color))
    return np.asarray(im)
def stripes(a=(.95, .76, .10), b=(.10, .10, .11), n=6): y, x = np.mgrid[:128, :N]; m = ((x + y) * n // N % 2)[..., None]; return (255 * np.where(m, a, b)).astype(np.uint8)


# what can be read
@functools.lru_cache(None)
def font(size): return ImageFont.load_default(size)
def sign(text, back=(.95, .76, .10), ink=(.08, .08, .09), shape=(2, 1), edge=True, size=None):
    """text on a plate, as large as fits. shape: width and height in parts"""
    h = 160; w = round(h * shape[0] / shape[1]); im = Image.new('RGB', (w, h), tuple(int(255 * c) for c in back)); d = ImageDraw.Draw(im); i = tuple(int(255 * c) for c in ink)
    if edge: d.rounded_rectangle((5, 5, w - 6, h - 6), 12, outline=i, width=4)
    s = size or 120
    while s > 10 and ((b := d.multiline_textbbox((0, 0), text, font=font(s), align='center'))[2] > w - 34 or b[3] > h - 26): s -= 3
    b = d.multiline_textbbox((0, 0), text, font=font(s), align='center'); d.multiline_text(((w - b[2] - b[0]) / 2, (h - b[3] - b[1]) / 2), text, fill=i, font=font(s), align='center'); return np.asarray(im)
def warning(mark='!'):
    im = Image.new('RGB', (200, 200), (236, 188, 28)); d = ImageDraw.Draw(im); d.polygon([(100, 22), (182, 168), (18, 168)], fill=(16, 16, 18)); d.polygon([(100, 46), (162, 156), (38, 156)], fill=(236, 188, 28)); b = d.textbbox((0, 0), mark, font=font(84)); d.text((100 - (b[0] + b[2]) / 2, 112 - (b[1] + b[3]) / 2), mark, fill=(16, 16, 18), font=font(84)); return np.asarray(im)
def dial(value, most=10, unit='bar', red=8):
    """a pressure gauge. The needle turns clockwise from lower left to lower right"""
    im = Image.new('RGB', (320, 320), (240, 240, 236)); d = ImageDraw.Draw(im); at = lambda v, r: (160 + r * math.cos(math.radians(135 + 270 * v / most)), 160 + r * math.sin(math.radians(135 + 270 * v / most))); d.ellipse((4, 4, 316, 316), outline=(60, 62, 66), width=12); d.arc((34, 34, 286, 286), 135 + 270 * red / most, 405, fill=(200, 40, 36), width=16)
    for v in range(most + 1):
        d.line((*at(v, 126), *at(v, 104)), fill=(20, 20, 22), width=5)
        if v % 2 == 0: b = d.textbbox((0, 0), str(v), font=font(34)); x, y = at(v, 80); d.text((x - (b[0] + b[2]) / 2, y - (b[1] + b[3]) / 2), str(v), fill=(20, 20, 22), font=font(34))
    b = d.textbbox((0, 0), unit, font=font(30)); d.text((160 - b[2] / 2, 222), unit, fill=(20, 20, 22), font=font(30)); d.line((*at(value + most * .67, 26), *at(value, 100)), fill=(190, 30, 28), width=9); d.ellipse((146, 146, 174, 174), fill=(30, 30, 34)); return np.asarray(im)
def clock(hour, minute):
    im = Image.new('RGB', (256, 256), (246, 244, 236)); d = ImageDraw.Draw(im); d.ellipse((3, 3, 253, 253), outline=(40, 40, 44), width=10); at = lambda t, r: (128 + r * math.sin(2 * math.pi * t), 128 - r * math.cos(2 * math.pi * t))
    for k in range(12): d.line((*at(k / 12, 108), *at(k / 12, 92 if k % 3 else 80)), fill=(40, 40, 44), width=5)
    d.line((128, 128, *at((hour % 12 + minute / 60) / 12, 58)), fill=(20, 20, 22), width=10); d.line((128, 128, *at(minute / 60, 88)), fill=(20, 20, 22), width=6); return np.asarray(im)
def view(rng, kind='hills'):
    """a landscape, for a window, a painting or a screen"""
    w, h = 384, 240; y = np.linspace(0, 1, h)[:, None, None]; top, low = ((.35, .58, .88), (.80, .89, .96)) if kind != 'dusk' else ((.24, .20, .42), (.96, .58, .34)); a = np.tile(np.array(top) * (1 - y) + np.array(low) * y, (1, w, 1)); x = np.arange(w)
    for k, (base, c) in enumerate(((.50, (.44, .55, .66)), (.62, (.30, .46, .36)), (.78, (.22, .38, .18)))): edge = base + .07 * np.sin(x / (62 - 14 * k) + 2 * k + rng.uniform(0, 6)) + .03 * np.sin(x / 17 + k); m = np.arange(h)[:, None] / h > edge[None]; a[m] = np.array(c) * (.55 if kind == 'dusk' else 1)
    im = Image.fromarray((255 * a).astype(np.uint8)); d = ImageDraw.Draw(im); d.ellipse((280, 34, 316, 70), fill=(255, 236, 170)); return np.asarray(im)
def carton(rng, color=(.72, .55, .36)):
    im = Image.fromarray(tint(color, 1 + .05 * cloud(rng, first=8) + .03 * fine(rng))[:256, :256]); d = ImageDraw.Draw(im); d.rectangle((108, 0, 148, 256), fill=(204, 180, 134)); d.rectangle((150, 150, 240, 226), fill=(240, 238, 230)); [d.line((158 + 5 * i, 190, 158 + 5 * i, 218), fill=(20, 20, 20), width=int(rng.integers(1, 4))) for i in range(15)]; d.rectangle((158, 160, 214, 172), fill=(60, 60, 60)); return np.asarray(im)
