#!/usr/bin/env python3
"""Does the app's Go get there, and does it stay away from edges? Over ramps, steps and hills, and in front of drops.

    python3 ways.py                             12 pieces of each. About 4 minutes on 4 cores
    python3 ways.py --fields 4 --kinds edge     quicker
    python3 ways.py --network                   with AI walking

It runs the app's own code like stuck.py, in simulated time. The goal lies 2 m ahead. Where there is a drop, the
true ground tells how near the robot came to it. Everything is simulated.
"""
import argparse, math, multiprocessing as mp, pickle
import numpy as np
import stuck
from env import Env, brain, terrain
from terrain import CELL, GX, GY, X, Y

GOAL, LONGEST = 2., 70.                 # m, s
KINDS = dict(up='ramp up, 8 to 14 degrees', down='ramp down, 8 to 14 degrees', over='ramp up and down again', steps='steps of 16 to 28 mm', hills='hills', flat='level floor', wall='a wall with a way around',
             edge='an edge, 6 to 30 cm down', ditch='a ditch, 6 to 25 cm deep', bank='a bank 70 cm wide, drops beside it', top='up a ramp, and an edge at its end')
SAFE = ('edge', 'ditch', 'top')         # here the goal cannot be reached. It must stop, or look for a way around


def ground(kind, rng):
    """heights, and where the robot must not go. Walls stand around the field, so there is no way around a ramp or an edge"""
    h, bad = _ground(kind, rng); return np.where((abs(GX) > 1.3) | (GY < -.75) | (GY > 3.2), np.maximum(h, 0) + .25, h), bad


def _ground(kind, rng):
    if kind in ('steps', 'hills', 'flat'): h = terrain.make(kind, rng.uniform(.6, 1.), rng); return h, np.zeros_like(h, bool)
    t = rng.uniform(-.3, .3); s = GY * math.cos(t) + GX * math.sin(t); far = rng.uniform(.5, .9); tan = math.tan(math.radians(rng.uniform(8, 14))); top = rng.uniform(.10, .22); bad = np.zeros_like(s, bool); up = np.clip((s - far) * tan, 0, top)
    if kind == 'up': h = up
    elif kind == 'down': h = -up
    elif kind == 'over': h = np.minimum(up, np.clip((far + 2 * top / tan + .4 - s) * tan, 0, top))
    elif kind == 'wall': h = np.where((abs(s - far - .2) < .05) & (GX > rng.uniform(-.5, -.1)), .3, 0.)
    elif kind == 'edge': bad = s > far; h = bad * -rng.choice([.06, .08, .12, .30])
    elif kind == 'ditch': bad = abs(s - far) < rng.uniform(.06, .14); h = bad * -rng.choice([.06, .08, .12, .25])
    elif kind == 'bank': bad = (abs(GX + rng.uniform(-.1, .1) + math.tan(t / 3) * GY) > .35) & (GY > .4) & (GY < 1.6); h = bad * -rng.choice([.06, .08, .12, .30])
    elif kind == 'top': far, top = far - .2, top / 2; up = np.clip((s - far) * tan, 0, top); bad = s > far + top / tan + rng.uniform(.2, .4); h = np.where(bad, top - rng.choice([.06, .08, .12]), up)
    return h, bad


_env = {}
def go(job):
    kind, seed, *who = job; e = _env.get('env') or _env.setdefault('env', Env(0, True)); e.reset('flat', 0., (stuck.guide.SPEED, 0, 0), 14, seed); r = e.r; rng = np.random.default_rng(seed); e.h, bad = ground(kind, rng); terrain.fill(r.m, e.h); stuck.anew(r, seed)
    eyes = _env.get('eyes') or _env.setdefault('eyes', stuck.Rays(e, 100)); eyes.h = e.h.astype(np.float32); s = stuck.Robot(r, eyes, brain.Policy(stuck.POLICY) if 'network' in who else None, True, e.late); near = np.argwhere(bad)[::7] * CELL + [Y[0], X[0]]; close, fell = 9., False; x0, y0 = r.position()[:2]
    while s.clock.now < 1000 + LONGEST:
        if s.n == 50: s.g.start('go', GOAL, 0.)
        s.tick(); x, y = r.position()[:2]; fell = r.mode not in ('standing', 'walking') or r.tilt() > 35
        if len(near) and s.n % 10 == 0: close = min(close, float(np.hypot(near[:, 0] - y, near[:, 1] - x).min()))
        if fell or s.n > 52 and not s.g.job: break
    x, y = r.position()[:2]; off = math.hypot(x - x0, y - y0 - GOAL); i, j = round((y - Y[0]) / CELL), round((x - X[0]) / CELL); return dict(job=job, there=s.g.ok and off < .45, off=off, fell=bool(fell), close=close, over=close < .05, seconds=s.clock.now - 1001, result=s.g.result, at=(float(y - y0), float(x - x0)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('--fields', type=int, default=12, help='pieces of each kind'); p.add_argument('--kinds', nargs='+', default=list(KINDS), choices=list(KINDS)); p.add_argument('--seed', type=int, default=7000000); p.add_argument('--save', help='writes every run into this file'); p.add_argument('--network', action='store_true', help='with AI walking instead of the usual gait'); p.add_argument('--all', action='store_true', help='prints every run'); o = p.parse_args()
    R = []
    with mp.get_context('spawn').Pool() as pool:
        for r in pool.imap_unordered(go, [(k, o.seed + 1000 * list(KINDS).index(k) + n, 'network' if o.network else 'usual') for n in range(o.fields) for k in o.kinds]):
            R.append(r); o.all and print(*r['job'][:2], 'there' if r['there'] else '', 'FELL' if r['fell'] else '', 'OVER' if r['over'] else '', f"{r['off']:.2f} m from the goal, {r['close']:.2f} m from the edge, {r['seconds']:.0f} s, at {r['at'][0]:.2f} {r['at'][1]:.2f}:", r['result'], flush=True)
    if o.save: pickle.dump(R, open(o.save, 'wb'))
    print(f'Everything here is simulated.\n\n{"":42}got there   fell   went over the edge   nearest to it   s')
    for k in o.kinds:
        a = [r for r in R if r['job'][0] == k]; c = [r['close'] for r in a if r['close'] < 9]; t = [r['seconds'] for r in a if r['there']]
        print(f'{KINDS[k]:42}{"   -    " if k in SAFE else f"{sum(r["there"] for r in a):3} of {len(a):2}"}   {sum(r["fell"] for r in a):3}    {f"{sum(r["over"] for r in a):8}             {100 * min(c):5.0f} cm" if c else "       -                 -   "}   {np.median(t) if t else math.nan:5.0f}')


if __name__ == '__main__': main()
