#!/usr/bin/env python3
"""Compares walkers on ground none of them has seen: the usual gait, the best fixed settings, and the network.

    python3 evaluate.py                       the policy in tarsus_walk, 1 ms physics
    python3 evaluate.py --policy runs/walk/policy.npz --fields 10
    python3 evaluate.py --find-fixed          looks for the best fixed settings first (a few minutes)

All of them get the same fields, commands and disturbances. Everything is simulated.
"""
import argparse, json, multiprocessing as mp, os, pathlib
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np
from env import HERE, Env, brain, terrain

POLICY = HERE.parent / 'tarsus_ros/src/tarsus_walk/scripts/policy.npz'; FIXED = HERE / 'fixed.json'
KEYS = ('way', 'tilt', 'shake', 'load', 'touch', 'fell', 'reward'); _env = {}


def trial(job):
    """who: 'usual', a list (fixed answer + gait) or a file. 14 s straight ahead at 0.09 m/s. Way: share of the asked distance"""
    who, kind, level, seed, coarse = job; env = _env.setdefault(coarse, None) or _env.__setitem__(coarse, Env(0, coarse)) or _env[coarse]; x = env.reset(kind, level, (.09, 0, 0), 14, seed); net = brain.Policy(who) if isinstance(who, str) and who != 'usual' else None
    x0, y0 = env.r.position()[:2]; rows, over, fell = [], False, False
    while not (over or fell):
        if who == 'usual': x, r, fell, over = env.step(fields=dict(vx=.09, vy=0, wz=0))
        else: a, g = net(x) if net else (who[:-1], int(who[-1])); x, r, fell, over = env.step(a, g)
        i = env.info; rows.append((i['tilt'], i['shake'], i['load'], i['touch'], r))
    m = np.mean(rows, 0); return (env.r.position()[1] - y0) / (.09 * env.left * .2), m[0], m[1], m[2], m[3], fell, sum(z[4] for z in rows) / env.left, abs(np.degrees(env.r.heading()))


def table(names, res, group):
    for g in group: print(f'{g:9}', '   '.join(f'{100 * np.mean([r[0] for r, j in res[n] if g in ("all", j[1])]):4.0f} % {np.mean([r[1] for r, j in res[n] if g in ("all", j[1])]):4.1f}° {np.mean([r[2] for r, j in res[n] if g in ("all", j[1])]):.2f} {100 * np.mean([r[5] for r, j in res[n] if g in ("all", j[1])]):3.0f} %' for n in names))


def main():
    p = argparse.ArgumentParser(); p.add_argument('--policy', default=str(POLICY)); p.add_argument('--fields', type=int, default=8, help='of each kind and level'); p.add_argument('--levels', type=float, nargs='+', default=[.6, .9, 1.1]); p.add_argument('--seed', type=int, default=900_000, help='of the first field. Training uses its own, and 500000 and 700000 to choose'); p.add_argument('--coarse', action='store_true', help='the faster physics used in training'); p.add_argument('--find-fixed', action='store_true'); o = p.parse_args()
    with mp.get_context('spawn').Pool() as pool:
        if o.find_fixed:
            rng = np.random.default_rng(5); C = [[0] * 8 + [0]] + [[*rng.uniform([0, 0, -1, 0, 0, -1, -1, -1], [1, 0, 1, 0, 0, 1, 1, 1]).round(3).tolist(), int(rng.choice(3, p=[.6, .25, .15]))] for _ in range(80)]
            for fields in (2, 8):
                J = [(c, k, l, 700_000 + 10 * i + n, True) for c in C for i, k in enumerate(terrain.KINDS) for l in (.9,) for n in range(fields)]; R = np.array(pool.map(trial, J, 4))[:, 6].reshape(len(C), -1).mean(1); order = np.argsort(-R); C = [C[i] for i in order[:10]]
            FIXED.write_text(json.dumps(C[0]) + '\n'); print('best fixed settings:', brain.settings(C[0][:-1], C[0][-1], (.09, 0, 0)), 'reward', R.max().round(3))
        who = {'usual gait': 'usual', 'best fixed': json.loads(FIXED.read_text()) if FIXED.exists() else [0] * 9, 'network': o.policy}; res = {}
        if not pathlib.Path(o.policy).exists(): del who['network']
        for n, w in who.items(): J = [(w, k, l, o.seed + 1000 * i + 100 * a + f, o.coarse) for i, k in enumerate(terrain.KINDS) for a, l in enumerate(o.levels) for f in range(o.fields)]; res[n] = list(zip(pool.map(trial, J, 2), J))
    print('\nshare of the way, mean tilt, shaking in rad/s, fell'); print(' ' * 9, '   '.join(f'{n:22}' for n in who)); table(who, res, (*terrain.KINDS, 'all'))
    a = {n: np.array([r for r, _ in v], float) for n, v in res.items()}
    for n in who: print(f'{n:11} wrong speed (too slow or too fast) by {100 * np.mean(abs(a[n][:, 0] - 1)):.0f} % on average, turned {a[n][:, 7].mean():.0f}° off course')
    for n in who: print(f'{n:11}', ' '.join(f'{k} {v:.3f}' for k, v in zip(KEYS, a[n].mean(0))), f'| stuck (under half the way) {100 * np.mean(a[n][:, 0] < .5):.0f} %')
    if 'network' in a:
        for n in who:
            if n != 'network': d = a['network'][:, 0] - a[n][:, 0]; print(f'network against {n}: {100 * d.mean():+.1f} ± {100 * 1.96 * d.std() / len(d) ** .5:.1f} points of the way (95 %), further on {100 * np.mean(d > 0):.0f} % of {len(d)} fields')


if __name__ == '__main__': main()
