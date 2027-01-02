#!/usr/bin/env python3
"""Teaches the network to walk on rough ground, by trial and error (reinforcement learning, PPO). Runs on a plain CPU.

    python3 train.py --minutes 60                  writes runs/walk/: policy.npz (best so far), last.pt, log.csv
    python3 train.py --minutes 60 --resume         goes on from last.pt
    python3 train.py --minutes 600 --resume --sizes 256 128      the same, with a larger network that first answers as the old one did

Ground on which the robot does badly comes up more often.
"""
import argparse, csv, json, math, multiprocessing as mp, os, pathlib, time
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np
from env import EASY, EXTRA, Env, brain, terrain

HERE = pathlib.Path(__file__).resolve().parent
GAMMA, LAMBDA, CLIP, EPOCHS, BATCH, KL = .97, .95, .2, 5, 1200, .01
N = brain.CONTINUOUS
VALID = [(k, l, 500_000 + 100 * i + 10 * n + j) for i, k in enumerate(terrain.KINDS) for j, l in enumerate((.5, .8, 1.0, 1.1)) for n in range(2)]        # ground used to pick the best network, not to train it

FIXED = json.loads((HERE / 'fixed.json').read_text())         # from evaluate.py --find-fixed


def act(net, spread, x, rng):
    """one random answer, and how likely it was"""
    y = net.raw(x); a = y[:N] + spread * rng.standard_normal(N); q = y[N:] - y[N:].max(); q = q - math.log(np.exp(q).sum()); g = int(rng.choice(3, p=np.exp(q) / np.exp(q).sum()))
    return a, g, float(-.5 * np.sum(((a - y[:N]) / spread) ** 2) - np.log(spread).sum() + q[g])


class Net(brain.Policy):
    def __init__(s, w): s.w = w


def grow(net, old):
    """puts a smaller network into this one. The new units feed nothing yet, so the answers stay the same"""
    import torch
    with torch.no_grad():
        for k in (0, 2, 4): w, b = old[f'{k}.weight'], old[f'{k}.bias']; m = net[k]; m.weight[:w.shape[0], w.shape[1]:] = 0; m.weight[:w.shape[0], :w.shape[1]] = w; m.bias[:len(b)] = b


def play(env, net, kind, level, seed):
    x = env.reset(kind, level, (.09, 0, 0), 14, seed); total, along, over, fallen = 0.0, [], False, False
    while not (over or fallen): a, g = net(x); x, r, fallen, over = env.step(a, g); total += r; along.append(env.info['along'])
    return total / env.left, float(np.mean(along)) * len(along) / env.left, fallen


def work(pipe, seed, envs):
    E = [Env(seed + 100 * i) for i in range(envs)]; X = [e.reset() for e in E]; rng = np.random.default_rng(seed + 7); score = [0.0] * envs
    while True:
        what, *a = pipe.recv()
        if what == 'play': pipe.send([play(E[0], Net(a[0]), *c) for c in a[1]]); X[0] = E[0].reset(); score[0] = 0.0; continue
        w, spread, steps, odds = a; net = Net(w); out = {k: [] for k in 'x p a g l r f o n'.split()}; done = []; stats = []
        for i, e in enumerate(E):
            e.odds = odds
            for _ in range(steps):
                p = e.privileged(); u, g, l = act(net, spread, X[i], rng); x, r, fallen, over = e.step(u, g); over = over and not fallen; score[i] += r; stats.append([e.info[k] for k in ('along', 'tilt', 'shake', 'touch')] + [2 * terrain.KINDS.index(e.kind) + (e.level > EASY)])
                for k, v in zip('x p a g l r f o'.split(), (X[i], p, u, g, l, r, fallen, over)): out[k].append(v)
                out['n'].append(np.concatenate([x, e.privileged()]))
                if fallen or over: done.append((score[i] / e.t, fallen)); score[i] = 0.0; x = e.reset()
                X[i] = x
        pipe.send(({k: np.array(v, np.float32) for k, v in out.items()}, done, np.array(stats)))


def main():
    import torch
    from torch import nn
    p = argparse.ArgumentParser(); p.add_argument('--minutes', type=float, default=60); p.add_argument('--out', default=str(HERE / 'runs/walk')); p.add_argument('--workers', type=int, default=os.cpu_count()); p.add_argument('--envs', type=int, default=10)
    p.add_argument('--steps', type=int, default=120, help='decisions per robot between two lessons'); p.add_argument('--seed', type=int, default=0); p.add_argument('--resume', action='store_true'); p.add_argument('--sizes', type=int, nargs=2, default=None, help='of the two hidden layers. Default: 192 96, or what last.pt has'); o = p.parse_args(); out = pathlib.Path(o.out); out.mkdir(parents=True, exist_ok=True); torch.manual_seed(o.seed); torch.set_num_threads(o.workers)
    d = torch.load(out / 'last.pt', weights_only=False) if o.resume else None; had = (d['body']['0.weight'].shape[0], d['body']['2.weight'].shape[0]) if d else None; sizes = tuple(o.sizes or had or (192, 96)); cells = 2 * len(terrain.KINDS); good = np.full(cells, .5)
    make = lambda i, k: nn.Sequential(nn.Linear(i, sizes[0]), nn.Tanh(), nn.Linear(sizes[0], sizes[1]), nn.Tanh(), nn.Linear(sizes[1], k)); I = brain.INPUTS; body, critic = make(I, N + 3), make(I + EXTRA, 1); log_std = nn.Parameter(torch.full((N,), -1.0))
    with torch.no_grad(): body[-1].weight *= .05; body[-1].bias[:N] = torch.tensor(FIXED[:N]); body[-1].bias[N:] = 0; body[-1].bias[N + FIXED[N]] = 1.5         # start from the best settings that do not change, so that all it learns comes on top
    everything = [*body.parameters(), *critic.parameters(), log_std]; opt = torch.optim.Adam(everything, 3e-4); lr = 3e-4; mean, var, count, it, steps, best = np.zeros(I + EXTRA), np.ones(I + EXTRA), 1e-2, 0, 0, -9.0
    if o.resume:
        lr, mean, var, count, it, steps, best = d['rest']; log_std.data[:] = d['log_std']; grow(body, d['body']); grow(critic, d['critic'])
        if sizes == had: opt.load_state_dict(d['opt'])
        if len(d.get('good', [])) == cells: good = d['good']
        else: best = -9.0           # judged on other ground than now
    norm = lambda x: torch.as_tensor(np.clip((x - mean[:x.shape[1]]) / np.sqrt(var[:x.shape[1]] + 1e-4), -6, 6), dtype=torch.float32)
    def weights(): l = [body[0], body[2], body[4]]; return {**{f'w{i}': m.weight.detach().numpy().T.copy() for i, m in enumerate(l)}, **{f'b{i}': m.bias.detach().numpy().copy() for i, m in enumerate(l)}, 'mean': mean[:I].astype(np.float32), 'std': np.sqrt(var[:I] + 1e-4).astype(np.float32)}
    pipes, procs = [], []; ctx = mp.get_context('spawn')
    for i in range(o.workers): a, b = ctx.Pipe(); q = ctx.Process(target=work, args=(b, 1000 * o.seed + 17 * i + it, o.envs), daemon=True); q.start(); pipes.append(a); procs.append(q)
    log = open(out / 'log.csv', 'a' if o.resume else 'w', newline=''); csvw = csv.writer(log); start = time.time()
    if not o.resume: csvw.writerow('lesson decisions minutes reward fell along tilt shake touch spread kl value_loss valid valid_along'.split())
    while time.time() - start < o.minutes * 60:
        w = weights(); std = log_std.detach().exp().numpy(); bad = np.clip(1 - good, .05, .8); odds = .4 / cells + .6 * bad / bad.sum(); [c.send(('go', w, std, o.steps, odds)) for c in pipes]; got = [c.recv() for c in pipes]; D = {k: np.concatenate([g[0][k] for g in got]) for k in got[0][0]}; done = [d for g in got for d in g[1]]; st = np.concatenate([g[2] for g in got])
        for c in range(cells):          # how far it gets on each kind of ground, easy and hard
            z = st[(st[:, 4] == c) & np.isfinite(st[:, 0]), 0]
            if len(z) > 50: good[c] += .2 * (np.clip(z, -.5, 1).mean() - good[c])
        x = np.concatenate([D['x'], D['p']], 1)
        with torch.no_grad(): v, vn = critic(norm(x))[:, 0].numpy(), critic(norm(D['n']))[:, 0].numpy()
        r = D['r'] * .1; adv = np.zeros(len(r)); T = o.steps
        for s0 in range(0, len(r), T):
            c = 0.0
            for t in reversed(range(s0, s0 + T)): d = r[t] + GAMMA * vn[t] * (1 - D['f'][t]) - v[t]; c = d + GAMMA * LAMBDA * (1 - max(D['f'][t], D['o'][t])) * c; adv[t] = c
        goal = torch.as_tensor(adv + v, dtype=torch.float32); A = torch.as_tensor((adv - adv.mean()) / (adv.std() + 1e-6), dtype=torch.float32); xn = norm(x); a, g, l0 = torch.as_tensor(D['a']), torch.as_tensor(D['g']).long(), torch.as_tensor(D['l']); kls, vl = [], []
        for _ in range(EPOCHS):
            for b in torch.randperm(len(r)).split(BATCH):
                y = body(xn[b, :I]); lp = torch.log_softmax(y[:, N:], 1); l = (-.5 * ((a[b] - y[:, :N]) / log_std.exp()) ** 2 - log_std).sum(1) + lp.gather(1, g[b, None])[:, 0]; k = l - l0[b]; ratio = k.exp(); e = -(lp.exp() * lp).sum(1).mean() + log_std.sum()
                vloss = ((critic(xn[b])[:, 0] - goal[b]) ** 2).mean(); loss = -torch.min(ratio * A[b], ratio.clamp(1 - CLIP, 1 + CLIP) * A[b]).mean() + vloss - .002 * e + .01 * ((y[:, :N].abs() - 1).clamp(min=0) ** 2).mean()
                opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(everything, .7); opt.step(); log_std.data.clamp_(-2.3, 0); kls.append(((ratio - 1) - k).mean().item()); vl.append(vloss.item())
            if np.mean(kls[-6:]) > 2.5 * KL: break
        lr = min(1e-3, lr * 1.2) if np.mean(kls) < KL / 2 else max(3e-5, lr / 1.3) if np.mean(kls) > KL else lr
        for q in opt.param_groups: q['lr'] = lr
        m, s2, n = x.mean(0), x.var(0), len(x); d = m - mean; tot = min(count, 4e5) + n; c0 = tot - n; var = (var * c0 + s2 * n + d ** 2 * c0 * n / tot) / tot; mean = mean + d * n / tot; count = tot     # after the lesson, so that its likelihoods stay true
        it += 1; steps += n; valid = along = ''
        if it % 15 == 0 or best < -8:
            w = weights(); jobs = [VALID[i::o.workers] for i in range(o.workers)]; [c.send(('play', w, j)) for c, j in zip(pipes, jobs)]; res = np.array([z for c in pipes for z in c.recv()], float); valid, along = res[:, 0].mean(), res[:, 1].mean()
            if valid > best: best = valid; np.savez_compressed(out / 'policy.npz', **w)
            torch.save(dict(body=body.state_dict(), critic=critic.state_dict(), log_std=log_std.data, opt=opt.state_dict(), rest=(lr, mean, var, count, it, steps, best), good=good), out / 'last.pt')
        row = [it, steps, round((time.time() - start) / 60, 2), D['r'].mean(), np.mean([f for _, f in done]) if done else 0, np.nanmean(st[:, 0]), st[:, 1].mean(), st[:, 2].mean(), st[:, 3].mean(), float(log_std.exp().mean()), np.mean(kls), np.mean(vl), valid, along]; csvw.writerow([round(z, 4) if isinstance(z, (float, np.floating)) else z for z in row]); log.flush()
        if it % 60 == 0: print('   ', '  '.join(f'{k} {100 * good[2 * i]:.0f}/{100 * good[2 * i + 1]:.0f} %' for i, k in enumerate(terrain.KINDS)), flush=True)
        if it % 5 == 0 or it == 1: print(f'lesson {it}  {steps} decisions  {row[2]:.1f} min  reward {row[3]:.3f}  fell {row[4]:.2f}  tilt {row[6]:.2f}  shake {row[7]:.2f}' + (f'  | new ground: {valid:.3f}, {100 * along:.0f} % of the way' if valid != '' else ''), flush=True)
    for q in procs: q.terminate()


if __name__ == '__main__': main()
