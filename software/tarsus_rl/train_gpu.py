#!/usr/bin/env python3
"""Trains the walking network with thousands of robots at once on a graphics card (PPO). colab.ipynb runs this for you.

    python3 train_gpu.py --hours 4                 writes runs/gpu/: policy.npz (best so far), last.pt, log.csv
    python3 train_gpu.py --hours 4 --resume        goes on from last.pt

It starts from the network the robot has now, made wider without changing what it does, and only ever gets better on the
judging ground. Compare the result with evaluate.py before you use it.
"""
import argparse, csv, math, pathlib, time
import numpy as np, torch
from torch import nn
import gpu_env
from env import EXTRA, brain

HERE = pathlib.Path(__file__).resolve().parent
N, I = brain.CONTINUOUS, brain.INPUTS
GAMMA, LAMBDA, CLIP, EPOCHS, KL = .97, .95, .2, 5, .01


def network(inputs, sizes, outputs): return nn.Sequential(nn.Linear(inputs, sizes[0]), nn.Tanh(), nn.Linear(sizes[0], sizes[1]), nn.Tanh(), nn.Linear(sizes[1], outputs))


@torch.no_grad()
def widen(body, w):
    """copies a smaller trained network into this one. The new units feed nothing yet, so the answers stay the same"""
    a, b = w['w1'].shape; l0, l1, l2 = body[0], body[2], body[4]; T = lambda k: torch.as_tensor(w[k]).T.to(l0.weight); V = lambda k: torch.as_tensor(w[k]).to(l0.weight); assert a <= l0.out_features and b <= l1.out_features, 'the new network must be at least as large'
    l0.weight[:a], l0.bias[:a] = T('w0'), V('b0'); l1.weight[:b] = 0; l1.weight[:b, :a], l1.bias[:b] = T('w1'), V('b1'); l2.weight[:] = 0; l2.weight[:, :b], l2.bias[:] = T('w2'), V('b2')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('--hours', type=float, default=4); p.add_argument('--robots', type=int, default=0, help='default: 4096 with 14 GB or more on the card, else 2048'); p.add_argument('--steps', type=int, default=24, help='decisions per robot between two lessons')
    p.add_argument('--sizes', type=int, nargs=2, default=[256, 128]); p.add_argument('--start', default=str(HERE.parent / 'tarsus_ros/src/tarsus_walk/scripts/policy.npz')); p.add_argument('--out', default=str(HERE / 'runs/gpu')); p.add_argument('--resume', action='store_true'); p.add_argument('--device'); p.add_argument('--seed', type=int, default=0); p.add_argument('--judge-every', type=int, default=25); o = p.parse_args()
    dev = o.device or ('cuda' if torch.cuda.is_available() else 'cpu'); torch.manual_seed(o.seed); out = pathlib.Path(o.out); out.mkdir(parents=True, exist_ok=True)
    if dev == 'cpu': print('No graphics card found. In Colab: Runtime, Change runtime type, GPU. Without one, train.py is faster.', flush=True)
    else: torch.backends.cuda.matmul.allow_tf32 = True; print(torch.cuda.get_device_name(), flush=True)
    n = o.robots or (4096 if dev != 'cpu' and torch.cuda.get_device_properties(0).total_memory > 14e9 else 2048); print(f'{n} robots. Preparing takes a few minutes the first time.', flush=True); world = gpu_env.Many(n, dev, o.seed)
    body, critic = network(I, o.sizes, N + 3).to(dev), network(I + EXTRA, (256, 128), 1).to(dev); log_std = nn.Parameter(torch.full((N,), -1.2, device=dev)); all_ = [*body.parameters(), *critic.parameters(), log_std]; opt = torch.optim.Adam(all_, 3e-4); lr = 3e-4
    mean, var, count = torch.zeros(I + EXTRA, device=dev), torch.ones(I + EXTRA, device=dev), 1e-2; it = decisions = 0; best = -9.; spent = 0.
    o.resume = o.resume and (out / 'last.pt').exists()           # with nothing to go on from, it is a first run
    if o.resume:
        d = torch.load(out / 'last.pt', map_location=dev, weights_only=False); body.load_state_dict(d['body']); critic.load_state_dict(d['critic']); log_std.data[:] = d['log_std']; opt.load_state_dict(d['opt']); mean, var = d['mean'], d['var']; lr, count, it, decisions, best, spent = d['rest']; print(f'going on after lesson {it}, {decisions / 1e6:.1f} million decisions', flush=True)
    elif o.start != 'none':
        with np.load(o.start) as f: w = {k: f[k] for k in f.files}
        widen(body, w); mean[:I], var[:I], count = torch.as_tensor(w['mean']).to(mean), (torch.as_tensor(w['std']).to(var)) ** 2, 2e5; print('starting from', o.start, flush=True)
    fixed = o.start != 'none' or o.resume
    norm = lambda x: ((x - mean[:x.shape[-1]]) / (var[:x.shape[-1]] + 1e-4).sqrt()).clamp(-6, 6); dist = lambda y, a, g: ((-.5 * ((a - y[:, :N]) / log_std.exp()) ** 2 - log_std).sum(1) + torch.log_softmax(y[:, N:], 1).gather(1, g[:, None])[:, 0])

    def export(file):
        l = [body[0], body[2], body[4]]; w = {**{f'w{i}': m.weight.detach().cpu().numpy().T for i, m in enumerate(l)}, **{f'b{i}': m.bias.detach().cpu().numpy() for i, m in enumerate(l)}}
        part = pathlib.Path(file).with_suffix('.part.npz'); np.savez_compressed(part, **w, mean=mean[:I].cpu().numpy(), std=(var[:I] + 1e-4).sqrt().cpu().numpy(), decisions=np.float32(decisions)); part.replace(file)

    @torch.no_grad()
    def judge():
        """14 s straight ahead on ground kept apart, without chance in the answers"""
        world.judge = True; world.reset(); world.senses.gyro, world.senses.accel, world.senses.feet = [], [], []; x = world.observe(); score, fell, alive, way = 0., torch.zeros(n, dtype=torch.bool, device=dev), torch.ones(n, dtype=torch.bool, device=dev), torch.zeros(n, device=dev)
        for _ in range(70): y = body(norm(x)); x, r, f, over, _e = world.step(y[:, :N], y[:, N:].argmax(1)); score = score + torch.where(alive, r, 0.); way = torch.where(alive, world.way, way); fell |= f & alive; alive &= ~f
        world.judge = False; world.reset(); world.senses.gyro, world.senses.accel, world.senses.feet = [], [], []; return score.mean().item() / 70, way.mean().item() / (.09 * 14), fell.float().mean().item()

    def save(): torch.save(dict(body=body.state_dict(), critic=critic.state_dict(), log_std=log_std.data, opt=opt.state_dict(), mean=mean, var=var, rest=(lr, count, it, decisions, best, spent + time.time() - begin)), out / 'last.part'); (out / 'last.part').replace(out / 'last.pt')

    begin = time.time()
    if best < -8: best, way, fell = judge(); export(out / 'policy.npz'); print(f'before training: score {best:.3f}, {100 * way:.0f} % of the way, fell {100 * fell:.1f} %', flush=True)
    new = not (out / 'log.csv').exists() or not o.resume; log = open(out / 'log.csv', 'w' if new else 'a', newline=''); rows = csv.writer(log)
    if new: rows.writerow('lesson decisions hours reward fell along tilt shake speed judged way judged_fell'.split())
    world.reset(); x = world.observe(); extra = world.privileged(); T = o.steps; warm = it + 8 if fixed and not o.resume else 0         # the first lessons teach only the critic, or its ignorance would spoil a good start
    while time.time() - begin < o.hours * 3600:
        t0 = time.time(); X, A, G, L, R, F, O, E, info = ([] for _ in range(9))
        with torch.no_grad():
            for _ in range(T):
                y = body(norm(x)); a = y[:, :N] + log_std.exp() * torch.randn_like(y[:, :N]); g = torch.distributions.Categorical(logits=y[:, N:]).sample(); X.append(torch.cat([x, extra], 1)); A.append(a); G.append(g); L.append(dist(y, a, g)); x, r, f, over, extra = world.step(a, g); R.append(r); F.append(f); O.append(over); E.append(torch.cat([x, extra], 1)); info.append([world.info[k].nanmean() for k in ('along', 'tilt', 'shake')])
                end = f | over
                if end.any(): world.reset(end); fresh = world.observe_of(end); x = torch.where(end[:, None], fresh, x); extra = world.privileged()
            X, E = torch.stack(X), torch.stack(E); v, vn = critic(norm(X))[..., 0], critic(norm(E))[..., 0]; R, F, O = torch.stack(R) * .1, torch.stack(F).float(), torch.stack(O).float(); adv = torch.zeros_like(R); c = 0.
            for t in reversed(range(T)): c = R[t] + GAMMA * vn[t] * (1 - F[t]) - v[t] + GAMMA * LAMBDA * (1 - torch.maximum(F[t], O[t])) * c; adv[t] = c
            goal = (adv + v).flatten(); adv = adv.flatten(); adv = (adv - adv.mean()) / (adv.std() + 1e-6); xs, a, g, l0 = X.flatten(0, 1), torch.cat(A), torch.cat(G), torch.cat(L); xn = norm(xs)
        kls = []; learn = it >= warm
        for _ in range(EPOCHS):
            for b in torch.randperm(len(xn), device=dev).split(max(1024, len(xn) // 8)):
                vloss = ((critic(xn[b])[:, 0] - goal[b]) ** 2).mean(); loss = vloss
                if learn:
                    y = body(xn[b, :I]); k = dist(y, a[b], g[b]) - l0[b]; ratio = k.exp(); lp = torch.log_softmax(y[:, N:], 1); e = -(lp.exp() * lp).sum(1).mean() + log_std.sum(); loss = loss - torch.min(ratio * adv[b], ratio.clamp(1 - CLIP, 1 + CLIP) * adv[b]).mean() - .001 * e + .01 * ((y[:, :N].abs() - 1).clamp(min=0) ** 2).mean(); kls.append(((ratio - 1) - k).mean().detach())
                opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(all_, .7); opt.step(); log_std.data.clamp_(-2.5, -.3)
            if kls and torch.stack(kls[-6:]).mean() > 2.5 * KL: break
        if kls: k = torch.stack(kls).mean().item(); lr = min(1e-3, lr * 1.2) if k < KL / 2 else max(2e-5, lr / 1.3) if k > KL else lr
        for q in opt.param_groups: q['lr'] = lr
        m, s2, c = xs.mean(0), xs.var(0), len(xs); d = m - mean; total = min(count, 4e6) + c; c0 = total - c; var = (var * c0 + s2 * c + d ** 2 * c0 * c / total) / total; mean = mean + d * c / total; count = total
        it += 1; decisions += c; judged = ['', '', '']; speed = c / (time.time() - t0); mark = ''
        if it % o.judge_every == 0:
            score, way, fell = judged = judge(); x = world.observe(); extra = world.privileged()
            if score > best: best = score; export(out / 'policy.npz'); mark = '  best so far, saved'
            save()
        elif it % 4 == 0: world.renew(3); end = world.left == 0; world.reset(end); x = torch.where(end[:, None], world.observe_of(end), x); extra = world.privileged()
        i = [float(torch.stack([q[k] for q in info]).nanmean()) for k in range(3)]; rows.writerow([it, decisions, round((spent + time.time() - begin) / 3600, 3), *(round(float(z), 4) if z != '' else '' for z in (R.mean() * 10, F.sum() / (F + O).sum().clamp(min=1), *i, speed, *judged))]); log.flush()
        if it % 5 == 0 or judged[0] != '' or it < 3: print(f'lesson {it}  {decisions / 1e6:.2f} M decisions  {(time.time() - begin) / 60:.0f} min  {speed:.0f}/s  reward {R.mean() * 10:.3f}  tilt {i[1]:.2f}  shake {i[2]:.2f}' + (f'  | judged: {judged[0]:.3f}, {100 * judged[1]:.0f} % of the way, fell {100 * judged[2]:.1f} %{mark}' if judged[0] != '' else ''), flush=True)
    save(); print(f'done. Best network: {out / "policy.npz"}, score {best:.3f}', flush=True)


if __name__ == '__main__': main()
