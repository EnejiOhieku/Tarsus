"""The training world of env.py for thousands of robots at once: physics on a graphics card (MuJoCo Warp), the robot's own C
code on the processor (batch.c), senses and reward in PyTorch. Same senses, answers and reward as env.py: test_gpu.py compares them.
Works without a graphics card too, but then env.py is faster.
"""
import math, os, pathlib, re, subprocess, tempfile, hashlib
import numpy as np, torch
import env as one                               # the world for one robot: shares its constants
from env import EXTRA, LEVELS, brain, terrain
import warnings; warnings.filterwarnings('ignore', message='index_reduce')
import cffi, tarsus_core, mujoco, mujoco_warp as mjw, warp as wp

HERE = pathlib.Path(__file__).resolve().parent
SIDE = 8                                        # the ground is SIDE x SIDE pieces of terrain.py
CONTACTS, ROWS = 96, 160                        # room for each robot: pairs that may touch, and lines in the contact solver
KINDS = terrain.KINDS
VALID = [(k, l) for k in terrain.KINDS for l in (.5, .8, 1.0, 1.1)]      # the first pieces: only to judge the network
FIELDS = ('body_mass', 'body_inertia', 'geom_friction', 'actuator_gainprm', 'actuator_biasprm', 'actuator_forcerange')


@wp.kernel
def _sane(count: wp.array[int], geom: wp.array[wp.vec2i], frame: wp.array[wp.mat33], floor: int, dist: wp.array[float]):
    """the library sometimes finds a leg metres deep in the ground, or the ground pushing down. Such a contact would throw the robot away"""
    i = wp.tid()
    if i < count[0] and geom[i][0] == floor and (dist[i] < -0.025 or frame[i][0, 2] < -0.1): dist[i] = 1.0


def _with_sane_contacts(floor):
    """puts the check above between the library's search for contacts and its solver"""
    from mujoco_warp._src import collision_driver as c
    find = getattr(c, 'found_by_library', c.collision); c.found_by_library = find
    def collision(m, d, *a, **k): find(m, d, *a, **k); wp.launch(_sane, dim=d.naconmax, inputs=[d.nacon, d.contact.geom, d.contact.frame, floor], outputs=[d.contact.dist])
    c.collision = collision


def core():
    """tarsus_core together with batch.c, on all processor cores"""
    source = HERE / 'batch.c'; ffi = cffi.FFI(); text = source.read_text(); ffi.cdef(tarsus_core._declarations() + ''.join(re.sub(r'\s+', ' ', m) + ';' for m in re.findall(r'^void batch_\w+\([^{]*\)', text, re.M)))
    key = hashlib.sha256(b''.join(p.read_bytes() for p in (*tarsus_core.HEADERS, *tarsus_core.SOURCES, source))).hexdigest()[:16]; lib = pathlib.Path(tempfile.gettempdir()) / f'tarsus_batch_{os.getuid()}_{key}.so'
    if not lib.exists(): part = lib.with_suffix(f'.{os.getpid()}'); subprocess.run([tarsus_core.CC, '-std=c11', '-O3', '-fopenmp', '-fPIC', '-shared', f'-I{tarsus_core.HERE / "include"}', '-o', str(part), str(source), *map(str, tarsus_core.SOURCES), '-lm'], check=True); part.replace(lib)
    return ffi, ffi.dlopen(str(lib))


def rotation(roll, pitch):
    a, b, c, d = roll.cos(), roll.sin(), pitch.cos(), pitch.sin(); z = torch.zeros_like(a); return torch.stack([c, d * b, d * a, z, a, -b, -d, c * b, c * a], -1).view(-1, 3, 3)


class Senses:
    """brain.Senses and brain.HeightMap for n robots"""
    def __init__(s, n, dev):
        s.n, s.dev, M = n, dev, brain.HeightMap; s.N, s.CELL, s.KEEP = M.N, M.CELL, M.KEEP; f = lambda *k: torch.zeros(n, *k, device=dev); s.z = f(s.N * s.N); s.x, s.y, s.yaw, s.up, s.roll, s.pitch, s.astray, s.height = (f() for _ in range(8))
        s.v, s.last, s.turn, s.moving = f(3), f(brain.CONTINUOUS + 3), f(), torch.zeros(n, dtype=torch.bool, device=dev); s.lens = torch.tensor(brain.LENS, dtype=torch.float32, device=dev); s.PX, s.PY = (torch.tensor(a, dtype=torch.float32, device=dev) for a in (brain.PX, brain.PY)); s.gyro, s.accel, s.feet = [], [], []; s.cells = torch.arange(s.N, device=dev); s.clear(torch.ones_like(s.moving))

    def clear(s, who):
        for a in (s.x, s.y, s.yaw, s.up, s.roll, s.pitch, s.astray, s.v, s.last, s.turn, s.moving): a[who] = 0
        s.z[who] = math.nan; s.height[who] = .066; s.last[who, brain.CONTINUOUS] = 1

    def imu(s, roll, pitch, gyro, accel, dt=.02):
        s.roll, s.pitch = roll, pitch; s.gyro.append(gyro); s.accel.append(accel); s.astray = torch.where(s.moving, (s.astray + (s.turn - gyro[:, 2]) * dt).clamp(-.4, .4), 0.)
        a = s.yaw + gyro[:, 2] * dt / 2; s.x = s.x + (s.v[:, 0] * a.cos() - s.v[:, 1] * a.sin()) * dt; s.y = s.y + (s.v[:, 0] * a.sin() + s.v[:, 1] * a.cos()) * dt; s.yaw = s.yaw + gyro[:, 2] * dt

    def _cells(s, x, y):
        c, d = s.yaw.cos()[:, None], s.yaw.sin()[:, None]; return ((s.x[:, None] + c * x - d * y) / s.CELL).floor().long(), ((s.y[:, None] + d * x + c * y) / s.CELL).floor().long()

    def cloud(s, p, good):
        """p: n x P x 3 in the optical frame; good: which of them exist"""
        N, n = s.N, s.n; far = lambda c: ((s.cells[None] - (c / s.CELL).floor()[:, None] + N // 2) % N - N // 2).abs() * s.CELL > s.KEEP
        g = s.z.view(n, N, N); g[far(s.x)] = math.nan; g.transpose(1, 2)[far(s.y)] = math.nan
        ok = good.sum(1) >= 20; p = (torch.stack([p[..., 2], -p[..., 0], -p[..., 1]], -1) + s.lens) @ rotation(s.roll, s.pitch).transpose(1, 2); good = good & (torch.hypot(p[..., 0], p[..., 1]) < s.KEEP - .05); ok &= good.sum(1) >= 20; good = good & ok[:, None]
        a, b = s._cells(p[..., 0], p[..., 1]); k = torch.where(good, (a % N) * N + b % N, N * N); total = torch.zeros(n, N * N + 1, device=s.dev).scatter_add_(1, k, p[..., 2]); many = torch.zeros_like(total).scatter_add_(1, k, torch.ones_like(p[..., 2])); new = (total / many)[:, :-1]; hit = many[:, :-1] > 0
        both = hit & s.z.isfinite(); P = k.shape[1]; index = torch.arange(P, device=s.dev).expand(n, P); first = torch.full((n, N * N + 1), P, device=s.dev).scatter_reduce_(1, k, index, 'amin'); lead = good & (first.gather(1, k) == index); at = k.clamp(max=N * N - 1)      # one point of each cell stands for it
        gap = torch.where(lead & both.gather(1, at), s.z.gather(1, at) - new.gather(1, at) - s.up[:, None], math.nan); mid = gap.nanmedian(1).values.clamp(-.03, .03); s.up = s.up + torch.where(both.sum(1) >= 15, mid.nan_to_num(), 0.)
        new = new + s.up[:, None]; s.z = torch.where(both, .5 * s.z + .5 * new, torch.where(hit, new, s.z))

    def around(s):
        a, b = s._cells(s.PX[None], s.PY[None]); N = s.N; z = torch.stack([s.z.gather(1, ((a - i) % N) * N + (b - j) % N) for i in (0, 1) for j in (0, 1)]); seen = z.isfinite(); m = seen.sum(0)
        return torch.where(m > 0, (torch.where(seen, z, 0.).sum(0) / m.clamp(min=1) - s.up[:, None] + s.height[:, None]).clamp(-.12, .12), 0.)

    def inputs(s, want):
        s.moving = (want.abs() > 1e-3).any(1); s.turn = want[:, 2].clone(); s.astray = torch.where(s.moving, s.astray, 0.); far = torch.tensor([brain.MOST_FORWARD, brain.MOST_SIDEWAYS, brain.MOST_TURN], device=s.dev); n = s.n
        if s.gyro: g, a, f = torch.stack(s.gyro), torch.stack(s.accel), torch.stack(s.feet)
        else: g, a, f = torch.zeros(1, n, 3, device=s.dev), torch.tensor([0, 0, 9.81], device=s.dev).expand(1, n, 3), torch.zeros(1, n, 6, device=s.dev)
        s.gyro, s.accel, s.feet = [], [], []
        return torch.cat([want / far, s.astray[:, None] * 4, s.roll[:, None] * 8, s.pitch[:, None] * 8, g.mean(0) * 2, (g ** 2).mean(0).sqrt() * 2, a.norm(dim=2).std(0, unbiased=False)[:, None] / 2, f.mean(0), f[-1], s.v / far, (s.height[:, None] - .07) * 30, s.last, s.around() * 30], 1).clamp(-5, 5)


LOW, MORE = (torch.tensor([0., *(brain.DUTY[g][i] for g in brain.GAITS)]) for i in (0, 1))


def settings(a, gait, want, astray):
    """brain.settings for many: vx vy wz height roll pitch step period duty, and the gait's number"""
    span = lambda v, low, mid, high: mid + torch.where(v > 0, v * (high - mid), v * (mid - low)); a = a.clamp(-1, 1); g = gait + 1; moving = (want.abs() > 1e-3).any(1); k = span(a[:, 0], .4, 1.0, 1.3)
    step = span(a[:, 5], .012, .022, .035); duty = LOW.to(a.device)[g] + MORE.to(a.device)[g] * (a[:, 7] + 1) / 2; swing = torch.maximum(span(a[:, 6], .16, .28, .38), 6 * step + .01); lim = lambda v, m: v.clamp(-m, m); r = math.radians(8)
    return torch.stack([lim(k * want[:, 0], brain.MOST_FORWARD), lim(k * want[:, 1], brain.MOST_SIDEWAYS), lim(k * want[:, 2] + torch.where(moving, .25 * a[:, 1] + astray, 0.), brain.MOST_TURN), span(a[:, 2], .052, .068, .098), r * a[:, 3], r * a[:, 4], step, (swing / (1 - duty)).clamp(.4, 2.), duty], 1), g


class Many:
    """n robots. reset(); step(a, gait) returns inputs, reward, fallen, over, and the critic's view of where each one ended"""
    def __init__(s, n, device=None, seed=0):
        wp.config.quiet = True; wp.init(); s.device = device or ('cuda' if torch.cuda.is_available() else 'cpu'); s.n = n; s.rng = np.random.default_rng(seed); s.g = torch.Generator(s.device); s.g.manual_seed(seed); s.dev = torch.device(s.device); s.ffi, s.C = core()
        if s.dev.type == 'cuda':
            if not wp.is_cuda_available(): raise SystemExit('PyTorch can use the graphics card but Warp cannot: its build does not fit the driver. colab.ipynb shows how to install the one for older drivers.')
            torch.cuda.set_stream(wp.stream_to_torch(s.device))                 # one queue for both libraries, or they would read each other's unfinished work. Warp's, because Warp cannot record on PyTorch's own
        e = one.Env(seed, coarse=True, randomise=False); e.reset('flat', 0., (0, 0, 0), seed=1); r = e.r; s.nx, s.ny = terrain.NX, terrain.NY; W, L = terrain.X[1] - terrain.X[0], terrain.Y[1] - terrain.Y[0]          # one ordinary robot, standing: every episode starts as it
        def ground(spec):
            f = spec.geom('floor'); w, l = SIDE * s.nx * terrain.CELL, SIDE * s.ny * terrain.CELL; spec.add_hfield(name='ground', nrow=SIDE * s.ny, ncol=SIDE * s.nx, userdata=np.zeros(SIDE * SIDE * s.nx * s.ny), size=[(w - terrain.CELL) / 2, (l - terrain.CELL) / 2, terrain.TOP, .1]); f.type, f.hfieldname, f.pos = mujoco.mjtGeom.mjGEOM_HFIELD, 'ground', [0, 0, -terrain.TOP / 2]
        m = one.sys.modules['core'].world('flat', 0., ground); m.opt.timestep, m.opt.noslip_iterations = .0025, 0; s.low = torch.tensor([-(SIDE * s.nx - 1) * terrain.CELL / 2, -(SIDE * s.ny - 1) * terrain.CELL / 2], device=s.dev, dtype=torch.float32)       # the corner of the ground
        s.kind, s.level = [None] * SIDE ** 2, torch.zeros(SIDE ** 2, device=s.dev); s.score = torch.full((SIDE ** 2,), .5, device=s.dev); H = np.full((SIDE * s.ny, SIDE * s.nx), .5, np.float32)
        for i in range(SIDE ** 2): H[s._where(i)] = s._piece(i)
        m.hfield_data[:] = H.ravel(); d = mujoco.MjData(m); d.qpos[:], d.qvel[:], d.ctrl[:] = r.d.qpos, r.d.qvel, r.d.ctrl; d.qpos[:2] += [float(s.low[0]) - terrain.X[0], float(s.low[1]) - terrain.Y[0]]; mujoco.mj_forward(m, d)
        _with_sane_contacts(m.geom('floor').id)
        with wp.ScopedDevice(s.device): s.m = mjw.put_model(m, batch_sizes={k: n for k in FIELDS}); s.d = mjw.put_data(m, d, nworld=n, nconmax=CONTACTS, njmax=ROWS)
        if s.dev.type == 'cuda' and not wp.is_conditional_graph_supported(): s.m.opt.graph_conditional = False
        v = wp.to_torch; s.H = v(s.m.hfield_data).view(SIDE * s.ny, SIDE * s.nx); s.qpos, s.qvel, s.ctrl, s.data, s.force, s.warm = (v(getattr(s.d, k)) for k in ('qpos', 'qvel', 'ctrl', 'sensordata', 'actuator_force', 'qacc_warmstart'))
        s.F = {k: v(getattr(s.m, k)) for k in FIELDS}; s.F0 = {k: a[:1].clone() for k, a in s.F.items()}; s.stall = s.F0['actuator_forcerange'][0, :, 1].clone(); s.kp0 = s.F0['actuator_gainprm'][0, :, 0].clone(); s.kp = s.kp0.repeat(n, 1); s.base = m.body('base_link').id
        s.start = [torch.tensor(a.copy(), device=s.dev, dtype=torch.float32) for a in (r.d.qpos, r.d.qvel, r.d.ctrl)]; s.pick = [m.sensor(k).adr[0] + i for k in ('accel', 'gyro') for i in range(3)] + [m.sensor(f'fsr_{l}').adr[0] for l in ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')]
        foot = torch.zeros(m.ngeom, dtype=torch.bool, device=s.dev); foot[[m.geom(f'foot_{l}').id for l in ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')]] = True; foot[m.geom('floor').id] = True; s.fine, s.floor = foot, m.geom('floor').id; s.contacts = [v(a) for a in (s.d.contact.geom, s.d.contact.worldid, s.d.nacon)]
        f = s.ffi; s.robots, s.atts = f.new('struct tc_robot[]', n), f.new('struct tc_attitude[]', n); s.bytes = {k: bytes(one.ffi.buffer(getattr(r, k))) for k in ('robot', 'att')}; s.load0 = np.array(list(r.tele.foot), np.float32); s.ms0 = r.ms()
        A = lambda *k, t=np.float32: np.zeros((n, *k), t); s.load, s.ms, s.q, s.legs, s.seen, s.mode, s.refused = A(6), A(t=np.uint32), A(18), A(t=np.uint8), A(18), A(t=np.uint8), A(t=np.uint8)
        t = lambda *k: torch.zeros(n, *k, device=s.dev); s.senses = Senses(n, s.dev); s.piece = torch.zeros(n, dtype=torch.long, device=s.dev); s.off, s.want, s.vel, s.mean, s.old, s.before, s.bias, s.friction, s.noise, s.lost, s.blind = t(2), t(3), t(3), t(3), t(9), t(11), t(6), t(), t(), t(), t(); s.t, s.left, s.until, s.late, s.old_gait = (torch.zeros(n, dtype=torch.long, device=s.dev) for _ in range(5)); s.fsr = t(6); s.way = t(); s.ray = torch.tensor(one.RAY, device=s.dev, dtype=torch.float32); s.along = torch.tensor(one._t, device=s.dev, dtype=torch.float32)
        s.judge = False; s.graph = None
        if s.dev.type == 'cuda':                # record two physics steps once, and replay them
            try:
                with wp.ScopedDevice(s.device), wp.ScopedCapture() as c: mjw.step(s.m, s.d); mjw.step(s.m, s.d)
                s.graph = c.graph
            except RuntimeError as e: print(f'The physics could not be recorded, so it runs slower: {e}', flush=True)

    # the ground
    def _where(s, i): a, b = divmod(i, SIDE); return slice(a * s.ny, (a + 1) * s.ny), slice(b * s.nx, (b + 1) * s.nx)
    def _piece(s, i):
        kind, level = VALID[i] if i < len(VALID) else (KINDS[(i - len(VALID)) % len(KINDS)], s.rng.uniform(*LEVELS)); s.kind[i], s.level[i] = kind, level
        return np.clip(terrain.make(kind, level, np.random.default_rng(600_000 + i) if i < len(VALID) else s.rng) / terrain.TOP + .5, 0, 1).astype(np.float32)
    def renew(s, many):
        """fresh ground under some robots, which start again"""
        for i in s.rng.choice(np.arange(len(VALID), SIDE ** 2), many, replace=False): s.H[s._where(int(i))] = torch.from_numpy(s._piece(int(i))).to(s.dev); s.score[i] = .5; s.left[s.piece == int(i)] = 0
    def height(s, x, y):
        """x, y in the world"""
        i, j = ((x - s.low[0]) / terrain.CELL + .5).long().clamp(0, SIDE * s.nx - 1), ((y - s.low[1]) / terrain.CELL + .5).long().clamp(0, SIDE * s.ny - 1); return (s.H[j, i] - .5) * terrain.TOP

    def rand(s, n, a, b): return a + (b - a) * torch.rand(n, device=s.dev, generator=s.g)

    def reset(s, who=None):
        who = torch.arange(s.n, device=s.dev) if who is None else who.nonzero()[:, 0]; k = len(who)
        if not k: return
        V = len(VALID); s.piece[who] = who % V if s.judge else V + torch.multinomial((1.3 - s.score[V:]).clamp(.25, 1.2), k, replacement=True, generator=s.g)         # hard ground more often
        a, b = s.piece[who] // SIDE, s.piece[who] % SIDE; s.off[who] = torch.stack([s.low[0] + b * s.nx * terrain.CELL - terrain.X[0], s.low[1] + a * s.ny * terrain.CELL - terrain.Y[0]], 1).float()
        q, v, c = s.start; s.qpos[who] = q; s.qpos[who, :2] = s.off[who] + q[:2]; s.qvel[who], s.ctrl[who], s.warm[who] = v, c, 0
        R, F, F0 = s.rand, s.F, s.F0; mass = R(k, .9, 1.2); F['body_mass'][who] = F0['body_mass']; F['body_inertia'][who] = F0['body_inertia']; F['body_mass'][who, s.base] *= mass; F['body_inertia'][who, s.base] *= mass[:, None]
        s.friction[who] = R(k, .5, 1.1); F['geom_friction'][who] = F0['geom_friction']; F['geom_friction'][who, :, 0] = s.friction[who][:, None]; F['actuator_forcerange'][who] = F0['actuator_forcerange'] * R(k, .8, 1.)[:, None, None]; s.kp[who] = s.kp0 * R(k, .75, 1.1)[:, None]
        s.bias[who] = torch.randn(k, 6, device=s.dev, generator=s.g) * torch.tensor([.05] * 3 + [.005] * 3, device=s.dev); s.late[who] = torch.randint(0, 4, (k,), device=s.dev, generator=s.g); s.noise[who], s.lost[who], s.blind[who] = R(k, .005, .02), R(k, 0, .3), (R(k, 0, 1) < .04).float()
        w = who.cpu().numpy(); f = s.ffi; robots, atts = np.frombuffer(f.buffer(s.robots), np.uint8).reshape(s.n, -1), np.frombuffer(f.buffer(s.atts), np.uint8).reshape(s.n, -1); robots[w], atts[w] = np.frombuffer(s.bytes['robot'], np.uint8), np.frombuffer(s.bytes['att'], np.uint8); s.load[w], s.ms[w], s.legs[w] = s.load0, s.ms0, 0x3f
        s.vel[who] = s.mean[who] = 0; s.before[who] = 0; s.before[who, brain.CONTINUOUS] = 1; s.t[who] = s.until[who] = 0; s.left[who] = 70 if s.judge else 80; s.way[who] = 0; s.old_gait[who] = -1; s.senses.clear(who); s._wish(); s._servos()
        s.senses.height[who] = float(one.ffi.cast('struct tc_robot *', one.ffi.from_buffer(s.bytes['robot'])).gait.height); keep = s.senses.gyro, s.senses.accel, s.senses.feet
        for a, fill in zip(keep, (0., torch.tensor([0, 0, 9.81], device=s.dev), 0.)):
            for x in a: x[who] = fill

    def _wish(s):
        if s.judge: s.want[:] = torch.tensor([.09, 0, 0], device=s.dev); return
        who = (s.t >= s.until).nonzero()[:, 0]; k = len(who)
        if not k: return
        R = s.rand; s.until[who] = s.t[who] + torch.randint(20, 60, (k,), device=s.dev, generator=s.g); p, z, fwd = R(k, 0, 1), torch.zeros(k, device=s.dev), R(k, .04, .12)
        ways = torch.stack([torch.stack([fwd, z, z], 1), torch.stack([fwd, z, R(k, -.4, .4)], 1), torch.stack([R(k, -.1, .1), R(k, -.08, .08), R(k, -.3, .3)], 1), torch.stack([z, z, R(k, -.6, .6)], 1), torch.zeros(k, 3, device=s.dev)]); s.want[who] = ways[(p[:, None] > torch.tensor([.5, .75, .9, .97], device=s.dev)).sum(1), torch.arange(k, device=s.dev)]

    def _servos(s):
        on = torch.from_numpy(((s.legs[:, None] >> np.arange(6)) & 1).repeat(3, 1).astype(np.float32)).to(s.dev) * s.kp; s.F['actuator_gainprm'][:, :, 0] = on; s.F['actuator_biasprm'][:, :, 1] = -on

    def body(s):
        w, x, y, z = s.qpos[:, 3:7].unbind(1); return torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).view(-1, 3, 3)

    def look(s):
        """the point cloud of env.py: n x P x 3 and which are valid"""
        R = s.body(); eye = s.qpos[:, :3] + R @ torch.tensor([0, brain.LENS[0], brain.LENS[2]], device=s.dev, dtype=torch.float32); d = torch.stack([s.ray[:, 0], s.ray[:, 2], -s.ray[:, 1]], 1) @ R.transpose(1, 2); out = []
        for e, u in zip(eye.split(256), d.split(256)):
            P = e[:, None, None] + u[:, :, None] * s.along[None, None, :, None]; gap = P[..., 2] - s.height(P[..., 0], P[..., 1]); under = gap < 0; k = under.int().argmax(2).clamp(min=1); hit = under.any(2) & (gap[:, :, 0] > 0); g0, g1 = gap.gather(2, k[..., None] - 1)[..., 0], gap.gather(2, k[..., None])[..., 0]; out.append((s.along[k - 1] + (s.along[k] - s.along[k - 1]) * g0 / (g0 - g1), hit))
        z, hit = (torch.cat(x) for x in zip(*out)); z = torch.where(hit, z, 0.); z = (z * (1 + s.noise[:, None] * torch.randn(z.shape, device=s.dev, generator=s.g)) / .009).round() * .009
        return s.ray * z[..., None], hit & (torch.rand(z.shape, device=s.dev, generator=s.g) >= s.lost[:, None]) & (z > .05) & (s.blind[:, None] < .5)

    def observe(s): return s.senses.inputs(s.want)
    def observe_of(s, who):
        """the first inputs of robots that start again, while the others are between two decisions"""
        S = s.senses; kept = S.moving.clone(), S.turn.clone(), S.astray.clone(), S.gyro, S.accel, S.feet; S.gyro, S.accel, S.feet = [], [], []; x = S.inputs(s.want); S.gyro, S.accel, S.feet = kept[3:]
        S.moving, S.turn, S.astray = torch.where(who, S.moving, kept[0]), torch.where(who, S.turn, kept[1]), torch.where(who, S.astray, kept[2]); return x
    def privileged(s): return torch.cat([s.vel * 8, s.mean * 8, s.level[s.piece][:, None], s.friction[:, None], s.fsr.clamp(max=2.)], 1)

    def twenty(s, fields, gait):
        """20 ms: physics, the robot's sensors, its own code, and the command it gets for the next 20 ms"""
        samples = []
        for _ in range(4):
            if s.graph: wp.capture_launch(s.graph)
            else:
                with wp.ScopedDevice(s.device): mjw.step(s.m, s.d); mjw.step(s.m, s.d)
            samples.append(s.data[:, s.pick].clone())
        x = torch.stack(samples, 1); s.fsr = x[:, -1, 6:]; noise = torch.tensor([one.sys.modules['core'].ACCEL_NOISE] * 3 + [one.sys.modules['core'].GYRO_NOISE] * 3, device=s.dev); x = torch.cat([x[..., :6] + s.bias[:, None] + noise * torch.randn(s.n, 4, 6, device=s.dev, generator=s.g), x[..., 6:]], 2)
        x = x.nan_to_num(0., 0., 0.).contiguous().cpu().numpy(); c = s._command(fields); gait = gait.to(torch.uint8).cpu().numpy(); p = lambda a: s.ffi.from_buffer({'float32': 'float[]', 'uint8': 'uint8_t[]', 'uint32': 'uint32_t[]'}[a.dtype.name], a)
        s.C.batch_twenty(s.n, s.robots, s.atts, p(s.load), p(s.ms), p(x), p(c), p(gait), p(s.q), p(s.legs), p(s.seen), p(s.mode), p(s.refused)); s.ctrl[:] = torch.from_numpy(s.q).to(s.dev); s._servos()
        o = torch.from_numpy(s.seen).to(s.dev); S = s.senses; rx, ry, g, a, v = o[:, 0], o[:, 1], o[:, 2:5], o[:, 5:8], o[:, 8:11]; S.v = torch.stack([v[:, 1], -v[:, 0], v[:, 2]], 1); S.height = o[:, 11].clone(); S.imu(ry.clone(), -rx, torch.stack([g[:, 1], -g[:, 0], g[:, 2]], 1), torch.stack([a[:, 1], -a[:, 0], a[:, 2]], 1)); S.feet.append(o[:, 12:].clone())

    def _command(s, f): return torch.stack([-f[:, 1], f[:, 0], f[:, 2], f[:, 3], -f[:, 5], f[:, 4], f[:, 6], f[:, 7], f[:, 8]], 1).contiguous().cpu().numpy()       # base_forward to the CAD frame

    def step(s, a, gait):
        new = torch.cat([a.clamp(-1, 1), torch.nn.functional.one_hot(gait, 3).float()], 1); f, g = settings(a, gait, s.want, s.senses.astray); fresh = s.old_gait < 0; old = torch.where(fresh[:, None], f, s.old); old_g = torch.where(fresh, g, s.old_gait); s.old, s.old_gait = f, g
        now = s._command(torch.where((s.late > 0)[:, None], old, f)); gn = torch.where(s.late > 0, old_g, g).to(torch.uint8).cpu().numpy()               # the first 20 ms are under way when the answer comes
        s.C.batch_command(s.n, s.robots, s.ffi.from_buffer('float[]', now), s.ffi.from_buffer('uint8_t[]', gn), s.ffi.from_buffer('uint32_t[]', s.ms))
        p0, R = s.qpos[:, :2].clone(), s.body(); h0 = torch.atan2(R[:, 1, 0], R[:, 0, 0]); tilt = shake = touch = load = refused = 0.
        for i in range(10):
            use = (s.late > i + 1)[:, None]; s.twenty(torch.where(use, old, f), torch.where(use[:, 0], old_g, g)); R = s.body(); lean = torch.rad2deg(R[:, 2, 2].clamp(-1, 1).acos()); tilt = tilt + lean ** 2; shake = shake + s.qvel[:, 3] ** 2 + s.qvel[:, 4] ** 2; load = load + (s.force.abs() / s.stall).amax(1); refused = refused + torch.from_numpy(s.refused).to(s.dev).float()
            geom, world, count = s.contacts; n = int(count[0]); G = geom[:n].long(); bad = ~s.fine[G].all(1); touch = touch + torch.zeros(s.n, device=s.dev).index_put_((world[:n][bad].long(),), torch.ones((), device=s.dev))
        s.senses.cloud(*s.look()); turned = torch.atan2(R[:, 1, 0], R[:, 0, 0]) - h0; turned = torch.atan2(turned.sin(), turned.cos()); m = h0 + turned / 2; d = (s.qpos[:, :2] - p0) / .2; s.vel = torch.stack([-d[:, 0] * m.sin() + d[:, 1] * m.cos(), -(d[:, 0] * m.cos() + d[:, 1] * m.sin()), turned / .2], 1); w = s.want
        tilt, shake, touch, load, refused = (tilt / 10).sqrt(), (shake / 10).sqrt(), touch / 10, load / 10, refused / 10; s.mean = .8 * s.mean + .2 * s.vel; speed = w[:, :2].norm(dim=1); off = (s.mean[:, :2] - w[:, :2]).norm(dim=1); go = speed > .01; sq = (speed ** 2).clamp(min=1e-6)
        along = torch.where(go, (s.mean[:, :2] * w[:, :2]).sum(1) / sq, 1 - off / .05); aside = torch.where(go, (s.mean[:, 0] * w[:, 1] - s.mean[:, 1] * w[:, 0]).abs() / sq, 0.); mode = torch.from_numpy(s.mode).to(s.dev); broken = ~s.qpos.isfinite().all(1) | ~s.qvel.isfinite().all(1); fallen = ~((mode == s.C.TC_STANDING) | (mode == s.C.TC_WALKING)) | (lean > 35) | broken
        reward = 2.0 * along.clamp(-.5, 1) - (along - 1.1).clamp(min=0) - .5 * aside.clamp(max=1) + .4 * (-((s.mean[:, 2] - w[:, 2]) / .15) ** 2).exp() - .25 * (tilt / 4).clamp(max=3) ** 2 - .5 * shake.clamp(max=2) - .6 * touch - .3 * load - .2 * refused \
            - .02 * ((new[:, :brain.CONTINUOUS] - s.before[:, :brain.CONTINUOUS]) ** 2).sum(1) - .1 * (new[:, brain.CONTINUOUS:] != s.before[:, brain.CONTINUOUS:]).any(1) - 30 * fallen
        reward = torch.where(broken, -30., reward); s.info = dict(tilt=tilt, shake=shake, load=load, touch=touch, along=torch.where(go, (s.vel[:, :2] * w[:, :2]).sum(1) / sq, math.nan)); s.before = new; s.senses.last = new.clone(); s.t += 1; s.way += torch.where(go, (s.vel[:, :2] * w[:, :2]).sum(1) / speed.clamp(min=1e-3) * .2, 0.); over = s.t >= s.left
        s.score.index_reduce_(0, s.piece, torch.where(go, along.clamp(0, 1), s.score[s.piece]).nan_to_num(0.) * .02 + s.score[s.piece] * .98, 'mean', include_self=False) if not s.judge else None
        s._wish(); x = s.observe().nan_to_num(0.); extra = s.privileged().nan_to_num(0.); return x, reward, fallen, over & ~fallen, extra
