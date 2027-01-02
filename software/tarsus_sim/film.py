#!/usr/bin/env python3
"""Films Tarsus going by itself: the robot, what its camera recognises, and the map it draws. What it shows is simulated.

    python3 film.py                                            guide.mp4: finds the ball in the parlour and comes back
    python3 film.py --world flat --person --do follow --seconds 60
    python3 film.py --world pipeline --do 'inspect 3' --seconds 900 --fast 12            a whole inspection. Where it gets stuck, the film goes slower

The app's own code drives (../tarsus_lair/guide.py), live over the network, as with the real robot. Needs onnxruntime, pillow and ffmpeg.
"""
import argparse, io, math, multiprocessing, os, pathlib, shutil, socket, subprocess, sys, tempfile, threading, time
from core import HERE, SimRobot, worlds
from robot import Networked, run
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont
import rosz, places, sight                                      # robot.py has added ../tarsus_lair to the path
from guide import Guide
from pilot import Pilot

W, H, SIDE, FPS = 1200, 1080, 720, 25
SLOW = 2                # times the real speed, at most, while it gets free
AWAY = 1.35             # m from the camera to the robot
FONT = str(HERE.parent / 'tarsus_lair/fonts/B612-Bold.ttf'); BIG, SMALL = ImageFont.truetype(FONT, 34), ImageFont.truetype(FONT, 22)
AMBER, STEEL, SHELL, DEEP = (255, 122, 26), (207, 216, 220), (55, 71, 79), (33, 43, 49)


def port():
    with socket.socket() as s: s.bind(('127.0.0.1', 0)); return s.getsockname()[1]


def record(sim, tasks, most, fast=1):
    """does the tasks in real time, and keeps what the film will show: every fast-th of 25 pictures a second"""
    rosz.GROUP = f'224.0.0.224:{port()}'; at = f'127.0.0.1:{port()}'; router = rosz.ZenohLink(listen=at); net = Networked(sim, at); net.start(); threading.Thread(target=run, args=(sim, net), daemon=True).start(); p = Pilot(rosz.ZenohLink(at)); p.guide = g = Guide(); film = []
    def until(f, seconds=20):
        end = time.monotonic() + seconds
        while not f():
            if time.monotonic() > end: raise SystemExit('the simulated robot did not get ready')
            time.sleep(.05)
    until(lambda: p.connected and p.depth_n); p.learn_scale()
    for what, mode in (('arm', 'seated'), ('stand', 'standing')): until(lambda: p.ask(what)[0]); until(lambda: p.mode == mode)
    time.sleep(1); start = time.monotonic(); n, plan, title, hold, k, look, trouble = None, list(tasks), '', 0., 0, sim.d.qpos[:3].copy(), -9.
    while time.monotonic() - start < most:
        now = time.monotonic()
        if n is None or not g.job:
            if n is not None and not hold: hold = now + 1.5; title = g.result; print(f'{now - start:.0f} s: {title}', flush=True)
            if now >= hold:
                if not plan: break
                t = plan.pop(0).split(); print('asked:', *t, flush=True); n = g.start(t[0], *(float(v) if v.lstrip('-').replace('.', '', 1).isdigit() else v for v in ([sight.known(' '.join(t[1:])) or ' '.join(t[1:])] if t[0] == 'find' else t[1:]))); hold = 0.; title = 'Asked to: ' + ('inspect this place' if t[0] == 'inspect' else ' '.join(t))
        with sim.lock: q, mocap = sim.d.qpos.copy(), (sim.d.mocap_pos.copy(), sim.d.mocap_quat.copy())
        look = look + .06 * (q[:3] - look)          # the camera follows softly
        if g.rescue or g.task == 'free' or g.watcher.again > 1: trouble = now
        pace = min(fast, SLOW) if now - trouble < 1.2 else fast
        if k % pace == 0:
            with g.lock: film.append((q, mocap, p.jpeg, list(g.now_seen), np.sign(np.where(abs(g.map.sure) > .5, g.map.sure, np.where(g.map.sure < 0, -1, 0))).astype(np.int8), g.pose, list(g.path), [dict(t) for t in g.known()], title, now - start, look, pace, f'Stuck: {g.trouble[1]}' if g.rescue else g.doing, bool(g.rescue), g.air.ppm))
        k += 1; time.sleep(max(0, start + k / FPS - time.monotonic()))
    p.close(); g.close(); net.close(); router.close(); return film


def chart(sure, at, path, things, box):
    lo, hi = box; part = sure[lo[0]:hi[0], lo[1]:hi[1]][::-1, ::-1]; px = np.empty((*part.shape, 3), np.uint8); px[:] = [c // 2 for c in SHELL]; px[part < 0] = [c * 4 // 3 for c in SHELL]; px[part > .5] = STEEL; h = H // 2; k = min(SIDE / part.shape[1], (h - 40) / part.shape[0]); im = Image.new('RGB', (SIDE, h), DEEP)
    big = Image.fromarray(px).resize((round(part.shape[1] * k), round(part.shape[0] * k)), Image.NEAREST); x0, y0 = (SIDE - big.width) // 2, 40; im.paste(big, (x0, y0)); g = ImageDraw.Draw(im); on = lambda x, y: (x0 + k * (hi[1] - y / places.CELL - places.SIDE / 2), y0 + k * (hi[0] - x / places.CELL - places.SIDE / 2))
    if len(path) > 1: g.line([on(*p) for p in path], fill=AMBER, width=4)
    for t in things: x, y = on(t['x'], t['y']); g.ellipse((x - 7, y - 7, x + 7, y + 7), fill=AMBER); g.text((x + 11, y - 13), t['name'], font=SMALL, fill=(255, 255, 255), stroke_width=2, stroke_fill=DEEP)
    g.polygon([on(*places.ahead(at, *p)) for p in ((.17, 0), (-.10, .11), (-.05, 0), (-.10, -.11))], fill=AMBER); g.text((14, 6), 'Map it draws while walking', font=SMALL, fill=STEEL); return im


def eye(jpeg, seen):
    im = Image.open(io.BytesIO(jpeg)).convert('RGB').resize((SIDE, H // 2)); g = ImageDraw.Draw(im)
    for t in seen: l, a, r, b = t['box']; g.rectangle((l * SIDE, a * H / 2, r * SIDE, b * H / 2), outline=AMBER, width=4); g.text((l * SIDE + 4, max(34, a * H / 2 - 28)), f"{t['name']} {100 * t['sure']:.0f} %", font=SMALL, fill=AMBER, stroke_width=2, stroke_fill=DEEP)
    g.rectangle((0, 0, SIDE, 34), fill=DEEP); g.text((14, 6), "Robot's camera and what it recognises", font=SMALL, fill=STEEL); return im


def hidden(m, d, look, down):
    """whether something stands between the robot and a camera that looks down at it at this angle"""
    down = math.radians(down); back = np.array([0, -math.cos(down), math.sin(down)]); hit = mujoco.mj_ray(m, d, look + AWAY * back, -back, None, 1, -1, np.zeros(1, np.int32)); return 0 <= hit < AWAY - .35


def angles(m, d, frames):
    """how steeply the camera looks down in each picture. It swings up before something would hide the robot"""
    free = []
    for q, mocap, *_, look, _, _, _, _ in frames:
        d.qpos[:] = q; d.mocap_pos[:], d.mocap_quat[:] = mocap; mujoco.mj_kinematics(m, d); free.append(next((a for a in (42, 55, 68, 80) if not hidden(m, d, look + [0, .12, 0], a)), 42))
    free = [max(free[max(0, i - 12):i + 13]) for i in range(len(free))]; return [np.mean(free[max(0, i - 12):i + 13]) for i in range(len(free))]


def short(g, text, room):
    """as many whole words as fit"""
    if g.textlength(text, SMALL) <= room: return text
    while ' ' in text and g.textlength(text + ' ...', SMALL) > room: text = text.rsplit(' ', 1)[0]
    return text.rstrip(',') + ' ...'


def draw(m, frames, box, use):
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H; d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); cam = mujoco.MjvCamera(); cam.distance, cam.azimuth = AWAY, 90
    for down, (q, mocap, jpeg, seen, sure, at, path, things, title, t, look, pace, doing, stuck, ppm) in zip(angles(m, d, frames), frames):
        d.qpos[:] = q; d.mocap_pos[:], d.mocap_quat[:] = mocap; mujoco.mj_forward(m, d); cam.lookat[:] = look + [0, .12, 0]; cam.elevation = -down; r.update_scene(d, cam); page = Image.new('RGB', (W + SIDE, H), DEEP); page.paste(Image.fromarray(r.render()), (0, 0))
        page.paste(eye(jpeg, seen), (W, 0)); page.paste(chart(sure, at, path, things, box), (W, H // 2)); g = ImageDraw.Draw(page); g.rectangle((0, 0, W, 64), fill=DEEP); g.text((24, 12), title, font=BIG, fill=AMBER)
        g.rectangle((0, H - 52, W, H), fill=AMBER if stuck else DEEP); gas = '' if ppm is None or ppm < 60 else f'gas {ppm:.0f} ppm'; g.text((24, H - 41), short(g, doing, W - 80 - g.textlength(gas, SMALL)), font=SMALL, fill=DEEP if stuck else STEEL); g.text((W - 24 - g.textlength(gas, SMALL), H - 41), gas, font=SMALL, fill=DEEP if stuck else AMBER)
        s = f'simulation, {"real" if pace == 1 else f"{pace} x"} speed, {int(t) // 60}:{int(t) % 60:02d}'; g.text((W - 24 - g.textlength(s, SMALL), 20), s, font=SMALL, fill=STEEL); g.line((W, 0, W, H), fill=STEEL, width=3); g.line((W, H // 2, W + SIDE, H // 2), fill=STEEL, width=3); use(page)


def part(world, seed, person, frames, name, box, exe):
    """one piece of the film, in a process of its own"""
    pipe = subprocess.Popen([exe, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W + SIDE}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '23', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', name], stdin=subprocess.PIPE)
    draw(SimRobot(world, seed=seed, change=worlds.person if person else None).m, frames, box, lambda page: pipe.stdin.write(page.tobytes())); pipe.stdin.close(); assert pipe.wait() == 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('--world', default='parlour'); p.add_argument('--person', action='store_true'); p.add_argument('--seed', type=int, default=0); p.add_argument('--ball', type=float, nargs=2, help='in the parlour: put the ball here instead, metres to the right and ahead')
    p.add_argument('--do', action='append', help="'find ball', home, explore, follow, 'go 1 0.5'; may be given more than once"); p.add_argument('--seconds', type=float, default=180); p.add_argument('--out', default='guide.mp4'); p.add_argument('--fast', type=int, default=1, help='2 shows it at double speed'); p.add_argument('--still', type=float, help='only a picture of this second'); o = p.parse_args()
    sim = SimRobot(o.world, seed=o.seed, change=worlds.person if o.person else None)
    if o.ball: k = sim.m.jnt_qposadr[sim.m.body_jntadr[sim.m.geom_bodyid[-1]]]; sim.d.qpos[k:k + 2] = o.ball             # the last thing in the parlour
    film = record(sim, o.do or ['find ball', 'home'], o.seconds, o.fast); known = np.argwhere(film[-1][4] != 0); box = known.min(0) - 2, known.max(0) + 3
    if o.still is not None: draw(sim.m, [f for f in film if f[9] >= o.still][:1], box, lambda page: page.save(pathlib.Path(o.out).with_suffix('.png'))); return
    exe = shutil.which('ffmpeg') or sys.exit('needs ffmpeg'); n = os.cpu_count() or 1; size = math.ceil(len(film) / n)
    with tempfile.TemporaryDirectory() as t:
        parts = [film[i:i + size] for i in range(0, len(film), size)]; names = [f'{t}/{i}.mp4' for i in range(len(parts))]; kids = [multiprocessing.get_context('spawn').Process(target=part, args=(o.world, o.seed, o.person, *x, box, exe)) for x in zip(parts, names)]; [k.start() for k in kids]; [k.join() for k in kids]
        assert all(k.exitcode == 0 for k in kids), 'a part of the film failed'; pathlib.Path(t, 'list').write_text(''.join(f"file '{f}'\n" for f in names)); subprocess.run([exe, '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', f'{t}/list', '-c', 'copy', '-movflags', '+faststart', o.out], check=True)
    print(f'{len(film) / FPS:.0f} s of film for {film[-1][9]:.0f} s')


if __name__ == '__main__': main()
