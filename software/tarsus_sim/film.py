#!/usr/bin/env python3
"""Films Tarsus going by itself: the robot, what its camera recognises, and the map it draws. What it shows is simulated.

    python3 film.py                                            guide.mp4: finds the ball in the parlour and comes back
    python3 film.py --world flat --person --do follow --seconds 60

The app's own code drives (../tarsus_lair/guide.py), live over the network, as with the real robot. Needs onnxruntime, pillow and ffmpeg.
"""
import argparse, io, math, pathlib, shutil, socket, subprocess, sys, threading, time
from core import HERE, SimRobot, worlds
from robot import Networked, run
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont
import rosz, places, sight                                      # robot.py has added ../tarsus_lair to the path
from guide import Guide
from pilot import Pilot

W, H, SIDE, FPS = 1200, 1080, 720, 25
FONT = str(HERE.parent / 'tarsus_lair/fonts/B612-Bold.ttf'); BIG, SMALL = ImageFont.truetype(FONT, 34), ImageFont.truetype(FONT, 22)
AMBER, STEEL, SHELL, DEEP = (255, 122, 26), (207, 216, 220), (55, 71, 79), (33, 43, 49)


def port():
    with socket.socket() as s: s.bind(('127.0.0.1', 0)); return s.getsockname()[1]


def record(sim, tasks, most):
    """does the tasks in real time, and notes everything 25 times a second"""
    rosz.GROUP = f'224.0.0.224:{port()}'; at = f'127.0.0.1:{port()}'; router = rosz.ZenohLink(listen=at); net = Networked(sim, at); net.start(); threading.Thread(target=run, args=(sim, net), daemon=True).start(); p = Pilot(rosz.ZenohLink(at)); p.guide = g = Guide(); film = []
    def until(f, seconds=20):
        end = time.monotonic() + seconds
        while not f():
            if time.monotonic() > end: raise SystemExit('the simulated robot did not get ready')
            time.sleep(.05)
    until(lambda: p.connected and p.depth_n); p.learn_scale()
    for what, mode in (('arm', 'seated'), ('stand', 'standing')): until(lambda: p.ask(what)[0]); until(lambda: p.mode == mode)
    time.sleep(1); start = time.monotonic(); n, plan, title, hold = None, list(tasks), '', 0.
    while time.monotonic() - start < most:
        now = time.monotonic()
        if n is None or not g.job:
            if n is not None and not hold: hold = now + 1.5; title = g.result; print(f'{now - start:.0f} s: {title}', flush=True)
            if now >= hold:
                if not plan: break
                t = plan.pop(0).split(); print('asked:', *t, flush=True); n = g.start(t[0], *(float(v) if v.lstrip('-').replace('.', '', 1).isdigit() else v for v in ([sight.known(' '.join(t[1:])) or ' '.join(t[1:])] if t[0] == 'find' else t[1:]))); hold = 0.; title = 'Asked to: ' + ' '.join(t)
        with sim.lock: q, mocap = sim.d.qpos.copy(), (sim.d.mocap_pos.copy(), sim.d.mocap_quat.copy())
        with g.lock: film.append((q, mocap, p.jpeg, list(g.now_seen), g.map.sure, g.pose, list(g.path), [dict(t) for t in g.known()], title, now - start))
        time.sleep(max(0, start + len(film) / FPS - time.monotonic()))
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


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); p.add_argument('--world', default='parlour'); p.add_argument('--person', action='store_true'); p.add_argument('--seed', type=int, default=0); p.add_argument('--ball', type=float, nargs=2, help='in the parlour: put the ball here instead, metres to the right and ahead')
    p.add_argument('--do', action='append', help="'find ball', home, explore, follow, 'go 1 0.5'; may be given more than once"); p.add_argument('--seconds', type=float, default=180); p.add_argument('--out', default='guide.mp4'); p.add_argument('--fast', type=int, default=1, help='2 shows it at double speed'); p.add_argument('--still', type=float, help='only a picture of this second'); o = p.parse_args()
    sim = SimRobot(o.world, seed=o.seed, change=worlds.person if o.person else None)
    if o.ball: k = sim.m.jnt_qposadr[sim.m.body_jntadr[sim.m.geom_bodyid[-1]]]; sim.d.qpos[k:k + 2] = o.ball             # the last thing in the parlour
    film = record(sim, o.do or ['find ball', 'home'], o.seconds); known = np.argwhere(film[-1][4] != 0); box = known.min(0) - 2, known.max(0) + 3
    m = sim.m; m.vis.global_.offwidth, m.vis.global_.offheight = W, H; d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 1.35, -42, 90; look = None
    frames = film[::o.fast] if o.still is None else [film[min(len(film) - 1, int(o.still * FPS))]]
    if o.still is None: pipe = subprocess.Popen([shutil.which('ffmpeg') or sys.exit('needs ffmpeg'), '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W + SIDE}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '23', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', o.out], stdin=subprocess.PIPE)
    for q, mocap, jpeg, seen, sure, at, path, things, title, t in frames:
        d.qpos[:] = q; d.mocap_pos[:], d.mocap_quat[:] = mocap; mujoco.mj_forward(m, d); look = q[:3].copy() if look is None else look + .06 * (q[:3] - look); cam.lookat[:] = look + [0, .12, 0]; r.update_scene(d, cam); page = Image.new('RGB', (W + SIDE, H), DEEP); page.paste(Image.fromarray(r.render()), (0, 0))
        page.paste(eye(jpeg, seen), (W, 0)); page.paste(chart(sure, at, path, things, box), (W, H // 2)); g = ImageDraw.Draw(page); g.rectangle((0, 0, W, 64), fill=DEEP); g.text((24, 12), title, font=BIG, fill=AMBER); s = f'simulation, {"real" if o.fast == 1 else f"{o.fast} x"} speed, {t:.0f} s'; g.text((W - 24 - g.textlength(s, SMALL), 20), s, font=SMALL, fill=STEEL); g.line((W, 0, W, H), fill=STEEL, width=3); g.line((W, H // 2, W + SIDE, H // 2), fill=STEEL, width=3)
        if o.still is None: pipe.stdin.write(page.tobytes())
        else: page.save(pathlib.Path(o.out).with_suffix('.png'))
    if o.still is None: pipe.stdin.close(); assert pipe.wait() == 0
    print(len(film) / FPS, 's filmed')


if __name__ == '__main__': main()
