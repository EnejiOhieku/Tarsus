#!/usr/bin/env python3
"""Films the usual gait and the network side by side in MuJoCo, on the same ground with the same command.

    python3 video.py                                     runs/walk.mp4, one scene for each kind of ground
    python3 video.py --kinds steps rubble --level 1.0 --seconds 14 --policy runs/walk/policy.npz

Needs pillow and imageio-ffmpeg (or ffmpeg). What it shows is simulated.
"""
import argparse, math, pathlib, shutil, subprocess
import env as world
import mujoco, numpy as np
from PIL import Image, ImageDraw, ImageFont
from env import HERE, Env, brain, terrain
from evaluate import POLICY

W, H, FPS = 960, 1080, 25                       # each half
FONT = str(HERE.parent / 'tarsus_lair/fonts/B612-Bold.ttf'); BIG, SMALL = ImageFont.truetype(FONT, 38), ImageFont.truetype(FONT, 25)
AMBER, STEEL, DEEP = (255, 122, 26), (207, 216, 220), (33, 43, 49); NAMES = {1: 'tripod', 2: 'ripple', 3: 'wave'}


def walk(env, net, kind, level, seed, seconds, speed):
    """every 40 ms: where everything is, and what was commanded"""
    x = env.reset(kind, level, (speed, 0, 0), seconds, seed); film, n, twenty, over, fell = [], 0, type(env.r).twenty, False, False
    def filmed():
        nonlocal n
        twenty(env.r); n += 1
        if n % 2 == 0: film.append((env.r.d.qpos.copy(), env.command))
    env.r.twenty = filmed; y0 = env.r.position()[1]
    while not (over or fell):
        if net: a, g = net(x); x, _, fell, over = env.step(a, g)
        else: x, _, fell, over = env.step(fields=dict(vx=speed, vy=0, wz=0))
    del env.r.twenty; return film, y0


def main():
    p = argparse.ArgumentParser(); p.add_argument('--policy', default=str(POLICY)); p.add_argument('--out', default=str(HERE / 'runs/walk.mp4')); p.add_argument('--kinds', nargs='+', default=list(terrain.KINDS)); p.add_argument('--level', type=float, default=1.0)
    p.add_argument('--seed', type=int, default=950_000); p.add_argument('--seconds', type=float, default=14); p.add_argument('--speed', type=float, default=.09); p.add_argument('--still', type=float, help='only one picture, this many seconds in'); o = p.parse_args()
    env = Env(0, coarse=False, randomise=False); m = env.r.m; m.vis.global_.offwidth, m.vis.global_.offheight = W, H; d = mujoco.MjData(m); m.mat_texrepeat[m.material('grid').id] = 20; net = brain.Policy(o.policy); pathlib.Path(o.out).parent.mkdir(parents=True, exist_ok=True); pipe = None
    if o.still is None:
        exe = shutil.which('ffmpeg')
        if not exe: import imageio_ffmpeg; exe = imageio_ffmpeg.get_ffmpeg_exe()
        pipe = subprocess.Popen([exe, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{2 * W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-crf', '21', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', o.out], stdin=subprocess.PIPE)
    for i, kind in enumerate(o.kinds):
        films = [walk(env, n, kind, o.level, o.seed + i, o.seconds, o.speed) for n in (None, net)]; terrain.fill(m, env.h); r = mujoco.Renderer(m, H, W); cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = .78, -24, 38; look = np.zeros(2)
        cams = [np.zeros(3), np.zeros(3)]; n = max(len(f) for f, _ in films)
        for k in range(n) if o.still is None else [min(n - 1, int(o.still * FPS))]:
            page = Image.new('RGB', (2 * W, H), DEEP)
            for side, (film, y0) in enumerate(films):
                q, f = film[min(k, len(film) - 1)]; d.qpos[:] = q; mujoco.mj_forward(m, d); at = np.array([q[0], q[1] + .05, q[2] - .02]); cams[side] = at if k == 0 or o.still is not None else cams[side] + .08 * (at - cams[side]); cam.lookat[:] = cams[side]
                r.update_scene(d, cam); page.paste(Image.fromarray(r.render()), (side * W, 0)); g = ImageDraw.Draw(page); left = side * W + 30; asked = o.speed * (k + 1) / FPS
                g.rectangle((side * W, 0, side * W + W, 122), fill=DEEP); g.text((left, 16), ('Usual gait', 'Trained network')[side], font=BIG, fill=AMBER if side else STEEL); g.text((left, 74), f'{100 * (q[1] - y0):.0f} cm walked of {100 * asked:.0f} asked', font=SMALL, fill=STEEL)
                g.rectangle((side * W, H - 62, side * W + W, H), fill=DEEP); g.text((left, H - 46), f'{NAMES[f["gait"]]}, step {1000 * f["step_height"]:.0f} mm, body {1000 * f["height"]:.0f} mm, speed asked for {100 * f["vx"]:.0f} cm/s' if side else 'tripod, step 18 mm, body 66 mm', font=SMALL, fill=STEEL)
            g = ImageDraw.Draw(page); g.line((W, 0, W, H), fill=STEEL, width=3); t = f'{kind.capitalize()}   |   simulation, real speed'; g.text((2 * W - 30 - g.textlength(t, SMALL), 28), t, font=SMALL, fill=STEEL)
            if pipe: pipe.stdin.write(page.tobytes())
            else: page.save(pathlib.Path(o.out).with_suffix('.png'))
        r.close(); print(kind, 'walked, cm:', *(round(100 * float(f[-1][0][1] - y)) for f, y in films), flush=True)
    if pipe: pipe.stdin.close(); assert pipe.wait() == 0


if __name__ == '__main__': main()
