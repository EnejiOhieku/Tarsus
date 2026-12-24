#!/usr/bin/env python3
"""Drive the Tarsus MuJoCo model live, with the keyboard and an on-screen panel.

python3 teleop.py            open the window
python3 teleop.py --check    test the controller without a window

Hold W S to walk, A D to sidestep, Q E to turn, 0 to 9 for emotes. All keys are listed in the window.
"""
import argparse, itertools, math, sys, time
from concurrent.futures import ProcessPoolExecutor
import mujoco, numpy as np
from gait import DROP, FOOT_R, HIPS, L1, L2, L3, LEGS, LIMITS, MIN_FEMUR_PLUS_TIBIA, TripodGait, Unreachable, leg_ik
from emotes import EMOTES, joints
from stand import Sim, check
from walk import SERVO_DT, Walker

HEIGHT = 0.066
# name: (lowest, highest, default, change per second while a key is held)
SETTINGS = {'speed':  (0.02, 0.20, 0.08, 0.06),     # m/s at full command
            'height': (0.045, 0.095, HEIGHT, 0.03), # body frame above the floor, m
            'yaw':    (-20, 20, 0, 25),             # deg, left is positive
            'pitch':  (-20, 20, 0, 25),             # deg, nose up is positive
            'roll':   (-20, 20, 0, 25)}             # deg, right side down is positive
POSE = ('height', 'yaw', 'pitch', 'roll')
POSE_RATE = np.array([0.05, *np.radians([45, 45, 45])])     # how fast the body follows, m/s and rad/s
TURN_PER_SPEED = 10     # rad/s of turning per m/s of the speed setting, so the feet move about equally fast
TURN_MAX = 1.5
BELLY, CLEARANCE = -0.0362, 0.005       # underside of the body in its own frame, and the gap to keep to the floor
BELLY_CORNERS = np.array([(x * a, y * b, BELLY) for x, y in ((.047, .039), (.045, .066), (.0685, .013)) for a, b in itertools.product((-1, 1), repeat=2)])
HIP_XY = np.array([HIPS[l][:2] for l in LEGS]).T
HIP_DIR = np.array([(math.cos(HIPS[l][2]), math.sin(HIPS[l][2])) for l in LEGS]).T


def rotation(yaw, pitch, roll):
    """body to level frame: roll about +Y, then pitch about +X, then yaw about +Z"""
    (cy, cp, cr), (sy, sp, sr) = np.cos([yaw, pitch, roll]), np.sin([yaw, pitch, roll])
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ [[1, 0, 0], [0, cp, -sp], [0, sp, cp]] @ np.array([[cr, 0, sr], [0, 1, 0], [-sr, 0, cr]])


class PoseGait(TripodGait):
    """The tripod gait with a body that can lean and twist over its feet. It walks in the level frame, so
    'forward' does not change when the body yaws. A command the legs cannot reach is reduced, never sent."""

    def __init__(self):
        super().__init__(height=HEIGHT); self.pose = np.array([HEIGHT, 0, 0, 0]); self.R = np.eye(3)
        self.limited = ''

    def foot(self, leg): return tuple(self.R.T @ super().foot(leg))

    def fits(self, pose, v, samples=20):
        """True if every leg can follow a whole gait cycle at this pose and speed, with the belly off the floor.
        The same sums as foot() and leg_ik(), for all legs and phases at once; --check compares the two"""
        R = rotation(*pose[1:])
        if (BELLY_CORNERS @ R[2]).min() + pose[0] < CLEARANCE: return False
        p, stance, swing = np.arange(samples) / samples, self.duty * self.period, (1 - self.duty) * self.period
        u = np.clip((p - self.duty) / (1 - self.duty), 0, 1)
        t = np.where(p < self.duty, (p / self.duty - 0.5) * stance, stance / 2 + u * swing - self._ease(u) * (stance + swing))[:, None]
        c, s, (x, y) = np.cos(v[2] * t), np.sin(v[2] * t), HIP_XY + self.reach * HIP_DIR
        up = np.broadcast_to((FOOT_R - pose[0] + self.lift * np.sin(np.pi * u) ** 2)[:, None], (samples, 6))
        q = np.stack([c * x + s * y - v[0] * t, -s * x + c * y - v[1] * t, up], -1) @ R       # row vectors: this is R transposed
        dx, dy, h = q[..., 0] - HIP_XY[0], q[..., 1] - HIP_XY[1], q[..., 2] + DROP
        r = np.hypot(dx, dy) - L1; k = (r * r + h * h - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        if np.abs(k).max() > 1: return False
        coxa = np.arctan2(HIP_DIR[0] * dy - HIP_DIR[1] * dx, HIP_DIR[0] * dx + HIP_DIR[1] * dy); tibia = np.arcsin(k)
        femur = (np.arctan2(h, r) - np.arctan2(-L3 * np.cos(tibia), L2 + L3 * k) + np.pi) % (2 * np.pi) - np.pi
        return all(lo <= a.min() and a.max() <= hi for a, (lo, hi) in zip((coxa, femur, tibia), LIMITS)) and (femur + tibia).min() >= MIN_FEMUR_PLUS_TIBIA

    def fits_slowly(self, pose, v, samples=20):
        """fits() by way of the gait and IK code that drives the robot"""
        g = PoseGait(); g.period, g.height, g.R, g.v, g.stepping = self.period, pose[0], rotation(*pose[1:]), list(v), 1.0
        try:
            for i in range(samples):
                g.phase = i / samples
                for leg in LEGS: leg_ik(leg, *g.foot(leg))
        except Unreachable: return False
        return bool((BELLY_CORNERS @ g.R[2]).min() + pose[0] >= CLEARANCE)

    def largest(self, ok):
        """largest share of a change, 0 to 1, that passes ok(share)"""
        if ok(1.0): return 1.0
        lo, hi = 0.0, 1.0
        for _ in range(6):
            mid = (lo + hi) / 2; lo, hi = (mid, hi) if ok(mid) else (lo, mid)
        return lo

    def drive(self, dt, pose, v):
        """one servo update towards a body pose (height, yaw, pitch, roll) and speed (vx, vy, wz)"""
        pose, v, limited = np.array(pose, float), np.array(v, float), []
        # 1. what the legs can reach: the pose first, then as much of the speed as fits at that pose
        k = self.largest(lambda k: self.fits(self.pose + k * (pose - self.pose), (0, 0, 0)))
        if k < 1: pose = self.pose + k * (pose - self.pose); limited.append('pose')
        k = self.largest(lambda k: self.fits(pose, k * v))
        if k < 1: v = k * v; limited.append('speed')
        self.limited = ' and '.join(limited)
        # 2. a faster cycle above 0.12 m/s of foot speed, or the stride gets too long
        foot_speed = math.hypot(v[0], v[1]) + 0.13 * abs(v[2])
        period = min(0.8, max(0.5, 0.8 - (foot_speed - 0.12) * 0.3 / 0.06))
        # 3. move towards all of it at a limited rate, and only through states that fit
        rate = np.array([self.accel, self.accel, self.turn_accel]) * dt; now = np.array(self.v)
        step = now + np.clip(v - now, -rate, rate)
        if not self.fits(self.pose, step): step = now - np.clip(now, -rate, rate)
        nxt = self.pose + np.clip(pose - self.pose, -POSE_RATE * dt, POSE_RATE * dt)
        if self.fits(nxt, step): self.pose, self.height, self.R = nxt, nxt[0], rotation(*nxt[1:])
        old = self.period; self.period += max(-0.3 * dt, min(0.3 * dt, period - self.period))
        if self.period > old and not self.fits(self.pose, step): self.period = old
        self.v = list(step)
        return self.update(dt, *step)       # already at this speed, so its own ramp does nothing


class Teleop:
    """Settings, command and simulation, without any window."""

    def __init__(self): self.sim = Sim(); self.restart()

    def restart(self):
        self.set = {k: s[2] for k, s in SETTINGS.items()}; self.command = np.zeros(3); self.due = 0.0; self.path = []
        self.w = Walker(self.sim); self.w.g = self.g = PoseGait(); self.load = np.zeros(18); self.fell = False
        self.emote = self.queued = None; self.clock, self.fade = 0.0, 1.0

    def change(self, name, value):
        lo, hi, *_ = SETTINGS[name]; self.set[name] = min(hi, max(lo, value))

    def level(self):
        for k in POSE: self.set[k] = SETTINGS[k][2]

    def play(self, i):
        """start emote i once the robot stands level; the same one again stops it"""
        if self.emote == i or self.queued == i: self.stop()
        else: self.queued = i; self.level()

    def stop(self):
        self.queued = None
        if self.emote is not None: self.fade = min(self.fade, 0.999)     # below 1: fading out

    def act(self):
        """the next joint targets of the emote, or None when there is none to play"""
        if self.emote is None:
            still = self.g.stepping == 0 and not any(self.g.v) and np.abs(self.g.pose - [HEIGHT, 0, 0, 0]).max() < 1e-9
            if self.queued is None or not still: return None
            self.emote, self.queued, self.clock, self.fade = self.queued, None, 0.0, 1.0
        *_, move, length = EMOTES[self.emote]; self.clock += SERVO_DT
        if self.fade < 1 or self.queued is not None: self.fade -= SERVO_DT / 0.5
        if self.clock >= length or self.fade <= 0: self.emote = None; return None
        k = self.fade * self.fade * (3 - 2 * self.fade); body, legs = move(self.clock)
        return joints(self.g, [k * a for a in body], {l: (k * share, *q) for l, (share, *q) in legs.items()}, rotation, leg_ik)

    def tick(self):
        """20 ms: one servo update and the physics up to the next one"""
        s = self.sim; speed = self.set['speed']; x, y, turn = self.command; n = max(1.0, math.hypot(x, y))
        v = np.array([x / n * speed, y / n * speed, turn * min(TURN_MAX, speed * TURN_PER_SPEED)])
        if turn and (x or y): v *= 0.6      # walking and turning at once add up at the feet
        pose = [self.set['height'], *(math.radians(self.set[k]) for k in POSE[1:])]
        if v.any(): self.stop()     # walking always wins
        if self.queued is not None or self.emote is not None: v[:] = 0; pose = [HEIGHT, 0, 0, 0]
        try:
            q = self.act(); s.d.ctrl[:] = self.g.drive(SERVO_DT, pose, v) if q is None else q
        except Unreachable: self.g.limited = 'pose'     # keep the last targets
        for _ in range(round(SERVO_DT / s.m.opt.timestep)): mujoco.mj_step(s.m, s.d)
        self.load += 0.1 * (np.abs(s.d.actuator_force) / s.stall - self.load)       # 0.2 s average
        self.path = (self.path + [(s.d.time, *s.d.qpos[:2], self.w.yaw())])[-41:]
        self.fell = self.fell or s.tilt() > 60

    def measured(self):
        """simulated speed (m/s) and turn rate (rad/s) over the last 0.8 s"""
        if len(self.path) < 2: return 0.0, 0.0
        a, b = self.path[0], self.path[-1]; t = b[0] - a[0]
        return math.hypot(b[1] - a[1], b[2] - a[2]) / t, math.remainder(b[3] - a[3], 2 * math.pi) / t


class App:
    HELP = (('W S', 'walk forward, back'), ('A D', 'sidestep left, right'), ('Q E', 'turn left, right'), ('- =', 'walking speed'),
            ('R F', 'body up, down'), ('Z X', 'yaw left, right'), ('Up Down', 'pitch nose up, down'), ('Left Right', 'roll'),
            ('Mouse', 'drag a slider or the view'), ('Space', 'level, stop an emote'), ('Backspace', 'restart'), ('C', 'camera: chase, free, robot'), ('H', 'hide the panel'), ('Esc', 'quit'))
    EMOTE_KEYS = ''.join(e[0] for e in EMOTES)
    CAMERAS = ('chase', 'free', 'robot')
    INK, DIM, ACCENT, WARN = (.93, .95, .97), (.62, .68, .74), (1., .757, .027), (1., .45, .35)

    def __init__(self, visible=True):
        import glfw
        self.glfw = g = glfw
        if not g.init(): raise SystemExit('Could not open a window: is there a display?')
        g.window_hint(g.SAMPLES, 4); g.window_hint(g.VISIBLE, visible); g.window_hint(g.SCALE_TO_MONITOR, True)
        self.win = g.create_window(1280, 800, 'Tarsus teleop (simulation)', None, None)
        if not self.win: g.terminate(); raise SystemExit('Could not open an OpenGL window')
        g.make_context_current(self.win); g.swap_interval(0)     # run() paces itself: waiting for the screen blocks on Wayland while the window is covered
        self.scale = max(1.0, g.get_window_content_scale(self.win)[0])
        self.t = Teleop(); m = self.t.sim.m; m.geom('floor').size[:2] = 0       # draw the floor without an edge
        self.scene = mujoco.MjvScene(m, 5000); self.opt = mujoco.MjvOption(); self.cam = mujoco.MjvCamera()
        fonts = (100, 150, 200, 250, 300); self.con = mujoco.MjrContext(m, min(fonts, key=lambda f: abs(f - 100 * self.scale)))
        self.keys, self.grab, self.drag, self.mouse, self.show, self.view = set(), None, None, (0, 0), True, 'chase'
        self.cam.distance, self.cam.elevation, self.cam.azimuth, self.cam.lookat[:] = 0.75, -28, 90, [0, 0, .04]; self.offset = 0.0
        self.sliders, self.buttons = {}, []
        g.set_key_callback(self.win, self.on_key); g.set_mouse_button_callback(self.win, self.on_button)
        g.set_cursor_pos_callback(self.win, self.on_move); g.set_scroll_callback(self.win, self.on_scroll)
        g.set_window_focus_callback(self.win, lambda w, on: on or self.keys.clear())        # never keep walking in the background

    # input
    def on_key(self, win, key, scancode, action, mods):
        g = self.glfw
        if action == g.RELEASE: self.keys.discard(key)
        if action != g.PRESS: return
        self.keys.add(key)
        if key == g.KEY_ESCAPE: g.set_window_should_close(win, True)
        elif key == g.KEY_SPACE: self.t.level(); self.t.stop()
        elif chr(key) in self.EMOTE_KEYS if key < 128 else False: self.t.play(self.EMOTE_KEYS.index(chr(key)))
        elif key == g.KEY_BACKSPACE: self.t.restart(); self.offset = 0.0
        elif key == g.KEY_H: self.show = not self.show
        elif key == g.KEY_C: self.view = self.CAMERAS[(self.CAMERAS.index(self.view) + 1) % 3]

    def pixel(self, x, y):
        """cursor position to framebuffer pixels, origin at the bottom left"""
        (w, h), (fw, fh) = self.glfw.get_window_size(self.win), self.glfw.get_framebuffer_size(self.win)
        return x * fw / w, fh - y * fh / h

    def on_button(self, win, button, action, mods):
        g = self.glfw
        if action == g.RELEASE: self.grab = self.drag = None; return
        x, y = self.pixel(*g.get_cursor_pos(win)); self.mouse = x, y
        hit = next((k for k, (x0, y0, w, h) in self.sliders.items() if x0 <= x <= x0 + w and y0 <= y <= y0 + h), None) if self.show else None
        push = next((i for i, (x0, y0, w, h) in enumerate(self.buttons) if x0 <= x <= x0 + w and y0 <= y <= y0 + h), None) if self.show else None
        if push is not None: self.t.play(push); return
        if hit and button == g.MOUSE_BUTTON_RIGHT: self.t.change(hit, SETTINGS[hit][2])
        elif hit: self.grab = hit; self.slide(x)
        else: self.drag = button

    def slide(self, x):
        x0, _, w, _ = self.sliders[self.grab]; lo, hi, *_ = SETTINGS[self.grab]
        self.t.change(self.grab, lo + (x - x0) / w * (hi - lo))

    def on_move(self, win, x, y):
        x, y = self.pixel(x, y); dx, dy = x - self.mouse[0], y - self.mouse[1]; self.mouse = x, y
        if self.grab: self.slide(x)
        elif self.drag is not None:
            self.offset -= 0.3 * dx / self.scale; self.cam.elevation = min(-3, max(-89, self.cam.elevation + 0.3 * dy / self.scale))

    def on_scroll(self, win, dx, dy): self.cam.distance = min(4, max(0.25, self.cam.distance * 0.9 ** dy))

    def held(self, dt):
        """held keys to a walking command and changes of the settings"""
        g, t = self.glfw, self.t
        def axis(plus, minus): return (plus in self.keys) - (minus in self.keys)
        t.command[:] = axis(g.KEY_D, g.KEY_A), axis(g.KEY_W, g.KEY_S), axis(g.KEY_Q, g.KEY_E)
        for name, plus, minus in (('speed', g.KEY_EQUAL, g.KEY_MINUS), ('height', g.KEY_R, g.KEY_F), ('yaw', g.KEY_Z, g.KEY_X),
                                  ('pitch', g.KEY_UP, g.KEY_DOWN), ('roll', g.KEY_RIGHT, g.KEY_LEFT)):
            if axis(plus, minus): t.change(name, t.set[name] + axis(plus, minus) * SETTINGS[name][3] * dt)

    # drawing
    def draw(self, dt):
        g, t, d = self.glfw, self.t, self.t.sim.d; w, h = g.get_framebuffer_size(self.win); full = mujoco.MjrRect(0, 0, w, h)
        if not w or not h: return
        k = min(1, 6 * dt); self.cam.lookat[:2] += k * (d.qpos[:2] - self.cam.lookat[:2])
        # chase keeps the camera behind the robot; free leaves it where it is. Dragging works in both
        aim = self.offset + 90 + (math.degrees(t.w.yaw()) if self.view == 'chase' else 0)
        if self.view == 'free' and self.was == 'chase': self.offset += self.cam.azimuth - aim; aim = self.cam.azimuth
        if self.view == 'chase' and self.was != 'chase': self.offset = 0.0; aim = 90 + math.degrees(t.w.yaw())
        self.was = self.view; self.cam.azimuth += (k if self.drag is None else 1) * math.remainder(aim - self.cam.azimuth, 360)
        cam = self.cam
        if self.view == 'robot': cam = mujoco.MjvCamera(); cam.type, cam.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, t.sim.m.camera('ov2640').id
        mujoco.mjv_updateScene(t.sim.m, d, self.opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, self.scene); mujoco.mjr_render(full, self.scene, self.con)
        if self.show: self.panel(h)
        note = 'Fell over. Press Backspace to restart' if t.fell else f'At the limit of the legs: {t.g.limited} reduced' if t.g.limited else ''
        if note: mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_BIG, mujoco.mjtGridPos.mjGRID_BOTTOM, full, note, '', self.con)
    was = 'chase'

    def text(self, x, y, s, color, right=False):
        font = mujoco.mjtFont.mjFONT_NORMAL
        if right: x -= sum(self.con.charWidth[ord(c)] for c in s)
        self.labels.append((font, s, x, y, color))

    def panel(self, h):
        t, u = self.t, self.scale; pad, width, row = 16 * u, 330 * u, 40 * u; self.labels = []
        def box(x, y, w, hh, *c): mujoco.mjr_rectangle(mujoco.MjrRect(round(x), round(y), max(1, round(w)), max(1, round(hh))), *c)
        line = 21 * u; tall = pad * 2 + row * 5 + line * (len(self.HELP) + 5); x0, y = pad, h - pad
        box(x0, y - tall, width, tall, .09, .11, .14, .86); x, w = x0 + pad, width - 2 * pad; y -= pad
        got = {'height': t.g.pose[0], **{k: math.degrees(a) for k, a in zip(POSE[1:], t.g.pose[1:])}}
        for name, (lo, hi, default, _) in SETTINGS.items():
            v = t.set[name]; deg = name in POSE[1:]
            self.text(x, y - 14 * u, name.capitalize(), self.INK)
            self.text(x + w, y - 14 * u, f'{v:+.0f} deg' if deg else f'{v:.2f} m/s' if name == 'speed' else f'{1e3 * v:.0f} mm', self.ACCENT, True)
            y0 = y - 27 * u; f = (v - lo) / (hi - lo); mid = (default - lo) / (hi - lo)
            box(x, y0, w, 5 * u, .27, .31, .36, 1); box(x + min(f, mid) * w, y0, abs(f - mid) * w, 5 * u, *self.ACCENT, 1)
            if name in got: box(x + min(1, max(0, (got[name] - lo) / (hi - lo))) * w - u, y0 - 3 * u, 2 * u, 11 * u, .6, .8, 1, 1)    # where the body is now
            box(x + f * w - 4 * u, y0 - 5 * u, 8 * u, 15 * u, *self.INK, 1); self.sliders[name] = (x, y0 - 8 * u, w, 21 * u); y -= row
        speed, turn = t.measured(); worst = t.load.max(); y -= line
        for a, b, c in (('Simulated speed', f'{speed:.2f} m/s', self.INK), ('Simulated turning', f'{math.degrees(turn):+.0f} deg/s', self.INK),
                        ('Hardest-worked servo', f'{100 * worst:.0f}% of stall', self.WARN if worst > .8 else self.INK), ('Camera', self.view, self.INK)):
            self.text(x, y, a, self.DIM); self.text(x + w, y, b, c, True); y -= line
        y -= line / 2
        for a, b in self.HELP: self.text(x, y, a, self.ACCENT); self.text(x + 100 * u, y, b, self.DIM); y -= line
        vw, vh = self.glfw.get_framebuffer_size(self.win); width, line = 190 * u, 26 * u; self.buttons = []
        tall = line * (len(EMOTES) + 1) + 1.5 * pad; x, y = vw - pad - width, h - pad; box(x, y - tall, width, tall, .09, .11, .14, .86)
        y -= pad / 2 + line; self.text(x + pad, y + 8 * u, 'Emotes', self.DIM)
        for i, (key, name, _, length) in enumerate(EMOTES):
            y -= line; on = i == t.emote; self.buttons.append((x, y, width, line))
            if on or i == t.queued: box(x + 6 * u, y + u, width - 12 * u, line - 2 * u, .27, .31, .36, 1)
            if on: box(x + 6 * u, y + u, (width - 12 * u) * min(1, t.clock / length), 3 * u, *self.ACCENT, 1)       # progress
            self.text(x + pad, y + 8 * u, key, self.ACCENT); self.text(x + pad + 24 * u, y + 8 * u, name, self.INK if on else self.DIM)
        mujoco.mjr_rectangle(mujoco.MjrRect(0, 0, vw, vh), 0, 0, 0, 0)     # text is placed as a share of the last viewport
        for font, s, lx, ly, c in self.labels: mujoco.mjr_text(font, s, self.con, lx / vw, ly / vh, *c)

    def step(self, dt):
        """one frame: input, as many servo updates as real time asks for, picture"""
        self.held(dt); self.t.due = min(self.t.due + dt, 0.1)       # after a hiccup, slow down instead of racing to catch up
        while self.t.due >= SERVO_DT: self.t.tick(); self.t.due -= SERVO_DT
        self.draw(dt)

    def run(self):
        g = self.glfw; last = time.perf_counter()
        while not g.window_should_close(self.win):
            g.poll_events(); now = time.perf_counter(); self.step(min(now - last, 0.1)); last = now; g.swap_buffers(self.win)
            time.sleep(max(0, now + 1 / 60 - time.perf_counter()))
        g.terminate()


def run(t, seconds):
    bad = set()
    for _ in range(round(seconds / SERVO_DT)): t.tick(); bad |= t.sim.contacts()[1]
    return bad


def trial(settings, command, seconds):
    """drive with fixed settings; returns plain numbers so it can run in another process"""
    t = Teleop(); t.command[:] = command
    for k, v in settings.items(): t.change(k, v)
    bad = run(t, seconds); R = t.sim.d.body('base_link').xmat.reshape(3, 3)
    angles = np.degrees([math.atan2(-R[0, 1], R[1, 1]), math.asin(R[2, 1]), math.atan2(-R[2, 0], R[2, 2])])
    return dict(v=t.measured(), z=t.sim.d.qpos[2], angles=angles, ok=not bad and not t.fell, limited=t.g.limited, period=t.g.period)


def random_trial(seed, seconds=30):
    """new random keys and settings every 0.8 s, then let go"""
    rng = np.random.default_rng(seed); t = Teleop(); low, wide, bad, slow = 9.0, 0.0, set(), []
    for i in range(round(seconds / SERVO_DT)):
        if i % 40 == 0:
            t.command[:] = rng.integers(-1, 2, 3)
            for k, (lo, hi, *_) in SETTINGS.items(): t.change(k, rng.uniform(lo, hi))
        t0 = time.perf_counter(); t.tick(); slow.append(time.perf_counter() - t0)
        q = t.sim.d.ctrl.reshape(6, 3); low = min(low, (q[:, 1] + q[:, 2]).min()); wide = max(wide, np.abs(q[:, 0]).max()); bad |= t.sim.contacts()[1]
    t.command[:] = 0; t.level(); bad |= run(t, 5)
    rest = np.abs(t.g.pose - [HEIGHT, 0, 0, 0]).max() < 1e-6 and t.g.stepping == 0 and len(t.sim.contacts()[0]) == 6
    return low, wide, bad, t.fell, rest, 1e3 * np.percentile(slow, 99)


def emote_trial(i):
    """play one emote from start to end, then once more and interrupt it by walking"""
    t = Teleop(); t.play(i); bad, tilt, held, peak, low, wide = set(), 0.0, 0, 0.0, 9.0, 0.0; name, move, length = EMOTES[i][1:]
    for n in range(20000):
        x = n * 0.002       # finer than the servo rate, so nothing between two updates is missed
        if x > length: break
        try: q = np.reshape(joints(t.g, *move(x), rotation, leg_ik), (6, 3)); low = min(low, (q[:, 1] + q[:, 2]).min()); wide = max(wide, *(np.abs(q[:, 0]) / LIMITS[0][1]), *(np.abs(q[:, 1]) / LIMITS[1][1]))
        except Unreachable: held += 1
    while t.emote is not None or t.queued is not None:
        bad |= run(t, SERVO_DT); tilt = max(tilt, t.sim.tilt()); peak = max(peak, t.load.max())
    bad |= run(t, 1); drift = np.linalg.norm(t.sim.d.qpos[:2]); rest = len(t.sim.contacts()[0]) == 6 and t.sim.tilt() < 1
    t.play(i); bad |= run(t, length * .4); started = t.emote == i; t.command[1] = 1; bad |= run(t, 4); walks = t.measured()[0]
    return dict(name=name, bad=bad, tilt=tilt, held=held, peak=peak, inside=low >= MIN_FEMUR_PLUS_TIBIA - 1e-9 and wide <= 1 + 1e-9, drift=drift,
                ok=rest and started and not t.fell and t.emote is None and abs(walks / .08 - 1) < .15)


def main():
    """headless checks"""
    with ProcessPoolExecutor(4) as pool: return checks(pool)


def checks(pool):
    keys = [(n, c, i, want, pool.submit(trial, {}, c, 4)) for n, c, i, want in (('W', (0, 1, 0), 0, .08), ('S', (0, -1, 0), 0, .08), ('D', (1, 0, 0), 0, .08), ('Q', (0, 0, 1), 1, .8), ('E', (0, 0, -1), 1, -.8))]
    speeds = [(v, pool.submit(trial, {'speed': v}, (0, 1, 0), 5)) for v in (.04, .12, .16, .20)]
    heights = [(h, pool.submit(trial, {'height': h}, (0, 0, 0), 3)) for h in (.05, .08, .09)]
    leans = [(i, n, a, pool.submit(trial, {n: a}, (0, 0, 0), 3)) for i, n in enumerate(POSE[1:]) for a in (-10, 10)]
    both = pool.submit(trial, {'pitch': 8, 'roll': 5}, (0, 1, 0), 5); wild = [pool.submit(random_trial, i) for i in range(4)]
    emotes = [pool.submit(emote_trial, i) for i in range(len(EMOTES))]

    rng = np.random.default_rng(1); g = PoseGait(); same, yes = 0, 0
    for _ in range(1500):
        pose = [rng.uniform(.045, .095), *np.radians(rng.uniform(-15, 15, 3))]; v = rng.uniform(-1, 1, 3) * [.1, .1, .8]; g.period = rng.uniform(.5, .8)
        a = g.fits(pose, v); same += a == g.fits_slowly(pose, v); yes += a
    check(same == 1500 and 100 < yes < 1400, f'fast reach test agrees with the gait and IK code on {same} of 1500 random commands ({yes} reachable)')

    for name, c, i, want, job in keys:
        r = job.result(); check(abs(r['v'][i] / want - 1) < 0.15 and r['ok'], f'{name}: wanted {want:+.2f}, got {r["v"][i]:+.3f} {"rad/s" if i else "m/s"}')
    for v, job in speeds:
        r = job.result(); check(abs(r['v'][0] / v - 1) < 0.15 and r['ok'], f'speed setting {v:.2f}: walks at {r["v"][0]:.3f} m/s, cycle {r["period"]:.2f} s')
    for h, job in heights:
        r = job.result(); check(abs(r['z'] - h) < 0.005 and r['ok'], f'height {1e3 * h:.0f} mm: stands at {1e3 * r["z"]:.1f} mm')
    for i, name, a, job in leans:
        r = job.result(); want = np.zeros(3); want[i] = a
        check(np.abs(r['angles'] - want).max() < 2 and r['ok'] and not r['limited'], f'{name} {a:+d} deg: yaw, pitch, roll = {np.round(r["angles"], 1)}')
    r = both.result(); check(abs(r['v'][0] / .08 - 1) < 0.15 and r['ok'], f'walks at {r["v"][0]:.3f} m/s while leaning')
    for job in wild:
        low, wide, bad, fell, rest, ms = job.result()
        check(low >= MIN_FEMUR_PLUS_TIBIA - 1e-9 and wide <= LIMITS[0][1] + 1e-9 and not bad and not fell and rest,
              f'30 s of random input: coxa within {math.degrees(wide):.1f} deg, femur + tibia above {math.degrees(low):.1f} deg, fell: {fell}, touches: {sorted(bad)[:3]}, then rests: {rest} ({ms:.0f} ms per update)')
    for job in emotes:
        r = job.result()
        check(r['ok'] and r['inside'] and not r['held'] and not r['bad'] and r['drift'] < .02 and r['tilt'] < 20,
              f'{r["name"]}: ends on six feet, walking interrupts it. Tilt {r["tilt"]:.0f} deg, drift {1e3 * r["drift"]:.0f} mm, busiest servo {100 * r["peak"]:.0f}% of stall, out of reach {r["held"]}, limits kept: {r["inside"]}, touches {sorted(r["bad"])[:3]}')
    print('\nAll checks passed' if not check.bad else f'\n{check.bad} check(s) FAILED'); return check.bad


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('--check', action='store_true', help='test without a window'); a = p.parse_args()
    sys.exit(main()) if a.check else App().run()
