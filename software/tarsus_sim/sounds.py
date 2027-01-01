"""What the simulated robot sounds like: its buzzer, the whine of its servos and its feet on the ground. Made up, not recorded from a real one.

Played through the computer's speakers with the sounddevice package if it is installed, else with pw-cat, pacat or aplay.
"""
import math, shutil, subprocess, threading, time
import numpy as np

RATE, CHUNK = 24000, 960                        # Hz, samples: 40 ms
BUZZER = 2300.                                  # Hz, the TMB12A03 of the main board
PLAYERS = (('pw-cat', ['-p', '--raw', '--format=s16', f'--rate={RATE}', '--channels=1', '--latency=60ms', '-']), ('pacat', ['--format=s16le', f'--rate={RATE}', '--channels=1', '--latency-msec=60']), ('aplay', ['-q', '-t', 'raw', '-f', 'S16_LE', '-r', str(RATE), '-c', '1', '-B', '80000']))


class Voice:
    """Turns the robot's state into sound, piece by piece. No device needed."""
    def __init__(s, seed=0): s.rng, s.n, s.beep, s.load, s.phase, s.low, s.taps, s.down = np.random.default_rng(seed), 0, 0., 0., 0., 0., [], [False] * 6
    def feet(s, loads):
        """loads in newtons. A foot that lands makes a tap"""
        for i, f in enumerate(loads):
            if f > .4 and not s.down[i]: s.taps.append([s.n, min(1., .25 + f / 4), s.rng.uniform(130, 190)])
            s.down[i] = f > (.1 if s.down[i] else .4)
    def make(s, beep, speed, size=CHUNK):
        """beep: buzzer on. speed: joint speeds added up, rad/s. Samples from -1 to 1"""
        t = (s.n + np.arange(size)) / RATE; k = np.linspace(0, 1, size); b = s.beep + (float(beep) - s.beep) * np.minimum(1, k * 8); s.beep = float(beep)
        w = 2 * math.pi * BUZZER * t; out = .30 * b * (np.sin(w) + .33 * np.sin(3 * w) + .15 * np.sin(5 * w))
        goal = min(1., speed / 25); load = s.load + (goal - s.load) * k; s.load = goal                            # gears: a whine that rises with speed, and a hiss
        f = 240 + 420 * load; ph = s.phase + np.cumsum(2 * math.pi * f / RATE); s.phase = float(ph[-1] % (2 * math.pi)); hiss = s.rng.standard_normal(size); hiss = hiss - np.concatenate([[s.low], hiss[:-1]]); s.low = 0.
        out += .07 * load * (np.sin(ph) + .6 * np.sin(2.02 * ph) + .35 * np.sin(5.1 * ph) + .25 * hiss)
        for at, loud, pitch in s.taps:
            x = (s.n + np.arange(size) - at) / RATE; m = x >= 0; y = np.zeros(size); y[m] = np.exp(-x[m] / .018) * np.sin(2 * math.pi * pitch * x[m]) + .5 * np.exp(-x[m] / .004) * s.rng.standard_normal(int(m.sum())); out += .30 * loud * y
        s.n += size; s.taps = [t for t in s.taps if s.n - t[0] < .15 * RATE]; return np.clip(out, -1, 1)


def player():
    """something with write(samples) and close(), or None on a computer without sound"""
    try:
        import sounddevice
        stream = sounddevice.OutputStream(RATE, channels=1, dtype='int16', latency=.08); stream.start(); return stream.write, stream.close
    except Exception: pass
    for name, args in PLAYERS:
        if shutil.which(name):
            p = subprocess.Popen([name, *args], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); time.sleep(.3)
            if p.poll() is None: return (lambda a, p=p: (p.stdin.write(a.tobytes()), p.stdin.flush())), p.terminate
    return None


class Speaker:
    """plays what a running SimRobot sounds like, until closed"""
    def __init__(s, sim):
        s.sim, s.voice, s.stop, s.out = sim, Voice(), threading.Event(), player(); s.works = s.out is not None
        if s.works: threading.Thread(target=s._run, daemon=True).start()
    def _run(s):
        due = time.monotonic()
        try:
            while not s.stop.is_set():
                beep, speed, feet = s.sim.noise(); s.voice.feet(feet); s.out[0]((s.voice.make(beep, speed) * 20000).astype('<i2')); due = max(due + CHUNK / RATE, time.monotonic() - .2); time.sleep(max(0, due - time.monotonic() - .04))
        except (OSError, ValueError): pass                      # the player went away
    def close(s): s.stop.set(); s.works and s.out[1]()
