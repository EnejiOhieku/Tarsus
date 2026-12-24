"""Emotes for Tarsus: short moves on the spot, played by teleop.py.

An emote is a function of time that returns (body, legs):
  body  up, right, forward in mm from the normal stance, then yaw, pitch, roll in deg (signs as in teleop.py)
  legs  {leg: (share, coxa, femur, tibia)}: how far the leg moves, 0 to 1, from standing towards these joint angles in deg
Each starts and ends at the normal stance. Blending joint angles is safe: if both ends are inside the limits, so is the way.
"""
from math import cos, pi, radians, sin
from gait import LEGS, TRIPOD_A

BEAT = 0.5      # s, 120 beats a minute
TRIPOD_B = tuple(l for l in LEGS if l not in TRIPOD_A)
CLOCKWISE = ('rf', 'rm', 'rr', 'lr', 'lm', 'lf')


def smooth(x): x = min(1.0, max(0.0, x)); return x * x * (3 - 2 * x)
def hold(t, start, end, ramp=0.5): return smooth((t - start) / ramp) * smooth((end - t) / ramp)     # 0, up to 1, back to 0
def wave(t, period, shift=0.0): return sin(2 * pi * (t / period - shift))
def bump(t, period, shift=0.0): return (1 - cos(2 * pi * (t / period - shift))) / 2                 # 0 to 1 and back, once a period


def hello(t):
    """lean back and wave the right front leg"""
    k, up = hold(t, 0, 4), hold(t, .3, 3.7, .6)
    return (4 * k, -8 * k, -8 * k, 6 * k, 5 * k, -4 * k), {'rf': (up, 20 * wave(t, .7), 65, 25 + 15 * wave(t, .7, .25))}


def bow(t):
    k = hold(t, 0, 3, .9); return (-2 * k, 0, 0, 0, -13 * k, 0), {}


def wiggle(t):
    """nose down, tail up, and shake it"""
    k, s = hold(t, 0, 3.4), hold(t, .4, 3, .4)
    return (4 * k, 0, 0, 9 * s * wave(t, .5), -8 * k, 4 * s * wave(t, .5, .25)), {}


def pushups(t):
    k = hold(t, 0, 5); return (-16 * k * bump(t, 1), 0, 0, 0, -3 * k, 0), {}


def threat(t):
    """rear up on four legs and show the front two, like a spider"""
    k, up, s = hold(t, 0, 4.4, .6), hold(t, .5, 3.9, .5), hold(t, 1.1, 3.4, .3)
    return (4 * k, 0, -20 * k, 4 * s * wave(t, .8), 9 * k, 0), {'rf': (up, 12 * s * wave(t, .4), 70, 10 + 15 * s * wave(t, .4)), 'lf': (up, 12 * s * wave(t, .4), 70, 10 - 15 * s * wave(t, .4))}


def ripple(t):
    """a wave of lifted legs runs around the body"""
    legs = {}
    for i, leg in enumerate(CLOCKWISE * 3):
        w = hold(t, .3 + .28 * i, .8 + .28 * i, .25)
        if w: legs[leg] = (w, 0, 65, -20)
    k, a = hold(t, 0, 6), 2 * pi * (t - .55) / (6 * .28)      # lean away from the lifted leg
    return (0, 5 * k * -sin(a + pi / 6), 5 * k * -cos(a + pi / 6), 0, 0, 0), legs


def hula(t):
    """the body circles while the feet stay put"""
    k = hold(t, 0, 5, .7); c, s = cos(2 * pi * t / 1.2), sin(2 * pi * t / 1.2)
    return (3 * k, 13 * k * c, 13 * k * s, 0, 5 * k * s, 5 * k * c), {}


def twist(t):
    k = hold(t, 0, 4); return (-8 * k * bump(t, BEAT), 0, 0, 14 * k * wave(t, 2 * BEAT), 0, 5 * k * wave(t, 2 * BEAT, .25)), {}


def stomp(t):
    """three legs, then the other three, on the beat"""
    k = hold(t, 0, 4); a, b = (max(0, s * wave(t, 2 * BEAT)) ** 2 * k for s in (1, -1))
    return (3 * k, 0, 0, 0, 0, 0), {**{l: (.45 * a, 0, 65, -20) for l in TRIPOD_A}, **{l: (.45 * b, 0, 65, -20) for l in TRIPOD_B}}


def drum(t):
    """the front legs tap in turn while the body nods"""
    k = hold(t, 0, 4); legs = {leg: (.6 * k * max(0, s * wave(t, 2 * BEAT)) ** 2, 0, 65, 10) for leg, s in (('rf', 1), ('lf', -1))}
    return (0, -5 * k * wave(t, 2 * BEAT), -14 * k, 0, -4 * k * bump(t, BEAT), 0), legs


ROUTINE = ((twist, 4), (stomp, 4), (hula, 5), (drum, 4), (ripple, 6), (twist, 4), (threat, 4.4), (bow, 3))


def dance(t):
    """the routine: the moves above, one after another"""
    for move, length in ROUTINE:
        if t < length: return move(t)
        t -= length
    return (0,) * 6, {}


# key, name, function, length in s
EMOTES = [('1', 'Wave hello', hello, 4), ('2', 'Bow', bow, 3), ('3', 'Wiggle', wiggle, 3.4), ('4', 'Push-ups', pushups, 5), ('5', 'Spider threat', threat, 4.4),
          ('6', 'Leg ripple', ripple, 6), ('7', 'Hula', hula, 5), ('8', 'Twist', twist, 4), ('9', 'Stomp', stomp, 4), ('0', 'Full dance', dance, sum(n for _, n in ROUTINE))]


def joints(gait, body, legs, rotation, leg_ik):
    """18 joint angles for one moment of an emote. Raises Unreachable if the body asks too much of a standing leg"""
    up, right, forward, *angles = body; R = rotation(*map(radians, angles)); out = []
    for leg in LEGS:
        x, y, z = gait.neutral(leg)
        q = leg_ik(leg, *(R.T @ (x - right / 1e3, y - forward / 1e3, z - up / 1e3)))
        share, *goal = legs.get(leg, (0, 0, 0, 0))
        out += [a + share * (radians(b) - a) for a, b in zip(q, goal)]
    return out
