"""Leg inverse kinematics and tripod gait for Tarsus. Plain math, no libraries, so it can be ported to C as it is.

Lengths in m, angles in rad, body frame as in the CAD: +Y forward, +X right, +Z up. Rotation is counter-clockwise from above.
"""
from math import atan2, asin, cos, hypot, pi, radians, sin

LEGS = ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')
HIPS = {'rf': (0.032, 0.053, radians(60)), 'rm': (0.0555, 0, 0), 'rr': (0.032, -0.053, radians(-60)),
        'lf': (-0.032, 0.053, radians(120)), 'lm': (-0.0555, 0, pi), 'lr': (-0.032, -0.053, radians(-120))}
L1, DROP = 0.030, 0.0181        # yaw axis to femur axis: outward, and down from the body frame
L2 = 0.055                      # femur axis to knee axis
FOOT_R = 0.00815                # the foot is treated as a ball: its centre is the IK target
L3 = 0.080 - FOOT_R             # knee axis to ball centre
LIMITS = ((radians(-30), radians(30)), (radians(-90), radians(90)), (radians(-60), radians(90)))
MIN_FEMUR_PLUS_TIBIA = radians(-60)
TRIPOD_A = ('rf', 'rr', 'lm')   # the other three are half a cycle later


class Unreachable(ValueError): pass


def wrap(a): return (a + pi) % (2 * pi) - pi


def leg_ik(leg, x, y, z):
    """foot ball centre in the body frame -> (coxa, femur, tibia). Raises Unreachable outside the safe range"""
    hx, hy, heading = HIPS[leg]
    coxa = wrap(atan2(y - hy, x - hx) - heading)
    r, h = hypot(x - hx, y - hy) - L1, z + DROP
    s = (r * r + h * h - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    if abs(s) > 1: raise Unreachable(f'{leg}: out of reach')
    tibia = asin(s)
    femur = wrap(atan2(h, r) - atan2(-L3 * cos(tibia), L2 + L3 * s))
    q = (coxa, femur, tibia)
    if any(not lo <= a <= hi for a, (lo, hi) in zip(q, LIMITS)) or femur + tibia < MIN_FEMUR_PLUS_TIBIA:
        raise Unreachable(f'{leg}: joint limit')
    return q


class TripodGait:
    """Call update(dt, vx, vy, wz) at the servo rate; it returns 18 joint angles in LEGS order."""

    def __init__(self, height=0.066, reach=0.075, period=0.8, duty=0.55, lift=0.018, accel=0.25, turn_accel=3.0):
        self.height = height    # body frame above the floor
        self.reach = reach      # neutral foot distance from the yaw axis
        self.period, self.duty, self.lift = period, duty, lift      # duty > 0.5: all six feet overlap briefly on the floor
        self.accel, self.turn_accel = accel, turn_accel             # command ramps, m/s2 and rad/s2
        self.phase, self.v, self.stepping = 0.0, [0.0, 0.0, 0.0], 0.0

    def neutral(self, leg):
        x, y, a = HIPS[leg]
        return x + self.reach * cos(a), y + self.reach * sin(a), FOOT_R - self.height

    def leg_phase(self, leg): return (self.phase + (0.0 if leg in TRIPOD_A else 0.5)) % 1.0

    def on_floor(self, leg): return self.stepping == 0 or self.leg_phase(leg) < self.duty

    def foot(self, leg):
        """foot target in the body frame at the current phase"""
        x, y, z = self.neutral(leg); vx, vy, wz = self.v
        p = self.leg_phase(leg)
        stance = self.duty * self.period
        if p < self.duty:                           # on the floor: moves against the body
            t = (p / self.duty - 0.5) * stance; up = 0.0
        else:                                       # in the air: back to the front, speed matched to the floor at both ends
            u = (p - self.duty) / (1 - self.duty); swing = self.period - stance
            up = self.lift * sin(pi * u) ** 2 * self.stepping
            t = stance / 2 + u * swing - self._ease(u) * (stance + swing)
        c, s = cos(wz * t), sin(wz * t)
        return c * x + s * y - vx * t, -s * x + c * y - vy * t, z + up

    @staticmethod
    def _ease(u): return u * u * (3 - 2 * u)

    def update(self, dt, vx=0.0, vy=0.0, wz=0.0):
        for i, (goal, rate) in enumerate(zip((vx, vy, wz), (self.accel, self.accel, self.turn_accel))):
            d = goal - self.v[i]; self.v[i] += max(-rate * dt, min(rate * dt, d))
        moving = any(abs(a) > 1e-6 for a in (*self.v, vx, vy, wz))
        # step height fades in and out over half a cycle, so starting and stopping do not jerk
        k = 2 * dt / self.period; self.stepping = min(1.0, self.stepping + k) if moving else max(0.0, self.stepping - k)
        if self.stepping > 0: self.phase = (self.phase + dt / self.period) % 1.0
        return [a for leg in LEGS for a in leg_ik(leg, *self.foot(leg))]
