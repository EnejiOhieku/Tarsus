"""How a phone was moved since a finger went down: yaw, pitch and roll, however it is held. Plain math, works anywhere.
An attitude is a 3 x 3 matrix, rows first, that turns phone axes into world axes with Z up. Android's axes: X right, Y to the
top edge, Z out of the glass, for a phone held upright."""
import math

RIGHT = {0: (1, 0, 0), 1: (0, -1, 0), 2: (-1, 0, 0), 3: (0, 1, 0)}          # which phone axis points to the right of the picture, by Android's display rotation


def from_quaternion(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1; x, y, z, w = x / n, y / n, z / n, w / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def from_gravity(up, right):
    """for a phone without a gyro: no yaw, the right edge always counts as the same direction"""
    unit = lambda v: [c / (math.sqrt(sum(d * d for d in v)) or 1) for c in v]; z = unit(up); k = sum(a * b for a, b in zip(right, z)); x = unit([a - k * b for a, b in zip(right, z)])
    return [x, [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]], z]


def moved(start, now, right):
    """degrees since start: turned left, far edge up, right edge down are positive, as for the robot"""
    m = [[sum(now[i][k] * start[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    yaw = math.atan2(m[1][0] - m[0][1], m[0][0] + m[1][1]); c, s = math.cos(yaw), math.sin(yaw); lean = [[c * m[0][j] + s * m[1][j] for j in range(3)], [c * m[1][j] - s * m[0][j] for j in range(3)], m[2]]      # turn first taken out
    a, b = (lean[2][1] - lean[1][2]) / 2, (lean[0][2] - lean[2][0]) / 2; n = math.hypot(a, b); k = math.degrees(math.atan2(n, lean[2][2])) / n if n > 1e-9 else 0
    x, y = (sum(start[i][j] * right[j] for j in range(3)) for i in (0, 1)); r = math.hypot(x, y) or 1; x, y = x / r, y / r
    return math.degrees(yaw), k * (a * x + b * y), k * (b * x - a * y)


def stick(degrees, dead=4, full=25):
    """a tilt as a stick position, -1..1"""
    return math.copysign(min(1, max(0, abs(degrees) - dead) / (full - dead)), degrees)
