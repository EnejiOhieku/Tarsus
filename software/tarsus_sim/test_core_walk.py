"""The firmware's C core walking the MuJoCo model. pytest software/tarsus_sim -n auto"""
import math, os, pathlib, shutil, subprocess, sys
import numpy as np, pytest
from core import C, Eyes, SimRobot         # before mujoco: it chooses how pictures are drawn
import mujoco


def set_param(s, **k):
    for n, v in k.items(): setattr(s.main.robot, n, v)
    s.robot.cfg = s.main.robot


def speed(s, seconds, **cmd):
    """mean body-frame speed: right, forward, turn"""
    s.drive(2.5, **cmd); travel, turned, state = np.zeros(2), 0.0, [s.position()[:2], s.heading()]
    for _ in range(round(seconds / .1)):
        s.drive(.1, **cmd); p, h = s.position()[:2], s.heading(); dh = math.remainder(h - state[1], 2 * math.pi); a = state[1] + dh / 2; dx, dy = p - state[0]
        travel += [math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy]; turned += dh; state = [p, h]
    return np.array([*travel, turned]) / seconds


@pytest.mark.parametrize('gait', ['TRIPOD', 'RIPPLE', 'WAVE'])
@pytest.mark.parametrize('cmd', [dict(forward=.05), dict(forward=-.05), dict(right=.04), dict(turn=.35)], ids=['forward', 'backward', 'right', 'turn'])
def test_presets_walk_at_the_commanded_speed(gait, cmd):
    s = SimRobot(); set_param(s, gait_type=getattr(C, 'TC_GAIT_' + gait)); s.stand_up(); got = speed(s, 6, **cmd)
    want = np.array([cmd.get(k, 0) for k in ('right', 'forward', 'turn')]); size = np.abs(want / [.05, .05, .35]).max() * np.array([.05, .05, .35])
    assert s.mode == 'walking' and s.tilt() < 3 and np.all(np.abs(got - want) < .10 * size), got


def test_levels_on_a_slope():
    s = SimRobot(slope=5); s.stand_up(); s.run(2, s.clear); level = s.tilt()
    t = SimRobot(slope=5); t.main.robot.level.enabled = False; t.robot.cfg = t.main.robot; t.stand_up(); assert t.tilt() > 3.5, t.tilt()
    assert level < 1, level


def test_stays_level_walking_uphill():
    s = SimRobot(slope=5); s.stand_up(); s.drive(4, forward=.05); worst = []
    for _ in range(40): s.drive(.05, forward=.05); worst.append(s.tilt())
    assert np.mean(worst) < 1.5 and s.position()[1] > .15, (np.mean(worst), s.position())


def test_silence_stops_and_seats():
    s = SimRobot(); s.stand_up(); s.drive(3, forward=.1); s.run(1.0, s.clear); p = s.position(); s.run(.2, s.clear); assert np.linalg.norm(s.position()[:2] - p[:2]) < 2e-3
    s.run(3, s.clear); assert s.mode == 'standing' and s.position()[2] > .055, (s.mode, s.position())         # it stands and waits for the commands to come back
    s.run(3, s.clear); assert s.mode == 'disarmed' and s.position()[2] < .045, (s.mode, s.position())       # then it sits and switches off


def test_lost_vision_blocks_forward_only():
    s = SimRobot(); s.stand_up(); s.drive(.6, forward=.1, see=False); s.drive(1.5, forward=.1, see=False); y = s.position()[1]; s.drive(1, forward=.1, see=False)
    assert abs(s.position()[1] - y) < 3e-3 and s.robot.forward_blocked; s.drive(3, forward=-.05, see=False); assert s.position()[1] < y - .05


@pytest.fixture(scope='module')
def eyes_work():
    try: Eyes(SimRobot()).packet()
    except Exception as e: pytest.skip(f'no OpenGL: {e}')


def test_walks_up_to_a_box_and_stops(eyes_work):
    """The A010 image, its packet, the parser, the link and the safety rule, together. The box front is at y = 0.80 m"""
    s = SimRobot('obstacles'); e = Eyes(s); s.stand_up(); front = lambda: .80 - s.position()[1] - .0546
    for _ in range(240):
        s.depth(e.packet()); s.drive(1 / 15, forward=.1, see=False)
    assert .20 < front() < .36, front(); s.depth(e.packet()); assert s.tele.obstacle == pytest.approx(front(), abs=.03)


def test_own_legs_are_not_obstacles(eyes_work):
    s = SimRobot(); e = Eyes(s); s.stand_up()
    for cmd in (dict(forward=.1), dict(turn=.8), dict(right=.1), dict(forward=.08, turn=-.6)):
        for _ in range(30): s.drive(1 / 15, see=True, **cmd); s.depth(e.packet()); assert not s.tele.obstacle_seen or s.tele.obstacle > .45, (cmd, s.tele.obstacle)      # it may see the floor further away


def test_feet_imu_battery():
    s = SimRobot(); s.stand_up(); s.run(1, s.clear); assert min(s.tele.foot) > .3 and 7.5 < s.tele.battery < 8.4 and s.tele.accel[2] == pytest.approx(9.81, abs=.4)
    s.volts_forced = 6.4; s.run(12, s.clear); assert s.mode == 'disarmed'


@pytest.mark.skipif(sys.platform != 'linux' or not shutil.which('xvfb-run'), reason='needs xvfb-run')
def test_cameras_work_with_a_display():
    """two threads draw at once, as in robot.py"""
    code = "import threading; from core import SimRobot, Eyes; s = SimRobot('flat'); t = [threading.Thread(target=lambda: [Eyes(s).jpeg() for _ in range(3)]) for _ in range(2)]; [x.start() for x in t]; [x.join() for x in t]; print('drawn')"
    r = subprocess.run(['xvfb-run', '-a', sys.executable, '-c', code], cwd=pathlib.Path(__file__).parent, env={k: v for k, v in os.environ.items() if k != 'MUJOCO_GL'}, capture_output=True, text=True, timeout=60); assert 'drawn' in r.stdout, r.stderr[-500:]


@pytest.mark.parametrize('name', ['hello', 'bow', 'wiggle', 'pushups', 'threat', 'ripple', 'hula', 'twist', 'stomp', 'dance'])
def test_emotes_on_the_simulated_body(name):
    """through the firmware's own code, levelling included: stays up, touches nothing, ends where it began on six feet"""
    s = SimRobot('flat'); s.stand_up(); s.run(1, s.clear); start = s.position(); ok, why = s.emote(name); assert ok, why
    peak, load, tilt, held, played = 0.0, np.zeros(18), 0.0, False, 0.0; stall = s.m.actuator_forcerange[:, 1]
    while s.robot.emote or s.robot.emote_next or not played:
        s.run(.02, s.clear); played += .02 * bool(s.robot.emote); load += .1 * (np.abs(s.d.actuator_force) / stall - load); peak = max(peak, load.max()); tilt = max(tilt, s.tilt()); held |= s.robot.command_limited
        for c in s.d.contact[:s.d.ncon]:
            names = [mujoco.mj_id2name(s.m, mujoco.mjtObj.mjOBJ_GEOM, g) or '' for g in c.geom]; assert 'floor' in names and any(n.startswith('foot') for n in names), names
        assert s.mode == 'standing', s.mode
    s.run(1, s.clear); print(f'\n{name}: simulated tilt {tilt:.0f} deg, busiest servo {100 * peak:.0f} % of stall, moved {1000 * math.dist(start[:2], s.position()[:2]):.0f} mm')
    assert not held and tilt < 20 and peak < .8 and math.dist(start[:2], s.position()[:2]) < .02 and s.tilt() < 1.5
