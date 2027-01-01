"""The simulated gas, light and sounds, through the robot's own code."""
import math
import numpy as np, pytest
from core import C, Eyes, SimRobot, ffi, gas, worlds
import sounds


def test_cloud():
    """stronger towards the leak from every side, and further down the wind"""
    for at, strength, wind in gas.LEAKS.values():
        at = np.array(at)
        for a in np.radians(range(0, 360, 45)): p = [gas.cloud(at + r * np.array([math.cos(a), math.sin(a), 0]), at, strength, wind) for r in (.1, .3, .6, 1, 2)]; assert p == sorted(p, reverse=True)
        u = np.array([*wind, 0]) / math.hypot(*wind); assert gas.cloud(at + u, at, strength, wind) > 2 * gas.cloud(at - u, at, strength, wind)


def test_sensor_is_quick_to_notice_and_slow_to_forget():
    s = gas.MQ4(np.random.default_rng(1)); v = lambda ppm, t: [s.volts(ppm, .1) for _ in range(round(t * 10))][-1]
    assert v(0, .5) > 2.5; clean = v(0, 200); assert .5 < clean < 1; v(3000, 8); up = s.volts(3000, .1); v(0, 8); assert up > 2 and clean + .3 < s.volts(0, .1) < up


def carried(s, place, seconds):
    """puts it somewhere and lets it smell"""
    s.d.qpos[:2] = place; s.run(seconds, s.clear); return s.gas.ppm


@pytest.mark.parametrize('world', gas.LEAKS)
def test_finds_the_leak_by_its_nose(world):
    s = SimRobot(world); at, _, wind = gas.LEAKS[world]; assert s.gas.state == C.TC_GAS_CLEAR
    far = carried(s, (0, -.6), 20); near = carried(s, (at[0] * .8 + .1 * np.sign(wind[0] + 1e-9), at[1] - .35), 20); assert near > 3 * far and s.gas.state == C.TC_GAS_ALARM and s.gas_state == C.TC_GAS_ALARM, (far, near)
    assert sum(C.tc_robot_beep(s.robot, t) for t in range(0, 1000, 10)) > 20
    s.vision_alive = False; s.run(4, s.clear); assert not s.robot.gas_alarm        # an old message is no alarm


def test_clean_air_and_cold_start():
    s = SimRobot('flat'); s.run(20, s.clear); assert s.gas.state == C.TC_GAS_CLEAR and s.gas.ppm < 60 and not s.noise()[0]
    s = SimRobot('flat', cold=True); s.run(5, s.clear); assert s.gas.state == C.TC_GAS_WARMING and math.isnan(s.gas.ppm)


def test_light_turns_itself_up_in_the_dark():
    def see(s, seconds):
        e = Eyes(s); s.vision.camera_size = C.TC_CAM_QVGA
        for _ in range(round(seconds * 5)): p = e.picture(); s.run(.2, s.clear)
        return p.mean()
    s = SimRobot('pipe'); s.vision.light_mode = C.TC_LIGHT_OFF; dark = see(s, 1); assert s.light == 0 and s.exposure[1] > 4
    s.vision.light_mode = C.TC_LIGHT_AUTO; lit = see(s, 5); assert s.light > .5 and lit > 1.5 * dark and s.exposure[1] < 6
    s = SimRobot('pipe', dark=1); see(s, 2); assert s.light == 0
    s = SimRobot('warehouse'); see(s, 2); assert s.light == 0


def tone(x, hz): return abs(np.dot(x, np.exp(-2j * math.pi * hz * np.arange(len(x)) / sounds.RATE))) / len(x) * 2


def test_sounds():
    v = sounds.Voice(); quiet = np.concatenate([v.make(False, 0) for _ in range(10)]); assert np.abs(quiet).max() < 1e-6
    on = np.concatenate([v.make(True, 0) for _ in range(10)]); assert tone(on[sounds.CHUNK:], sounds.BUZZER) == pytest.approx(.3, abs=.02)
    v = sounds.Voice(); slow = np.concatenate([v.make(False, 5) for _ in range(10)]); fast = np.concatenate([v.make(False, 25) for _ in range(10)]); assert np.std(fast[2000:]) > 2 * np.std(slow[2000:]) > 0
    v.make(False, 0); v.feet([3, 0, 0, 0, 0, 0]); tap = v.make(False, 0); v.feet([3, 0, 0, 0, 0, 0]); [v.make(False, 0) for _ in range(5)]; assert np.abs(tap).max() > .1 and np.abs(v.make(False, 0)).max() < .01


def test_walking_can_be_heard():
    s = SimRobot('flat'); s.stand_up(); v, out = sounds.Voice(), []
    def each(): s.command(ffi.new('struct tc_command *', C.tc_command_velocity(0, .08, 0))); s.clear(); b, w, f = s.noise(); v.feet(f); out.append(v.make(b, w, sounds.RATE // 50))
    s.run(1, lambda: (s.clear(), v.feet(s.noise()[2]))); s.run(4, each); x = np.concatenate(out); assert np.std(x) > .01 and np.abs(x).max() <= 1


def test_night():
    a, b = SimRobot('warehouse'), SimRobot('warehouse', dark=.05); assert Eyes(b)._look('ov2640', 320, 240, False).mean() < .3 * Eyes(a)._look('ov2640', 320, 240, False).mean() and worlds.LIGHT['pipe'] < .3
