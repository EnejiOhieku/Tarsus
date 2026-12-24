"""The emotes in the robot: the same as in the simulator's emotes.py, inside the joint limits, and always ending on six feet."""
import math
import numpy as np, pytest
from tarsus_core import C, ffi
import emotes
from gait import LEGS, TripodGait, leg_ik
from test_robot import ARM, CLEAR, SIT, STAND, STOP, Robot

IDS = range(1, C.TC_EMOTE_COUNT)
name = lambda i: ffi.string(C.tc_emote_name(i)).decode()


def rotation(yaw, pitch, roll):
    (cy, cp, cr), (sy, sp, sr) = np.cos([yaw, pitch, roll]), np.sin([yaw, pitch, roll])
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ [[1, 0, 0], [0, cp, -sp], [0, sp, cp]] @ np.array([[cr, 0, sr], [0, 1, 0], [-sr, 0, cr]])


def play(r, what, src=C.TC_ROS): w = ffi.new('char const **'); b = what.encode(); ok = C.tc_robot_emote(r.r, src, b, len(b), r.t, w); r.why = ffi.string(w[0]).decode(); return ok


def started(what='twist', **k):
    r = Robot(**k).standing(); assert play(r, what), r.why
    for _ in range(200):
        r.tick()
        if r.r.emote: return r
    raise AssertionError('never started')


def stance(r): return max(abs(a - b) for a, b in zip(r.r.q, r.r.gait.q)) < 1e-6 and C.tc_gait_still(ffi.addressof(r.r.gait))


def test_as_many_as_in_the_simulator(): assert len(IDS) == len(emotes.EMOTES)


@pytest.mark.parametrize('i', IDS, ids=name)
def test_same_joints_as_the_simulator(i):
    """every 20 ms, through the whole behaviour code"""
    _, _, move, length = emotes.EMOTES[i - 1]; assert C.tc_emote_length(i) == pytest.approx(length)
    g = TripodGait(height=.066); r = started(name(i)); n = worst = 0
    while r.r.emote:
        t = r.r.emote_time
        if t < length - .001: worst = max(worst, max(abs(a - b) for a, b in zip(r.r.q, emotes.joints(g, *move(t), rotation, leg_ik)))); n += 1
        assert not r.r.command_limited; r.tick()
    assert worst < 1e-3 and n > 40 * length and stance(r) and r.mode == 'standing'


@pytest.mark.parametrize('how', ['walk', 'stop', 'sit', 'imu', 'other', 'end'])
def test_ends_early_by_way_of_the_stance(how):
    """at many moments; Robot.tick checks that no joint jumps or leaves its limits"""
    for i in IDS:
        for at in (.1, .7, 1.4, 2.2):
            r = started(name(i)); r.tick(at)
            if how == 'walk': r.tick(.7, (.08,)); assert not r.r.emote; r.tick(1, (.08,)); assert r.mode == 'walking' and r.speed == pytest.approx(.08)
            if how == 'stop': assert r.ask(STOP); r.tick(.7); assert not r.r.emote and stance(r) and r.reason == 'stopped by the operator'; assert not play(r, 'bow') and 'stand first' in r.why
            if how == 'sit': assert r.ask(SIT); r.tick(3, until=C.TC_SEATED); assert not r.r.emote
            if how == 'imu': r.i.imu_ok = False; r.tick(.7); assert not r.r.emote and stance(r); assert not play(r, 'bow')
            if how == 'other': assert play(r, 'bow'); r.tick(1.5); assert r.r.emote == C.TC_EMOTE_BOW
            if how == 'end': assert play(r, ''); r.tick(.7); assert not r.r.emote and stance(r) and r.mode == 'standing'


def test_who_and_when():
    r = Robot(); assert not play(r, 'bow') and r.why == 'not armed'
    r.ask(ARM); r.tick(1); assert not play(r, 'bow') and r.why == 'not standing'
    r.ask(STAND); r.tick(4, until=C.TC_STANDING); assert not play(r, 'bow', C.TC_APP) and r.why == 'ROS is in control'; assert not play(r, 'backflip') and 'no such' in r.why
    r.tick(1, (.08,)); assert not play(r, 'bow') and 'walking' in r.why
    r = Robot().standing(); r.i.battery = 6.9; r.tick(3); assert not play(r, 'bow') and r.why == 'battery low'


def test_dance_outlasts_the_idle_limit_and_then_idling_counts():
    r = started('dance'); r.tick(34.5); assert not r.r.emote and r.mode == 'standing'; r.tick(20); assert r.mode == 'standing'; r.tick(15); assert r.mode == 'disarmed'


def test_empty_battery_and_lost_owner():
    r = started('dance'); r.tick(2); r.i.battery = 6.4; r.tick(6); assert r.mode == 'disarmed' and not r.r.emote
    r = started('dance'); r.tick(1); assert r.ask(ARM, C.TC_APP); r.tick(.7); assert not r.r.emote and r.r.owner == C.TC_APP


def test_falling_freezes_and_forgets_it():
    r = started('threat'); r.tick(2); r.i.rx = 1.; r.tick(.4); assert r.mode == 'fault' and not r.r.emote; q = list(r.r.q); r.tick(1); assert list(r.r.q) == q; r.i.rx = 0; r.ask(CLEAR); assert r.mode == 'disarmed'


def test_from_another_pose_and_back():
    r = Robot().standing(); r.r.cfg.level.enabled = False; r.cmd(height=.085, rx=.1); r.tick(2); assert r.r.gait.height == pytest.approx(.085); assert play(r, 'hula'); r.tick(3); assert r.r.emote; r.tick(8); assert not r.r.emote and r.r.gait.height == pytest.approx(.085) and r.r.gait.rx == pytest.approx(.1, abs=.02)


@pytest.mark.parametrize('reach', [.06, .09])
def test_odd_stances_stay_legal(reach):
    """a changed body.reach may make a move impossible: it is held or skipped, never forced"""
    for i in IDS:
        r = Robot(reach=reach)
        if not (r.ask(ARM) and r.ask(STAND)): continue
        r.tick(4)
        if r.mode == 'standing': play(r, name(i)); r.tick(45); assert not r.r.emote and not r.r.emote_next
