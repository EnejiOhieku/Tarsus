"""One test per rule in the spec's mode, ownership and safety tables. Time is simulated."""
import math
import pytest
from tarsus_core import C, ffi

ARM, STAND, SIT, STOP, CLEAR = C.TC_REQ_ARM, C.TC_REQ_STAND, C.TC_REQ_SIT, C.TC_REQ_STOP, C.TC_REQ_CLEAR_FAULT


class Robot:
    def __init__(s, **cfg):
        c = ffi.new('struct tc_robot_config *'); C.tc_robot_config_defaults(c)
        for k, v in cfg.items(): setattr(c, k, v)
        s.r = ffi.new('struct tc_robot *'); C.tc_robot_init(s.r, c); s.t = 5000; s.last = None
        s.i = ffi.new('struct tc_inputs *', dict(dt=.02, imu_ok=True, battery_ok=True, battery=7.6, servo_ok=True, vision_ok=True, obstacle_seen=True, obstacle=1.5))

    def tick(s, seconds=.02, cmd=None, src=C.TC_ROS, until=None):
        for k in range(round(seconds / .02)):
            if cmd is not None and k % 2 == 0: s.cmd(*cmd, src=src)
            s.t += 20; C.tc_robot_tick(s.r, s.i, s.t)
            q = list(s.r.q)
            for i in range(6): assert C.tc_leg_ok(q[3 * i:3 * i + 3])
            if s.r.outputs_on and s.last: assert max(abs(a - b) for a, b in zip(q, s.last)) < .35, 'a joint target jumped'
            s.last = q if s.r.outputs_on else None
            if until is not None and s.r.mode == until: return (k + 1) * .02
        assert until is None, f'still {s.mode}'

    def cmd(s, vy=0., vx=0., wz=0., src=C.TC_ROS, **kw):
        c = ffi.new('struct tc_command *', C.tc_command_velocity(vx, vy, wz))
        for k, v in kw.items(): setattr(c, k, v)
        return C.tc_robot_command(s.r, src, c, s.t)

    def ask(s, what, src=C.TC_ROS): w = ffi.new('char const **'); ok = C.tc_robot_request(s.r, src, what, s.t, w); s.why = ffi.string(w[0]).decode(); return ok
    @property
    def mode(s): return ffi.string(C.tc_mode_name(s.r.mode)).decode()
    @property
    def reason(s): return ffi.string(C.tc_stop_reason_text(s.r.stop_reason)).decode()
    @property
    def speed(s): return math.hypot(s.r.gait.v[0], s.r.gait.v[1])

    def standing(s, src=C.TC_ROS): assert s.ask(ARM, src) and s.ask(STAND, src); s.tick(4, until=C.TC_STANDING); return s
    def walking(s, vy=.08, src=C.TC_ROS): s.standing(src); s.tick(2, (vy,), src); assert s.mode == 'walking'; return s


def test_starts_off_and_arms_leg_by_leg():
    r = Robot(); r.tick(1); assert r.mode == 'disarmed' and not r.r.outputs_on and r.r.legs_on == 0
    assert not r.ask(STAND) and r.why == 'not armed'
    assert r.ask(ARM); assert r.r.outputs_on and r.r.legs_on == 0
    seen = [r.r.legs_on]
    for _ in range(50): r.tick(); seen += [r.r.legs_on] if r.r.legs_on != seen[-1] else []
    assert seen == [0, 1, 3, 7, 15, 31, 63] and r.mode == 'seated'


def test_stand_walk_stop_sit():
    r = Robot().standing(); assert abs(r.r.q[1] - r.r.gait.q[1]) < 1e-6
    r.tick(2, (.08,)); assert r.mode == 'walking' and r.speed == pytest.approx(.08)
    r.tick(1, (0,)); assert r.mode == 'standing'
    assert r.ask(SIT); r.tick(3, until=C.TC_SEATED); assert r.r.outputs_on
    r.ask(STAND); r.tick(2, until=C.TC_STANDING)
    r.ask(SIT); r.tick(3, until=C.TC_SEATED); assert r.r.owner == C.TC_ROS
    assert r.ask(SIT) and r.mode == 'disarmed' and r.r.owner == C.TC_NOBODY and not r.r.outputs_on       # a second sit switches off


@pytest.mark.parametrize('gait,period,duty', [(C.TC_GAIT_TRIPOD, .9, .57), (C.TC_GAIT_RIPPLE, 1.1, .7)])
def test_high_steps_to_get_free(gait, period, duty):
    """50 mm with the body high. tick() checks every joint against its limits"""
    r = Robot().standing(); high = dict(gait=gait, period=period, duty=duty, height=.095, step_height=.05); top = 0
    for _ in range(300): r.tick(.02, None); r.cmd(.12, **high); top = max(top, *(f.lift for f in r.r.gait.foot))
    assert top == pytest.approx(.05, abs=.002) and r.speed > .1 and r.r.gait.ik_errors < 10           # a pose held for a moment while the body rises
    r.cmd(.12, step_height=.2); r.tick(); assert r.r.command_limited
    for _ in range(200): r.tick(.02); r.cmd(.05, height=.055, step_height=.05)          # too low for such steps: it gets lower ones, and walks
    assert .03 < r.r.gait.step_height < .04 and r.speed == pytest.approx(.05, abs=.005)


def test_stop_from_anyone_and_needs_stand_again():
    r = Robot().walking(); assert r.ask(STOP, C.TC_APP); r.tick(1.5, (.08,)); assert r.mode == 'standing' and r.speed == 0 and r.reason == 'stopped by the operator'
    assert r.ask(STAND); r.tick(.5, (.08,)); assert r.mode == 'walking'


@pytest.mark.parametrize('gait', [C.TC_GAIT_TRIPOD, C.TC_GAIT_RIPPLE, C.TC_GAIT_WAVE])
@pytest.mark.parametrize('phase', range(0, 60, 7))
def test_commands_lost(gait, phase):
    r = Robot(gait_type=gait).walking(vy=.12); r.tick(phase * .02, (.12,)); r.cmd(.12); lost = r.t
    while not C.tc_gait_still(ffi.addressof(r.r, 'gait')): r.tick(); assert r.t - lost <= 1000, 'must stop within 1 s'
    r.tick(5 - (r.t - lost) / 1000 - .1); assert r.mode == 'standing' and r.r.outputs_on and r.r.owner != C.TC_NOBODY and r.reason == 'commands lost' and r.speed == 0
    r.tick(3, until=C.TC_DISARMED); assert r.t - lost <= 7000 and not r.r.outputs_on and r.reason == 'commands lost' and r.r.owner == C.TC_NOBODY
    assert not r.cmd(.08); r.tick(.5); assert r.mode == 'disarmed'


@pytest.mark.parametrize('gap', [.2, .4, 1., 3., 4.8])
def test_a_gap_in_the_link_does_not_end_the_walk(gap):
    r = Robot().walking(vy=.08); r.cmd(.08); r.tick(gap); assert r.mode in ('walking', 'standing') and r.r.outputs_on
    if gap >= 1: assert r.speed == 0 and r.reason == 'commands lost'
    r.tick(1.5, (.08,)); assert r.mode == 'walking' and r.speed == pytest.approx(.08, abs=.01) and r.reason == ''


def test_no_walking_on_after_a_gap_if_the_person_let_go_or_pressed_stop():
    r = Robot().walking(); r.tick(1); r.tick(1, (0,)); assert r.mode == 'standing' and r.reason == ''            # the stick was let go meanwhile
    r = Robot().walking(); r.tick(1); assert r.ask(STOP); r.tick(1, (.08,)); assert r.mode == 'standing' and r.speed == 0 and r.reason == 'stopped by the operator'
    r = Robot().walking(); r.tick(1); assert r.ask(ARM, C.TC_APP); r.tick(1, (.08,), C.TC_ROS); assert r.speed == 0 and r.reason == 'the app took over'


def test_idle_sits_and_disarms():
    r = Robot().standing(); r.tick(27); assert r.mode == 'standing'
    r.tick(6, until=C.TC_DISARMED); assert r.reason == 'no command for a while'
    r = Robot(); r.ask(ARM); r.tick(31, until=C.TC_DISARMED)


def test_ownership():
    r = Robot().walking(src=C.TC_ROS); assert not r.cmd(.05, src=C.TC_APP)
    assert r.ask(ARM, C.TC_APP); assert r.r.owner == C.TC_APP and r.reason == 'the app took over'
    r.tick(1.5, (.08,), C.TC_ROS); assert r.mode == 'standing' and r.speed == 0
    assert not r.ask(ARM, C.TC_ROS) and r.why == 'the app is in control'; assert not r.ask(SIT, C.TC_ROS)
    assert r.ask(STAND, C.TC_APP); r.tick(.5, (.08,), C.TC_APP); assert r.mode == 'walking'


def test_bad_numbers_do_not_keep_it_walking():
    r = Robot().walking()
    for bad in (dict(vy=math.nan), dict(vx=math.inf), dict(height=math.inf), dict(gait=9), dict(phase=[0, math.inf, 0, 0, 0, 0])): assert not r.cmd(**bad)
    for _ in range(60): r.cmd(math.nan); r.tick()
    assert r.speed == 0 and r.reason == 'commands lost'
    for _ in range(250): r.cmd(math.nan); r.tick()
    assert r.mode in ('sitting', 'disarmed')


def test_command_fields_and_limits():
    r = Robot().standing()
    for _ in range(150): r.cmd(5, height=.08, rx=.1, gait=C.TC_GAIT_WAVE); r.tick()
    assert r.r.command_limited and r.speed <= .12 and r.r.gait.height == pytest.approx(.08) and getattr(r.r.gait, 'def').duty == pytest.approx(.84)
    assert not r.r.gait_rejected
    for _ in range(50): r.cmd(.05, gait=C.TC_GAIT_CUSTOM, phase=[0] * 6); r.tick()
    assert r.r.gait_rejected and C.tc_gait_feet_down(ffi.addressof(r.r, 'gait')) >= 3
    for _ in range(50): r.cmd(.05, gait=C.TC_GAIT_CUSTOM, phase=[0, .5, 0, .5, 0, .5]); r.tick()
    assert not r.r.gait_rejected


@pytest.mark.parametrize('rx,ry', [(.14, -.105), (-.26, 0), (.26, .26), (0, .26)])
def test_a_lean_out_of_reach_goes_as_far_as_the_legs_do(rx, ry):
    """at the lowest usual height most leans are out of reach. They used to be ignored"""
    r = Robot().standing(); r.r.cfg.level.enabled = False; g = r.r.gait; at = []          # there is no body here that levelling could feel
    for _ in range(150): r.cmd(rx=rx, ry=ry); r.tick(); at.append((g.rx, g.ry))
    n = math.hypot(rx, ry); lean = (g.rx * rx + g.ry * ry) / n; assert .05 < lean <= n + 1e-6 and r.mode == 'standing' and r.r.command_limited == (lean < n - 1e-3)
    assert abs(g.rx * ry - g.ry * rx) / n < .01 and math.dist(at[-1], at[-40]) < 2e-3          # in the direction asked, and then it holds still
    assert max(math.dist(a, b) for a, b in zip(at, at[1:])) < .02
    for _ in range(100): r.cmd(rx=0, ry=0); r.tick()
    assert abs(g.rx) + abs(g.ry) < 1e-3


def test_battery():
    r = Robot().walking(); r.i.battery = 6.9; r.tick(1.5, (.08,)); assert not r.r.buzzer
    r.tick(1, (.08,)); assert r.r.buzzer and r.mode == 'walking'
    r.i.battery = 6.5; r.tick(1.5, (.08,)); assert r.mode == 'walking'       # a short sag is fine
    r.tick(4, (.08,), until=C.TC_DISARMED); assert r.reason == 'battery low'
    assert not r.ask(ARM); r.i.battery = 7.6; r.tick(.1); assert r.ask(ARM)


def test_no_battery_reading_refuses_to_arm():
    r = Robot(); r.i.battery_ok = False; r.tick(3); assert not r.ask(ARM)


def test_obstacle():
    r = Robot().walking(); r.i.obstacle = .25; r.tick(1.5, (.08,)); assert r.speed == 0 and r.r.forward_blocked and r.mode == 'standing'
    r.tick(1, (0, .05)); assert r.speed == pytest.approx(.05)               # sideways still works
    r.i.obstacle_seen = False; r.tick(1.5, (.08,)); assert r.speed == 0     # vanished at close range: still blocked
    r.tick(2, (-.08,)); r.tick(1.5, (.08,)); assert r.speed == pytest.approx(.08)


def test_it_walks_on_once_the_way_is_clear():
    """seen to be clear for half a second. Seeing nothing is not enough, see above"""
    r = Robot().walking(); r.i.obstacle = .25; r.tick(1.5, (.08,)); r.i.obstacle_seen = False; r.i.obstacle_clear = True; r.tick(.4, (.08,)); assert r.speed == 0
    r.i.obstacle_clear = False; r.tick(.04, (.08,)); r.i.obstacle_clear = True; r.tick(.4, (.08,)); assert r.speed == 0                  # it must be clear all that time
    r.tick(1, (.08,)); assert r.speed == pytest.approx(.08) and not r.r.forward_blocked
    r.i.obstacle_seen, r.i.obstacle_clear = True, False; r.tick(1.5, (.08,)); assert r.speed == 0
    for far in (.5, .2) * 5: r.i.obstacle = far; r.tick(.3, (.08,)); assert r.speed < .01            # seen now near, now far: it waits
    r.i.obstacle = .5; r.tick(1.5, (.08,)); assert r.speed == pytest.approx(.08)


def test_body_height_in_every_mode():
    """the obstacle stop needs it. Sitting, the belly is on the floor: 37.5 mm, from the CAD"""
    r = Robot(); h = lambda: C.tc_robot_height(r.r); assert h() == pytest.approx(.0375); r.ask(ARM); r.tick(1); assert h() == pytest.approx(.0375)
    r.ask(STAND); was, seen = h(), {}
    for _ in range(300): r.tick(.02); assert abs(h() - was) < .002; was = h(); seen[r.mode] = was
    assert set(seen) >= {'rising', 'standing'} and h() == pytest.approx(.066)
    r.tick(2, (.05,)); assert r.mode == 'walking' and h() == pytest.approx(.066); r.ask(SIT); was, seen = h(), set()
    for _ in range(400): r.tick(.02); assert abs(h() - was) < .002; was = h(); seen.add(r.mode)
    assert 'sitting' in seen and r.mode == 'seated' and h() == pytest.approx(.0375)


def test_no_vision_blocks_forward_unless_allowed():
    r = Robot().walking(); r.i.vision_ok = False; r.tick(1.5, (.08,)); assert r.speed == 0 and r.r.faults & C.TC_FAULT_VISION
    r = Robot(require_vision=False); r.i.vision_ok = False; r.walking()


def test_tilt_faults_and_latches():
    r = Robot().walking(); r.i.rx = .6; r.tick(.1, (.08,)); r.i.rx = 0; r.tick(.3, (.08,)); assert r.mode == 'walking'
    r.i.rx = .6; r.tick(.3, (.08,)); assert r.mode == 'fault' and r.r.outputs_on
    q = list(r.r.q); r.i.rx = 0; r.tick(1, (.08,)); assert r.mode == 'fault' and list(r.r.q) == q
    assert not r.ask(ARM) and not r.ask(STAND); assert r.ask(CLEAR) and r.mode == 'disarmed' and not r.r.outputs_on
    r = Robot(); r.i.rx = 1.5; r.tick(1); assert r.mode == 'disarmed'        # carried around: no fault


def test_servo_bus_failure_turns_outputs_off():
    r = Robot().walking(); r.i.servo_ok = False; r.tick(.04, (.08,)); assert r.mode == 'walking'
    r.i.servo_ok = True; r.tick(.02, (.08,)); r.i.servo_ok = False; r.tick(.06, (.08,)); assert r.mode == 'fault' and not r.r.outputs_on and r.r.legs_on == 0


def test_imu_loss_stops_walking():
    r = Robot().walking(); r.i.imu_ok = False; r.tick(1.5, (.08,)); assert r.speed == 0 and r.r.faults & C.TC_FAULT_IMU and r.mode == 'standing'


def test_critical_battery_in_fault_releases_servos():
    r = Robot().walking(); r.i.rx = .6; r.tick(.3); r.i.battery = 6.4; r.tick(2.5); assert r.mode == 'fault' and not r.r.outputs_on


def test_clock_wraps():
    r = Robot(); r.t = 2 ** 32 - 3000
    assert r.ask(ARM) and r.ask(STAND)
    for _ in range(400):
        r.t = (r.t + 20) % 2 ** 32; r.cmd(.05); C.tc_robot_tick(r.r, r.i, r.t)
    assert r.mode == 'walking'
