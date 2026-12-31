"""The main firmware, built for native_sim, against real ROS 2 Lyrical.

    west build -b native_sim/native/64 software/tarsus_firmware -d build_native
    TARSUS_FIRMWARE=build_native/zephyr/zephyr.exe pytest software/tarsus_firmware/tests
"""
import os, pathlib, subprocess, sys, time
import pytest
pytest.importorskip('rclpy')
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from ros_robot import BodyCommand, Driver, Router, St, free_port
from sensor_msgs.msg import BatteryState, Imu, JointState
from tarsus_msgs.msg import FootLoads
from tarsus_msgs.srv import Emote

EXE = os.environ.get('TARSUS_FIRMWARE')
pytestmark = pytest.mark.skipif(not EXE, reason='set TARSUS_FIRMWARE to a native_sim build')


class Firmware:
    def __init__(s, port, cwd): s.port, s.cwd = port, cwd; s.start()
    def start(s): s.log = open(s.cwd / 'log', 'ab'); s.p = subprocess.Popen(['stdbuf', '-oL', str(pathlib.Path(EXE).resolve())], cwd=s.cwd, env={**os.environ, 'ZENBEDDED_ZENOH_PORT': str(s.port)}, stdout=s.log, stderr=s.log)
    def stop(s): s.p.kill(); s.p.wait()


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); x.fw = Firmware(port, tmp_path_factory.mktemp('fw')); x.d = Driver(port)
    for t, c in (('/joint_states', JointState), ('/imu', Imu), ('/foot_loads', FootLoads), ('/battery', BatteryState)): x.d.listen(c, t)
    x.d.spin(until=lambda: x.d.st); yield x
    x.d.close(); x.fw.stop(); x.router.stop()


def rest(d):
    if d.st.mode != St.DISARMED: d.ask('/tarsus/app/arm'); d.ask('/tarsus/app/sit'); d.spin(until=lambda: d.st.mode in (St.SEATED, St.DISARMED)); d.ask('/tarsus/app/sit'); d.spin(until=d.mode(St.DISARMED))


def test_telemetry(w):
    d = w.d; d.spin(1); a = dict(d.count); d.spin(3); rate = {k: (d.count[k] - a.get(k, 0)) / 3 for k in d.count}; print(rate)
    for t in ('/joint_states', '/imu', '/foot_loads'): assert 40 < rate[t] < 55
    assert .5 < rate['/battery'] < 1.5 and rate['/tarsus/status'] > 8
    assert d.last['/battery'].voltage == pytest.approx(7.8, abs=.01) and d.last['/imu'].linear_acceleration.z == pytest.approx(9.81, abs=.01) and len(d.last['/joint_states'].name) == 18


def test_drive_with_cmd_vel_then_go_silent(w):
    """also what teleop_twist_keyboard does between key presses"""
    d = w.d; r = d.ask('/tarsus/stand'); assert not r.success and r.message == 'not armed'
    d.up(); d.spin(2, send=lambda: d.twist(.08)); assert d.st.mode == St.WALKING and d.st.vx == pytest.approx(.08, abs=.001) and d.st.owner == St.ROS
    t = time.time(); d.spin(until=lambda: d.st.vx == 0); assert time.time() - t < 1.1
    d.spin(1.5); assert d.st.mode == St.STANDING and d.st.owner == St.ROS and d.st.stop_reason == 'commands lost'
    d.spin(1, send=lambda: d.twist(.08)); assert d.st.mode == St.WALKING and d.st.stop_reason == ''                    # a gap in the link: it walks on
    t = time.time(); d.spin(until=d.mode(St.DISARMED)); assert 5 < time.time() - t < 7.6 and d.st.stop_reason == 'commands lost'


def test_emotes(w):
    d = w.d; r = lambda name, who='/tarsus': d.call(Emote, who + '/emote', Emote.Request(name=name))
    assert r('bow').message == 'not armed'; d.up(); assert r('bow', '/tarsus/app').message == 'ROS is in control' and 'no such emote' in r('backflip').message
    assert r('threat').success; d.spin(until=lambda: d.st.emote == 'threat'); d.spin(2); assert max(d.last['/joint_states'].position) > 1.1; d.spin(until=lambda: not d.st.emote)
    assert r('dance').success; d.spin(until=lambda: d.st.emote == 'dance'); d.spin(1, send=lambda: d.twist(.05)); d.spin(until=lambda: not d.st.emote and d.st.mode == St.WALKING, send=lambda: d.twist(.05), timeout=2); rest(d)


def test_gait_command_and_app_takeover(w):
    d = w.d; d.up(); d.spin(2, send=lambda: d.command(vx=.05, gait=BodyCommand.WAVE, height=.075)); assert d.st.gait == BodyCommand.WAVE and d.st.height == pytest.approx(.075, abs=.001)
    d.spin(.5, send=lambda: d.command(vx=.05, gait=BodyCommand.CUSTOM, phase=[0.] * 6)); assert d.st.gait_rejected
    assert d.ask('/tarsus/app/arm').success; d.spin(1.5, send=lambda: d.twist(.08)); assert d.st.owner == St.APP and d.st.vx == 0 and d.st.stop_reason == 'the app took over'
    assert d.ask('/tarsus/arm').message == 'the app is in control'
    assert d.ask('/tarsus/app/stand').success; d.spin(1, send=lambda: d.command('/tarsus/app/body_command', vx=.05)); assert d.st.mode == St.WALKING
    assert d.ask('/tarsus/stop').success; d.spin(1.2, send=lambda: d.command('/tarsus/app/body_command', vx=.05)); assert d.st.mode == St.STANDING; rest(d)


def test_parameters_and_ros2_tools(w):
    d = w.d; assert d.get('limits.forward').double_value == .12
    assert not d.set('safety.command_timeout', 5.).successful and d.set('limits.forward', .1).successful and d.get('limits.forward').double_value == .1
    ros2 = lambda *a: subprocess.run(['ros2', a[0], a[1], '--no-daemon', '--spin-time', '3', *a[2:]], capture_output=True, text=True, timeout=30, env={**os.environ, 'PYTHONWARNINGS': 'ignore'})
    r = ros2('param', 'set', '/tarsus', 'gait.type', 'ripple'); assert r.returncode == 0 and 'successful' in r.stdout.lower(), r
    out = ros2('param', 'list', '/tarsus').stdout; assert 'gait.type' in out and 'net.router' in out
    out = ros2('param', 'describe', '/tarsus', 'limits.forward').stdout; assert 'Max value: 0.17' in out, out
    assert d.set('gait.type', 'tripod').successful


def test_router_restart_mid_walk(w):
    """the robot must stop by itself, and come back on the network without a reset"""
    d = w.d; d.up(); d.spin(1, send=lambda: d.twist(.08)); assert d.st.mode == St.WALKING
    w.router.stop(); time.sleep(8); d.st = None; w.router.start()
    d.spin(until=lambda: d.st, timeout=30); assert d.st.mode == St.DISARMED and d.st.stop_reason == 'commands lost'
    d.spin(.5); d.up(); rest(d)


def test_settings_survive_a_reset(w):
    d = w.d; rest(d); assert d.set('gait.type', 'wave').successful and d.set('limits.forward', .1).successful; d.spin(2.5); w.fw.stop(); w.fw.start(); d.st = None
    d.spin(until=lambda: d.st, timeout=30); d.spin(.5); assert d.get('gait.type').string_value == 'wave' and d.get('limits.forward').double_value == .1
