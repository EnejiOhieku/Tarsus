"""The simulated robot on the network, seen from real ROS 2 Lyrical. In a sourced workspace:

    SIM_PYTHON=/path/to/python/with/mujoco pytest software/tarsus_sim/test_ros_robot.py
"""
import io, os, pathlib, subprocess, sys, time
import pytest
pytest.importorskip('rclpy')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'tarsus_firmware/tests'))
from ros_robot import BodyCommand, Driver, Router, St, free_port
from sensor_msgs.msg import BatteryState, CompressedImage, Image, Imu, JointState
from std_msgs.msg import Float32
from tarsus_msgs.msg import FootLoads, Gas
from tarsus_msgs.srv import Emote
VIDEO, DEPTH = '/camera/image/compressed', '/depth/image_raw'


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); x.d = Driver(port); log = tmp_path_factory.mktemp('sim') / 'log'
    x.p = subprocess.Popen([os.environ.get('SIM_PYTHON', sys.executable), str(HERE / 'robot.py'), '--router', f'127.0.0.1:{port}', '--leak', '.5', '.1'], env={k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}, stdout=open(log, 'w'), stderr=subprocess.STDOUT)
    for t, c in (('/joint_states', JointState), ('/foot_loads', FootLoads), ('/battery', BatteryState), (VIDEO, CompressedImage), (DEPTH, Image), ('/gas', Gas), ('/camera/light', Float32)): x.d.listen(c, t)
    x.gyro = []; x.d.listen(Imu, '/imu', lambda m: x.gyro.append(m.angular_velocity.z))
    try: x.d.spin(until=lambda: x.d.st and VIDEO in x.d.last and DEPTH in x.d.last and x.d.st.vision_ok, timeout=30); yield x
    finally: print(log.read_text()); x.p.terminate(); x.p.wait(); x.router.stop(); x.d.close()


def test_looks_like_the_robot(w):
    d = w.d; d.count.clear(); d.spin(3); rate = {k: n / 3 for k, n in d.count.items()}; print(rate)
    for t in ('/joint_states', '/imu', '/foot_loads'): assert 40 < rate[t] < 55
    assert rate['/tarsus/status'] > 8 and rate['/battery'] > .6 and rate[DEPTH] > 5
    z = d.last[DEPTH]; assert (z.height, z.width, z.encoding, len(z.data)) == (100, 100, '8UC1', 10000) and min(z.data) < 40 and max(z.data) == 255
    j = bytes(d.last[VIDEO].data); assert j[:2] == b'\xff\xd8' and j[-2:] == b'\xff\xd9' and len(j) > 5000


def test_drive_the_whole_way(w):
    """arm, stand, walk with cmd_vel, stop in front of the box, turn, sit"""
    d = w.d; d.up(); d.spin(3, send=lambda: d.twist(.08)); assert d.st.mode == St.WALKING and abs(d.st.pitch) < .06
    d.spin(until=lambda: d.st.forward_blocked, send=lambda: d.twist(.1)); assert .2 < d.st.obstacle_distance < .33
    d.spin(1.5, send=lambda: d.twist(.1)); assert d.st.vx == pytest.approx(0, abs=.001) and d.st.obstacle_distance > .15
    d.spin(1, send=lambda: d.twist(w=.6)); w.gyro.clear(); d.spin(2, send=lambda: d.twist(w=.6))
    assert d.st.wz == pytest.approx(.6, abs=.01) and sum(w.gyro) / len(w.gyro) == pytest.approx(.6, abs=.06)
    assert d.ask('/tarsus/sit').success; d.spin(until=d.mode(St.SEATED)); assert d.ask('/tarsus/sit').success; d.spin(until=d.mode(St.DISARMED))


def test_parameters_of_both_nodes(w):
    d = w.d; assert d.set('gait.type', 'wave').successful and d.get('gait.type').string_value == 'wave' and d.set('gait.type', 'tripod').successful
    assert d.set('camera.size', '320x240', '/tarsus_vision').successful and d.set('depth.binning', 2, '/tarsus_vision').successful; d.spin(1.5); assert d.last[DEPTH].width == 50
    assert d.set('depth.binning', 1, '/tarsus_vision').successful


def test_gas_and_light(w):
    """gas half a metre beside it. The light obeys its parameters"""
    d = w.d; d.count.clear(); d.spin(3); assert 4 <= d.count['/gas'] <= 9 and 4 <= d.count['/camera/light'] <= 9; d.spin(until=lambda: d.last['/gas'].state == Gas.ALARM, timeout=20); g = d.last['/gas']
    assert 1000 < g.ppm < 5000 and g.alarm == 1000 and 0 < g.ratio < .9 and 1 < g.voltage < 5 and d.last['/camera/light'].data < .05; v = '/tarsus_vision'
    assert d.set('light.mode', 'on', v).successful and d.set('light.brightness', 40, v).successful; d.spin(until=lambda: abs(d.last['/camera/light'].data - .4) < .01, timeout=3)
    assert d.set('light.mode', 'off', v).successful; d.spin(until=lambda: d.last['/camera/light'].data == 0, timeout=3); assert d.set('gas.alarm', 9000., v).successful; d.spin(until=lambda: d.last['/gas'].state == Gas.CLEAR, timeout=8)


def test_emotes(w):
    d = w.d; r = lambda name, who='/tarsus': d.call(Emote, who + '/emote', Emote.Request(name=name))
    assert r('bow').message == 'not armed'; d.up(); assert r('bow', '/tarsus/app').message == 'ROS is in control' and 'no such emote' in r('backflip').message
    assert r('threat').success; d.spin(until=lambda: d.st.emote == 'threat'); d.spin(2); assert max(d.last['/joint_states'].position) > 1.1; d.spin(until=lambda: not d.st.emote); assert d.st.mode == St.STANDING
    assert r('dance').success; d.spin(until=lambda: d.st.emote == 'dance'); d.spin(1); assert r('').success; d.spin(until=lambda: not d.st.emote, timeout=1.5)
    assert r('hula').success; d.spin(until=lambda: d.st.emote == 'hula'); assert d.ask('/tarsus/stop').success; d.spin(until=lambda: not d.st.emote, timeout=1.5)
