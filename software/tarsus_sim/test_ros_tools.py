"""The launch file, the depth node and the teleop tool with the simulated robot. In a sourced workspace, like test_ros_robot.py"""
import math, os, pty, re, signal, subprocess, time
import numpy as np, pytest
pytest.importorskip('rclpy')
from test_ros_robot import DEPTH, HERE, Driver, Router, St, free_port, sys
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); d = x.d = Driver(port); env = {**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'connect/endpoints=["tcp/127.0.0.1:{port}"]', 'PYTHONUNBUFFERED': '1'}
    clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}; log = tmp_path_factory.mktemp('tools') / 'log'; out = dict(stdout=open(log, 'w'), stderr=subprocess.STDOUT)
    x.p = [subprocess.Popen([os.environ.get('SIM_PYTHON', sys.executable), str(HERE / 'robot.py'), '--router', f'127.0.0.1:{port}', '--no-video'], env=clean, **out),
           subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'tarsus.launch.py', 'router:=false', 'rviz:=false'], env=env, start_new_session=True, **out)]
    x.env = env; d.listen(Image, '/depth/image'); d.listen(PointCloud2, '/depth/points'); d.listen(CameraInfo, '/depth/camera_info'); d.listen(Image, DEPTH); d.listen(TFMessage, '/tf')
    try: d.spin(until=lambda: d.st and '/depth/points' in d.last and '/tf' in d.last, timeout=30); yield x
    finally: print(log.read_text()); x.p[0].terminate(); os.killpg(x.p[1].pid, signal.SIGINT); [p.wait(10) for p in x.p]; d.close(); x.router.stop()


def test_depth_in_metres_matches_the_scene(w):
    """the box front is 0.80 m ahead of the start, the lens 0.055 m, and the floor lies under the lens"""
    d = w.d; m = d.last['/depth/image']; z = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width); assert m.encoding == '32FC1' and z[45, 50] == pytest.approx(.745, abs=.03)
    c = d.last['/depth/points']; p = np.frombuffer(bytes(c.data), np.float32).reshape(-1, 3); assert c.header.frame_id == 'depth_optical_frame'
    box = p[(abs(p[:, 2] - .745) < .03) & (abs(p[:, 0]) < .3) & (p[:, 1] < .02)]; assert np.ptp(box[:, 0]) == pytest.approx(.24, abs=.03)
    floor = p[(p[:, 2] < .3) & (abs(p[:, 0]) < .1) & (p[:, 1] > 0)]; assert np.std(floor[:, 1]) < .004


def test_scale_follows_the_robots_setting(w):
    d = w.d; assert d.set('depth.unit_mm', 5, '/tarsus_vision').successful; d.spin(3); z = np.frombuffer(bytes(d.last['/depth/image'].data), np.float32).reshape(100, 100)
    assert z[45, 50] == pytest.approx(.745, abs=.03); assert d.set('depth.unit_mm', 9, '/tarsus_vision').successful


def test_legs_reach_tf(w): assert any(t.child_frame_id == 'foot_rf' or t.child_frame_id == 'tibia_rf' for t in w.d.last['/tf'].transforms)


def test_teleop(w):
    d = w.d; us, them = pty.openpty(); p = subprocess.Popen(['ros2', 'run', 'tarsus_bringup', 'teleop'], stdin=them, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=w.env, text=True); key = lambda k: os.write(us, k.encode())
    d.spin(2.5); key('r'); d.spin(until=d.mode(St.STANDING))
    key('w'); d.spin(.6); assert d.st.mode == St.WALKING                                                # the terminal's pause before it repeats a held key
    for _ in range(20): key('w'); d.spin(.08)
    assert d.st.vx == pytest.approx(.08, abs=.002) and d.st.owner == St.ROS; d.spin(until=lambda: d.st.vx == 0, timeout=1.2); d.spin(1.5); assert d.st.mode == St.STANDING      # let go: stops, stays up
    key('q'); d.spin(.4); assert d.st.wz > .2; key(' '); d.spin(until=lambda: d.st.stop_reason == 'stopped by the operator'); key('r'); d.spin(1); key('f'); d.spin(until=d.mode(St.SEATED)); key('f'); d.spin(until=d.mode(St.DISARMED))
    key('r'); d.spin(until=d.mode(St.STANDING)); key('8'); d.spin(until=lambda: d.st.emote == 'twist'); d.spin(until=lambda: not d.st.emote and d.st.vx > .05, send=lambda: key('w'), timeout=3)
    p.send_signal(signal.SIGINT); assert 'stand: ok' in p.communicate(timeout=5)[0]; os.close(us); os.close(them)


def test_the_launched_router_can_be_found():
    port = free_port(); p = subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'tarsus.launch.py', 'depth:=false', 'rviz:=false'], env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'listen/endpoints=["tcp/0.0.0.0:{port}"]'}, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}
    try: out = subprocess.run([os.environ.get('SIM_PYTHON', sys.executable), '-c', 'import rosz; print(rosz.find_router(12))'], cwd=HERE.parent / 'tarsus_lair', env=clean, capture_output=True, text=True, timeout=30).stdout
    finally: os.killpg(p.pid, signal.SIGINT); p.wait(10)
    assert out.strip().endswith(f':{port}'), out
